/* PINTA-E master firmware: control box v1 (red board, STM32F446ZET6).
 *
 * The master is an input terminal. Every 2 ms it sends the controller encoders'
 * accumulated counts, the buttons/pedals and the potentiometer values to the slave,
 * and it shows what the slave reports. All control logic is on the slave.
 *
 *   TIM7 200 kHz, priority 0: software quadrature decoding of PF0..PF5
 *   TIM6   1 kHz, priority 1: sample inputs, send INPUT every 2nd tick, read STATUS
 *   main loop: debug console on UART5 (J10), watchdog
 */
#include "bsp.h"
#include "board.h"
#include "master_hw.h"
#include "quad_soft.h"

#define FW_VERSION          "1.0-unverified"
#define START_DELAY_MS      250u    /* longer than the slave's link timeout: a restart is always seen as an outage */
#define FIRST_FLAG_MS       100u
#define LINK_TIMEOUT_MS     100u
#define WATCHDOG_TIMEOUT_MS 250u

static volatile uint32_t s_ms;
static volatile uint32_t s_quad_max_cycles;
static uint8_t s_boot_id;
static uint8_t s_tx_seq;
static uint8_t s_last_status_seq;
static ProtoParser s_parser;
static ProtoStatus s_status;
static volatile uint8_t s_link_up;
static volatile uint32_t s_last_status_ms;
static volatile uint32_t s_status_frames, s_tx_skipped;
static ProtoInput s_last_input;

static const char *slave_state_name(uint8_t st)
{
    static const char *const names[] = {
        "BOOT", "STANDBY", "WAIT_HOME", "HOMING", "RUN", "LINK_HOLD", "FAULT", "JOG"
    };
    return st < sizeof(names) / sizeof(names[0]) ? names[st] : "?";
}

/* ---- 200 kHz: software quadrature decoder ---- */
void TIM7_IRQHandler(void)
{
    uint32_t t0 = DWT->CYCCNT;
    TIM7->SR = 0;
    quad_soft_sample(GPIOF->IDR);
    uint32_t dt = DWT->CYCCNT - t0;
    if (dt > s_quad_max_cycles)
        s_quad_max_cycles = dt;
}

/* ---- 1 kHz: inputs and the link ---- */
static void link_receive(void)
{
    uint8_t buf[64];
    ProtoFrame f;
    for (int round = 0; round < 4; round++) {
        uint16_t n = rs485_master_rx(buf, (uint16_t)sizeof(buf));
        if (n == 0u)
            break;
        for (uint16_t i = 0; i < n; i++) {
            proto_parser_push(&s_parser, buf[i]);
            while (proto_parser_pop(&s_parser, &f)) {
                ProtoStatus st;
                if (f.addr != PROTO_ADDR_SLAVE1 || f.type != PROTO_TYPE_STATUS)
                    continue;
                if (!proto_unpack_status(f.payload, f.len, &st))
                    continue;
                s_status = st;
                s_last_status_seq = f.seq;
                s_last_status_ms = s_ms;
                s_status_frames++;
                s_link_up = 1;
            }
        }
    }
    if (s_link_up && (uint32_t)(s_ms - s_last_status_ms) >= LINK_TIMEOUT_MS)
        s_link_up = 0;
}

void TIM6_DAC_IRQHandler(void)
{
    TIM6->SR = 0;
    s_ms++;

    inputs_sample_1khz();
    link_receive();

    /* Outputs follow the slave; without a link everything is off. */
    board_outputs_write(s_link_up ? s_status.out_bits : 0u);
    bpin_set(PIN_RJ45_LED1, s_link_up);
    bpin_set(PIN_RJ45_LED2, s_link_up && s_status.state == 6u /* FAULT */);

    if (s_ms < START_DELAY_MS || (s_ms % PROTO_CYCLE_MS) != 0u)
        return;

    ProtoInput in = {0};
    uint8_t payload[PROTO_INPUT_LEN], frame[PROTO_MAX_FRAME];
    in.version = PROTO_VERSION;
    if (s_ms < START_DELAY_MS + FIRST_FLAG_MS)
        in.flags |= PROTO_INF_FIRST;
    in.master_ms = (uint16_t)s_ms;
    in.boot_id = s_boot_id;
    in.ack_seq = s_last_status_seq;
    inputs_fill(&in);
    s_last_input = in;
    proto_pack_input(payload, &in);
    uint16_t n = (uint16_t)proto_encode_frame(frame, PROTO_ADDR_SLAVE1, PROTO_TYPE_INPUT,
                                              s_tx_seq++, payload, PROTO_INPUT_LEN);
    if (!rs485_master_send(frame, n))
        s_tx_skipped++;
}

static void timer_setup(TIM_TypeDef *tim, uint32_t rate_hz, IRQn_Type irq, uint32_t prio)
{
    uint32_t timclk = HAL_RCC_GetPCLK1Freq() * 2u;
    tim->CR1 = 0;
    tim->PSC = 0;
    tim->ARR = timclk / rate_hz - 1u;
    tim->EGR = TIM_EGR_UG;
    tim->SR = 0;
    tim->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(irq, prio, 0);
    HAL_NVIC_EnableIRQ(irq);
    tim->CR1 = TIM_CR1_CEN;
}

static void print_status(void)
{
    ProtoInput in;
    ProtoStatus st;
    __disable_irq();
    in = s_last_input;
    st = s_status;
    __enable_irq();

    con_printf("link %s | slave %s", s_link_up ? "UP  " : "DOWN", s_link_up ? slave_state_name(st.state) : "-");
    if (s_link_up && st.fault_code)
        con_printf(" fault %u", st.fault_code);
    if (s_link_up && st.state == 3u)
        con_printf(" %us feeder %u/5 %u/5", st.homing_s, st.feeder[0] & 0x0Fu, st.feeder[1] & 0x0Fu);
    con_printf(" | E1(J11)=%ld E2(J18)=%ld E3(J19)=%ld E4(J20)=%ld miss=%lu/%lu/%lu",
               (long)in.enc[5], (long)in.enc[6], (long)in.enc[7], (long)in.enc[8],
               (unsigned long)quad_soft_errors(0), (unsigned long)quad_soft_errors(1),
               (unsigned long)quad_soft_errors(2));
    con_printf(" | BTN ");
    for (int i = 0; i < 12; i++)
        con_puts((in.buttons >> i) & 1u ? "1" : "0");
    con_printf(" | POT(J5)=%u | replies %lu skipped %lu crc %lu\n", in.adc[0],
               (unsigned long)s_status_frames, (unsigned long)s_tx_skipped,
               (unsigned long)s_parser.crc_errors);
}

int main(void)
{
    HAL_Init();
    ResetCause cause = reset_cause_read();

    board_gpio_init();
    bool clock_ok = clock_init_180mhz();
    debug_freeze_setup();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    /* Changes from start to start (crystal start-up time varies by many cycles): lets the
     * slave notice a restarted master even if the outage was short. */
    s_boot_id = (uint8_t)(DWT->CYCCNT ^ (DWT->CYCCNT >> 8) ^ HAL_GetUIDw0());

    console_init(UART5, UART5_IRQn, 115200u);
    con_printf("\n\n==== PINTA-E MASTER firmware " FW_VERSION " (built " __DATE__ " " __TIME__ ") ====\n");
    con_printf("reset cause: %s; clock %lu MHz%s; boot id %u\n", reset_cause_name(cause),
               (unsigned long)(SystemCoreClock / 1000000u),
               clock_ok ? "" : "  <-- 8 MHz crystal/PLL FAILED", s_boot_id);
    con_puts("BTN: 12 digits for SW2..SW13, 1 = pressed (SW2 mode, SW3 gain, SW4 left pedal, SW5 right pedal)\n");

    proto_parser_init(&s_parser);
    inputs_init();

    if (clock_ok) {
        rs485_master_init();
        __HAL_RCC_TIM6_CLK_ENABLE();
        __HAL_RCC_TIM7_CLK_ENABLE();
        timer_setup(TIM7, QUAD_SOFT_RATE_HZ, TIM7_IRQn, 0);
        timer_setup(TIM6, 1000u, TIM6_DAC_IRQn, 1);
    } else {
        /* With a wrong clock the baud rate would be wrong: stay silent, the slave then
         * holds its motors. Only the console runs. */
        con_puts("LINK NOT STARTED because the clock failed\n");
    }
#ifndef NO_WATCHDOG
    wdg_start(WATCHDOG_TIMEOUT_MS);
#endif

    uint32_t last_print = 0, last_feed = 0, seen_ms = 0;
    uint8_t last_link = 0xFF, last_state = 0xFF;
    uint16_t last_buttons = 0;

    for (;;) {
        uint32_t now = HAL_GetTick();

        /* Feed the watchdog only while the 1 kHz tick is alive (or was never started). */
        if ((uint32_t)(now - last_feed) >= 20u) {
            last_feed = now;
            if (!clock_ok || s_ms != seen_ms) {
                seen_ms = s_ms;
                wdg_kick();
            }
        }

        uint8_t link = s_link_up, state = s_status.state;
        uint16_t buttons = inputs_buttons();
        bool changed = link != last_link || (link && state != last_state) || buttons != last_buttons;
        if (changed || (uint32_t)(now - last_print) >= 1000u) {
            last_print = now;
            last_link = link;
            last_state = state;
            last_buttons = buttons;
            print_status();
        }
        (void)con_getc();           /* no commands; discard input */
    }
}

void UART5_IRQHandler(void)
{
    console_irq();
}
