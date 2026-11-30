# Firmware handoff: endoscope motor-controller board (RS-485 slave)

> **Copy this file into the root of the firmware repository as `CLAUDE.md`.**
>
> - **Written:** 2026-11-27 by the hardware side (Claude Code session with the board designer).
> - **Hardware baseline:** the final board file of 2026-11-15. The boards are built and the build state is confirmed.
> - **Source of facts:** every pin and net below was extracted from `endoscope_kicad_files_v2.kicad_pcb`, whose pads carry the pin function and net. Nothing was taken from memory.
> - **Human manual:** a Korean manual for the software and mechanical teams is at `docs/manual/main.pdf` in the hardware folder.
> - **Revision 1.1 (2026-11-27):** adds findings from a review against the project's design history. Each finding was checked against the board files first. Section 5.8 is design intent taken from that history; confirm it with the user.
> - **Revision 1.2 (2026-11-27):**
>   - Fixed the TMC2209 init order: SLAVECONF first.
>   - Added CubeMX initial output levels, GSTAT reset detection, and whole-register GCONF/CHOPCONF values.
>   - Added homing and encoder-accumulator lessons, and the main-controller ENC6 limitation.

---

## 0. Rules for you, Claude (read before writing code)

1. **Ask the user before deciding any of the following. Do not invent them.**
   - **Axis assignment.** Which of M1–M10 drives which mechanical axis, which encoder (ENC1–4) and optical sensor (1–4) belong to which axis, and what BUTTON1–6 do. None of this is defined yet. Ask before writing any motion code that depends on it.
   - **RS-485 protocol.** Baud rate, framing, addressing, CRC, timeouts and command set are all undefined; designing them is the programmer's job. Propose a design, get the user's confirmation, and keep it in step with the main-controller firmware (section 6).
   - **Motor parameters.** Motor model, rated current, microstepping, speed and acceleration limits.
   - **Toolchain and framework.** For example STM32CubeIDE + HAL/LL, or PlatformIO. Also the programmer (ST-Link genuine or clone). Ask, unless the repository already shows the answer.
2. **Existing demo code.** There is demo code for an earlier, smaller platform (a hand-wired prototype).
   - Ask the user for it at the start.
   - Read it for intended behaviour and sequences, such as homing, jogging and the user-interface logic.
   - Do **not** take pin mappings or hardware assumptions from it. This board's mapping is in section 3.
3. **The hardware is frozen.** Work around hardware limits in firmware. If you find a real hardware problem, report it to the user rather than designing around it silently.
4. Items marked **[UNVERIFIED]** have not been tested on this board. Test them early and tell the user what you found.
5. **If this file conflicts with the KiCad files, the board file wins.** On the hardware engineer's PC it is at `D:\endoscope_kicad_files_all_files\endoscope_kicad_files_v2 - autoplaced, autorouted_FINALPRODUCT\endoscope_kicad_files_v2.kicad_pcb`. Ask the user for access if you need to check something.
6. When you make a decision with the user (axis map, protocol, currents), record it in this file under section 9, "Decisions log", so the next session has it.

---

## 1. System overview

```
 [Main controller]  STM32F446ZET6, 5 V supply, operator inputs (handheld + feeder controllers, pots, buttons)
        |  RJ45, straight Cat5e cable, RS-485 full duplex (4-wire)
        v
 [THIS BOARD] J5 RS485_IN ... J4 RS485_OUT -> (future additional slaves, daisy chain)
   STM32F446VET6, 24 V supply
   +-- 10x TMC2209 StepStick slots (A1..A10) -> stepper connectors M1..M10
   +-- 4x quadrature encoders (5 V, A/B/Z) via CD4050 level shifters
   +-- 4x optical slot sensors (photo-interrupters)
   +-- 6x external push buttons
   +-- USB-B -> CH340G -> USART2 (debug console)
   +-- expansion: I2C1, I2C3, SPI2, UART1 header
```

- This board is **slave 1**. Today it is the only slave, but the RS-485 bus is daisy-chainable.
- The two boards have **separate power supplies**: this board 24 V, the main controller 5 V. GND is shared through RJ45 pins 7 and 8.

---

## 2. Hardware summary

| Item | Value |
|---|---|
| MCU | STM32F446VET6 (LQFP-100): 180 MHz max, 512 KB flash, 128 KB RAM |
| Clock | HSE 8 MHz crystal (Y1, 2× 20 pF). No LSE: PC14/PC15 are used as GPIO. |
| Boot | BOOT0 pulled low by 10 kΩ, so it always boots from flash. **Flash over SWD only.** CH340 DTR/RTS are not wired to NRST/BOOT0. |
| Debug header | SWDIO1, 1×6 socket: 1 = +3.3V, 2 = NRST, 3 = SWDIO, 4 = SWCLK, 5 = SWO, 6 = GND |
| Power | 24 V in → PMOS reverse protection → 2.5 A fuse → +24 V (VMOT). TPS54360 buck → +5 V (encoders, LDO). AP2114 LDO → +3.3 V (all logic). PSU is 24 V / 2.5 A. **The board's continuous input limit is about 2.5 A**, set by Q1 (IRF9530) heating. Budget motor currents against it. |
| USB | CH340G ↔ USART2. **USB VBUS is intentionally not connected**, so the COM port appears only while 24 V is on. PA11/PA12 are M9 STEP/DIR, so native USB is impossible on this board. The CH340G is the only USB path. |
| Motor drivers | TMC2209 StepStick modules, socketed. EN is active-low with 10 kΩ pull-ups, so all drivers are disabled after reset. |
| Driver UART | 3 single-wire buses on PC2/PC1/PC0, each with a 1 kΩ pull-up to 3.3 V. **These pins have no hardware USART, so you must bit-bang.** |
| RS-485 | ADM3491 full duplex on USART3. DE on PD10 (10 kΩ pull-down, R9). /RE is tied low, so the receiver is always on. The net is named `RS485 DE/RE` but carries **only DE**: /RE (U3 pin 3) is on GND, so RX (PD9) is driven even while the slave transmits. |
| LEDs | D3 = power LED (not MCU-controlled). The only MCU LEDs are the two on RJ45 J5 (PE15, PB7). |

### Driver slots, motors, UART buses, addresses

The UART address is set by solder jumpers on MS1/MS2 next to each slot: `addr = MS1 + 2·MS2`. The jumpers **are already soldered** as listed. The address belongs to the slot, not to the module.

| Slot | Motor | Connector | UART bus (MCU pin) | Addr | EN | STEP | DIR |
|---|---|---|---|---|---|---|---|
| A1 | M1 | J8 | bus 1 (PC2) | 0 | PE0 | PE1 | PE2 |
| A3 | M2 | J11 | bus 1 (PC2) | 1 | PE14 | PE4 | PE5 |
| A5 | M3 | J13 | bus 1 (PC2) | 2 | PE6 | PE7 | PD15 |
| A7 | M4 | J15 | bus 1 (PC2) | 3 | PC8 | PE10 | PC5 |
| A10 | M5 | J17 | bus 2 (PC1) | 3 | PD0 | PD1 | PD2 |
| A2 | M6 | J9 | bus 2 (PC1) | 0 | PD3 | PD4 | PC3 |
| A4 | M7 | J10 | bus 2 (PC1) | 1 | PC4 | PA2 | PA3 |
| A6 | M8 | J12 | bus 2 (PC1) | 2 | PA4 | PA5 | PA6 |
| A8 | M9 | J14 | bus 3 (PC0) | 0 | PA7 | PA11 | PA12 |
| A9 | M10 | J16 | bus 3 (PC0) | 1 | PB10 | PB12 | PA15 |

Motor connector pins (JST XH 4-pin): 1 = 1B, 2 = 1A, 3 = 2A, 4 = 2B. Pins 1–2 are one coil and pins 3–4 the other.

---

## 3. Complete MCU pin map

This table is generated from the board file by `docs/manual/gen/make_handoff_pins.py`. GND, +3.3 V, VDDA and VCAP pins are omitted.

<!--PINMAP:BEGIN-->
| Port | Pin | Net | Function | Dir / level |
|---|---|---|---|---|
| PA0 | 23 | `ENC4_A_3.3` | encoder 4 A, TIM2_CH1 AF1 / TIM5_CH1 AF2 | in (via CD4050) |
| PA1 | 24 | `ENC4_B_3.3` | encoder 4 B, TIM2_CH2 AF1 / TIM5_CH2 AF2 | in (via CD4050) |
| PA2 | 25 | `M7_STEP` | M7 STEP (slot A4) | out, rising edge = step |
| PA3 | 26 | `M7_DIR` | M7 DIR (slot A4) | out |
| PA4 | 29 | `M8_EN` | M8 EN (slot A6) | out, LOW = enabled, 10k pull-up |
| PA5 | 30 | `M8_STEP` | M8 STEP (slot A6) | out, rising edge = step |
| PA6 | 31 | `M8_DIR` | M8 DIR (slot A6) | out |
| PA7 | 32 | `M9_EN` | M9 EN (slot A8) | out, LOW = enabled, 10k pull-up |
| PA8 | 67 | `I2C3 SCL` | I2C3_SCL AF4 | 4.7k pull-up |
| PA9 | 68 | `UART1_TX` | USART1_TX AF7 -> UART1 header pin 3 | out |
| PA10 | 69 | `UART1_RX` | USART1_RX AF7 <- UART1 header pin 2 | in |
| PA11 | 70 | `M9_STEP` | M9 STEP (slot A8) | out, rising edge = step |
| PA12 | 71 | `M9_DIR` | M9 DIR (slot A8) | out |
| PA13 | 72 | `SYS_JTMS-SWDIO` | SWDIO | debug |
| PA14 | 76 | `SYS_JTCK-SWCLK` | SWCLK | debug |
| PA15 | 77 | `M10_DIR` | M10 DIR (slot A9) | out |
| PB0 | 35 | `BUTTON1` | button 1 (connector SW4), EXTI0 | in, LOW = pressed, 10k pull-up + 100nF |
| PB1 | 36 | `BUTTON2` | button 2 (connector SW5), EXTI1 | in, LOW = pressed, 10k pull-up + 100nF |
| PB2 | 37 | `BUTTON3` | button 3 (connector SW6), EXTI2 | in, LOW = pressed, 10k pull-up + 100nF |
| PB3 | 89 | `SYS_JTDO-SWO` | SWO (TRACESWO) | debug |
| PB4 | 90 | `BUTTON5` | button 5 (connector SW2), EXTI4 | in, LOW = pressed, 10k pull-up + 100nF |
| PB5 | 91 | `BUTTON6` | button 6 (connector SW3), EXTI5 | in, LOW = pressed, 10k pull-up + 100nF |
| PB6 | 92 | `BUTTON4` | button 4 (connector SW7), EXTI6 | in, LOW = pressed, 10k pull-up + 100nF |
| PB7 | 93 | `RS485_LED2` | J5 RJ45 LED2 (GPIO) | out, low = on [UNVERIFIED] |
| PB8 | 95 | `I2C1 SCL` | I2C1_SCL AF4 | 4.7k pull-up |
| PB9 | 96 | `I2C1 SDA` | I2C1_SDA AF4 | 4.7k pull-up |
| PB10 | 47 | `M10_EN` | M10 EN (slot A9) | out, LOW = enabled, 10k pull-up |
| PB12 | 51 | `M10_STEP` | M10 STEP (slot A9) | out, rising edge = step |
| PB13 | 52 | `SPI2 SCK` | SPI2_SCK AF5 | out |
| PB14 | 53 | `SPI2 MISO` | SPI2_MISO AF5 | in |
| PB15 | 54 | `SPI2 MOSI` | SPI2_MOSI AF5 | out |
| PC0 | 15 | `PDN_UART3` | TMC2209 UART bus 3: A8,A9 (bit-bang) | open-drain I/O, 1k pull-up |
| PC1 | 16 | `PDN_UART2` | TMC2209 UART bus 2: A2,A4,A6,A10 (bit-bang) | open-drain I/O, 1k pull-up |
| PC2 | 17 | `PDN_UART1` | TMC2209 UART bus 1: A1,A3,A5,A7 (bit-bang) | open-drain I/O, 1k pull-up |
| PC3 | 18 | `M6_DIR` | M6 DIR (slot A2) | out |
| PC4 | 33 | `M7_EN` | M7 EN (slot A4) | out, LOW = enabled, 10k pull-up |
| PC5 | 34 | `M4_DIR` | M4 DIR (slot A7) | out |
| PC6 | 63 | `ENC3_A_3.3` | encoder 3 A, TIM3_CH1 AF2 / TIM8_CH1 AF3 | in (via CD4050) |
| PC7 | 64 | `ENC3_B_3.3` | encoder 3 B, TIM3_CH2 AF2 / TIM8_CH2 AF3 | in (via CD4050) |
| PC8 | 65 | `M4_EN` | M4 EN (slot A7) | out, LOW = enabled, 10k pull-up |
| PC9 | 66 | `I2C3 SDA` | I2C3_SDA AF4 | 4.7k pull-up |
| PC10 | 78 | `OCTO_ESTOP1` | optical sensor 1 (J18), EXTI10 | in, 10k pull-up, HIGH = beam blocked or unplugged |
| PC11 | 79 | `OCTO_ESTOP2` | optical sensor 2 (J19), EXTI11 | in, 10k pull-up, HIGH = beam blocked or unplugged |
| PC12 | 80 | `ENC1_Z_3.3` | encoder 1 Z index, EXTI12 | in (via CD4050) |
| PC13 | 7 | `ENC2_Z_3.3` | encoder 2 Z index, EXTI13 | in (via CD4050) |
| PC14 | 8 | `ENC3_Z_3.3` | encoder 3 Z index, EXTI14 | in (via CD4050) |
| PC15 | 9 | `ENC4_Z_3.3` | encoder 4 Z index, EXTI15 | in (via CD4050) |
| PD0 | 81 | `M5_EN` | M5 EN (slot A10) | out, LOW = enabled, 10k pull-up |
| PD1 | 82 | `M5_STEP` | M5 STEP (slot A10) | out, rising edge = step |
| PD2 | 83 | `M5_DIR` | M5 DIR (slot A10) | out |
| PD3 | 84 | `M6_EN` | M6 EN (slot A2) | out, LOW = enabled, 10k pull-up |
| PD4 | 85 | `M6_STEP` | M6 STEP (slot A2) | out, rising edge = step |
| PD5 | 86 | `UART2_TX` | USART2_TX AF7 -> CH340G RXD (USB) | out |
| PD6 | 87 | `UART2_RX` | USART2_RX AF7 <- CH340G TXD (USB) | in |
| PD7 | 88 | `SPI2 CS` | SPI2 chip select (GPIO) | out, low = select |
| PD8 | 55 | `RS485_TX` | USART3_TX AF7 -> ADM3491 DI | out |
| PD9 | 56 | `RS485_RX` | USART3_RX AF7 <- ADM3491 RO | in |
| PD10 | 57 | `RS485 DE/RE` | RS-485 driver enable (GPIO) | out, high = transmit, 10k pull-down |
| PD11 | 58 | `-` | not connected (no trace) |  |
| PD12 | 59 | `ENC1_B_3.3` | encoder 1 B, TIM4_CH1 AF2 | in (via CD4050) |
| PD13 | 60 | `ENC1_A_3.3` | encoder 1 A, TIM4_CH2 AF2 | in (via CD4050) |
| PD14 | 61 | `-` | not connected (no trace) |  |
| PD15 | 62 | `M3_DIR` | M3 DIR (slot A5) | out |
| PE0 | 97 | `M1_EN` | M1 EN (slot A1) | out, LOW = enabled, 10k pull-up |
| PE1 | 98 | `M1_STEP` | M1 STEP (slot A1) | out, rising edge = step |
| PE2 | 1 | `M1_DIR` | M1 DIR (slot A1) | out |
| PE3 | 2 | `OCTO_ESTOP3` | optical sensor 3 (J20), EXTI3 | in, 10k pull-up, HIGH = beam blocked or unplugged |
| PE4 | 3 | `M2_STEP` | M2 STEP (slot A3) | out, rising edge = step |
| PE5 | 4 | `M2_DIR` | M2 DIR (slot A3) | out |
| PE6 | 5 | `M3_EN` | M3 EN (slot A5) | out, LOW = enabled, 10k pull-up |
| PE7 | 38 | `M3_STEP` | M3 STEP (slot A5) | out, rising edge = step |
| PE8 | 39 | `OCTO_ESTOP4` | optical sensor 4 (J21), EXTI8 | in, 10k pull-up, HIGH = beam blocked or unplugged |
| PE9 | 40 | `ENC2_A_3.3` | encoder 2 A, TIM1_CH1 AF1 | in (via CD4050) |
| PE10 | 41 | `M4_STEP` | M4 STEP (slot A7) | out, rising edge = step |
| PE11 | 42 | `ENC2_B_3.3` | encoder 2 B, TIM1_CH2 AF1 | in (via CD4050) |
| PE12 | 43 | `-` | not connected (no trace) |  |
| PE13 | 44 | `-` | not connected (no trace) |  |
| PE14 | 45 | `M2_EN` | M2 EN (slot A3) | out, LOW = enabled, 10k pull-up |
| PE15 | 46 | `RS485_LED1` | J5 RJ45 LED1 (GPIO) | out, low = on [UNVERIFIED] |
| PH0 | 12 | `Net-(U2-PH0)` | HSE OSC_IN, 8 MHz crystal Y1 |  |
| PH1 | 13 | `Net-(U2-PH1)` | HSE OSC_OUT, 8 MHz crystal Y1 |  |
| NRST | 14 | `NRST` | reset (SW1, SWD pin 2) | low = reset |
| BOOT0 | 94 | `BOOT0` | BOOT0 | 10k pull-down: boot from flash |
<!--PINMAP:END-->

### Connector pinouts (board side)

| Connector | Pins |
|---|---|
| Encoders J22–J25 (ENC1–4), JST XH 5 | 1 +5V, 2 GND, 3 Z, 4 B, 5 A (5 V signals → CD4050 → 3.3 V) |
| Optical sensors J18–J21 (sensor 1–4), JST XH 4 | 1 LED+ (+3.3 V), 2 LED− (120 Ω to GND), 3 collector = signal (10 kΩ pull-up), 4 emitter (GND) |
| Buttons SW2–SW7, JST XH 2 | 1 signal (10 kΩ pull-up + 100 nF), 2 → 100 Ω → GND. SW4..SW7 = BUTTON1..4, SW2 = BUTTON5, SW3 = BUTTON6 |
| I2C1 / I2C3, JST XH 4 | 1 SCL, 2 SDA, 3 GND, 4 +3.3V (4.7 kΩ pull-ups on board) |
| SPI2, 1×6 socket | 1 CS (PD7), 2 SCK, 3 MISO, 4 MOSI, 5 GND, 6 +3.3V |
| UART1, 1×3 socket | 1 GND, 2 RX (PA10, MCU input), 3 TX (PA9, MCU output) |
| RJ45 J4/J5 | 1 A (rx+), 2 B (rx−), 3/6 spare (→ J2 for J4, → J3 for J5; **not** bridged between J4 and J5), 4 Y (tx+), 5 Z (tx−), 7/8 GND |

---

## 4. Suggested peripheral plan

Check every choice in CubeMX before you commit to it.

| Function | Peripheral | Notes |
|---|---|---|
| RS-485 to main controller | USART3 (PD8 TX, PD9 RX, AF7) + PD10 GPIO for DE | No hardware DE on STM32F4 USART; drive DE in software. |
| Debug console | USART2 (PD5 TX, PD6 RX, AF7) → CH340G | Suggest 115200 8N1. Works only while 24 V is on. |
| Spare UART | USART1 (PA9/PA10, AF7) | UART1 header |
| Encoder 1 | TIM4 encoder mode | PD12 = **B** on CH1, PD13 = **A** on CH2. A/B are swapped relative to the channels, so invert the direction in software. |
| Encoder 2 | TIM1 encoder mode | PE9 = A (CH1), PE11 = B (CH2) |
| Encoder 3 | TIM3 (AF2) or TIM8 (AF3) | PC6 = A, PC7 = B |
| Encoder 4 | TIM5 (AF2) or TIM2 (AF1) | PA0 = A, PA1 = B. Both timers are 32-bit. |
| Encoder Z indexes | EXTI12..15 | PC12 (ENC1), PC13 (ENC2), PC14 (ENC3), PC15 (ENC4) |
| Optical sensors | EXTI10, 11, 3, 8 | PC10, PC11, PE3, PE8 |
| Buttons 1..6 | EXTI0, 1, 2, 6, 4, 5 | PB0, PB1, PB2, PB6, PB4, PB5 |
| I2C | I2C1 (PB8/PB9), I2C3 (PA8 SCL / PC9 SDA), AF4 | |
| SPI | SPI2 (PB13/14/15, AF5) + PD7 CS | |
| TMC2209 UART | GPIO bit-bang + a timer for bit timing | Section 5.1 |
| Step generation | 1 high-rate timer ISR (DDA) | Section 5.2 |

**Clock suggestion (STM32F446 facts):**
- HSE 8 MHz, PLLM = 4 (VCO input 2 MHz), PLLN = 180, PLLP = 2 → SYSCLK 180 MHz.
- Over-drive must be on. Flash latency 5 WS at 3.3 V.
- APB1 ≤ 45 MHz (/4), APB2 ≤ 90 MHz (/2). USART2/3 are on APB1, USART1 is on APB2.
- USB is not used, so PLLQ doesn't matter.

**CubeMX initial output levels (safety-critical):**
- The generated `MX_GPIO_Init()` writes each output pin's level *before* switching the pin to output mode, and CubeMX defaults that level to **Low**.
- Left at default, all 10 EN pins go Low at GPIO init, and every driver enables at power-on defaults before any UART setup. That is exactly the failure from the project history.
- Before that point the pins are inputs, and the 10 kΩ pull-ups keep the drivers off.
- In CubeMX, set the "GPIO output level" to:

| Pins | Initial level | Why |
|---|---|---|
| EN: PE0, PE14, PE6, PC8, PD0, PD3, PC4, PA4, PA7, PB10 | **High** | Drivers stay disabled |
| PDN_UART: PC2, PC1, PC0 (open-drain) | **High** (released) | Idle UART line |
| PD10 (RS-485 DE) | **Low** | Stay off the shared Y/Z pair |
| STEP: PE1, PE4, PE7, PE10, PD1, PD4, PA2, PA5, PA11, PB12 | **Low** | No spurious edge |

**Timer and CubeMX notes:**
- Enable the timer input filter (ICxFilter ≈ 10) on every encoder timer.
- Regenerating code in CubeMX can silently reassign timer pins. After every regeneration, check the encoder timer pins in `stm32f4xx_hal_msp.c` against this table.

**EXTI notes:**
- Every EXTI line number is used only once on this board, so there are no port conflicts.
- EXTI10–15 (optical sensors 1–2 and all four Z indexes) share the `EXTI15_10_IRQn` handler.
- EXTI5–9 (PB5, PB6, PE8) share `EXTI9_5_IRQn`.

---

## 5. Subsystem notes

### 5.1 TMC2209 over single-wire UART (bit-banged)

**Wiring facts**
- Each bus is one MCU pin (PC2 / PC1 / PC0) wired to the StepStick header position that is RESET (pin 13) on an A4988 footprint. That pin carries PDN_UART on the modules used.
- Each bus has a 1 kΩ pull-up to 3.3 V. MS3 (pin 12) and SLEEP (pin 14) are not connected.
- **[UNVERIFIED on this board]** The circuit is identical to the previous board revision, where UART worked with the same modules. The module brand and R_SENSE are unknown; ask the user.

**Suggested implementation**
- Configure the pin as **open-drain output with the pull-up off** (the board already has 1 kΩ).
  - Write 1 to release the line (idle high) and 0 to pull it low.
  - Read IDR to receive.
  - No direction switching is needed.
- TX and RX share the wire, so **you read back your own bytes**. Discard the echo before parsing the reply.
- Bit timing: use a hardware timer (or the DWT cycle counter). The TMC2209 auto-detects the baud rate from the sync nibble of each datagram.
  - The datasheet gives a wide range (roughly 9600 baud up to several hundred kbaud).
  - Start at 115200 or lower, because bit-banged jitter matters.
- Avoid long interrupts-off sections. A write datagram at 115200 is 8 B × 10 bit / 115200 ≈ 0.69 ms, plus the reply for reads. That would disturb step generation if it blocked the step ISR. A blocking UART in the main loop caused step loss on the earlier prototype. Either:
  - configure drivers at start-up and when stopped, or
  - make the bit-bang timer-driven at a priority that doesn't starve the step ISR.

**Protocol (from the TMC2209 datasheet; re-check against the datasheet revision you use)**
- **Write**, 8 bytes: `0x05` (sync + reserved), `addr` (0–3), `reg | 0x80`, `data[31:24]`, `data[23:16]`, `data[15:8]`, `data[7:0]`, `CRC`.
- **Read request**, 4 bytes: `0x05`, `addr`, `reg`, `CRC`.
- **Read reply**, 8 bytes: `0x05`, `0xFF` (master address), `reg`, 4 data bytes MSB first, `CRC`.
- CRC8, polynomial x⁸+x²+x+1, bits processed LSB-first (datasheet reference code):
  ```c
  uint8_t tmc_crc(const uint8_t *d, size_t n) {   // n = bytes excluding CRC
      uint8_t crc = 0;
      for (size_t i = 0; i < n; i++) {
          uint8_t b = d[i];
          for (int j = 0; j < 8; j++) {
              if ((crc >> 7) ^ (b & 0x01)) crc = (uint8_t)((crc << 1) ^ 0x07);
              else                         crc = (uint8_t)(crc << 1);
              b >>= 1;
          }
      }
      return crc;
  }
  ```
- Every driver on a bus sees every datagram; only the addressed one acts or replies.
- **With several drivers on one bus, SENDDELAY in SLAVECONF (0x03) must be ≥ 2.** The datasheet says values 0/1 are not allowed with multiple slaves. Set it first on every address.

**Key registers**

| Register | Address | Notes |
|---|---|---|
| GCONF | 0x00 | bit0 I_scale_analog, bit1 internal_Rsense, bit2 en_SpreadCycle, bit3 shaft, bit6 pdn_disable, bit7 mstep_reg_select, bit8 multistep_filt |
| GSTAT | 0x01 | reset, drv_err, uv_cp. Write 1 to clear. |
| IFCNT | 0x02 | Counts successful writes. Use it to verify writes. |
| SLAVECONF | 0x03 | SENDDELAY |
| IOIN | 0x06 | VERSION in bits 31:24 = **0x21**. A good "is it there" read. |
| IHOLD_IRUN | 0x10 | IHOLD[4:0], IRUN[12:8], IHOLDDELAY[19:16] |
| TPOWERDOWN | 0x11 | |
| TSTEP | 0x12 | |
| TPWMTHRS | 0x13 | |
| VACTUAL | 0x22 | Non-zero means the driver generates its own motion and STEP is ignored. |
| TCOOLTHRS / SGTHRS / SG_RESULT / COOLCONF | 0x14 / 0x40 / 0x41 / 0x42 | StallGuard / CoolStep |
| CHOPCONF | 0x6C | toff[3:0], vsense bit17, MRES[27:24] (0 = 256 … 8 = full step), intpol bit28, dedge bit29 |
| DRV_STATUS | 0x6F | |
| PWMCONF | 0x70 | |

**Must-do configuration on this board.** Do all of it **before driving any EN low**.

If EN goes low first, the drivers run at power-on defaults: current from the module Vref pot (I_scale_analog = 1), and microstep from the MS1/MS2 pins, which here are the address jumpers. In the project history this ordering mistake was the root cause of a large cluster of symptoms on earlier prototypes.
0. **GPIO init must not enable the drivers** (section 4, "CubeMX initial output levels"): EN pins start High, PDN_UART pins start High (released), DE Low, STEP Low.
1. **SLAVECONF first.** On each bus, write SLAVECONF (0x03) with SENDDELAY ≥ 2 to addresses 0–3. Writes need no reply, so this works before anything else. Writing to an address with no driver (bus 3 has only addresses 0 and 1) is harmless.
2. **Presence check.** Read IOIN (0x06) from each fitted address and expect VERSION = 0x21 in bits 31:24.
3. **GCONF as one whole word: `0x000001C0`.**
   - Bit 6 `pdn_disable = 1`: required when PDN_UART is used for UART.
   - Bit 7 `mstep_reg_select = 1`: MS1/MS2 are address pins here. Without this bit, each slot's microstep setting would follow its address jumpers.
   - Bit 8 `multistep_filt = 1`: the reset default, kept.
   - Bit 0 `I_scale_analog = 0`: current comes from IRUN/IHOLD over UART, not the pot. This is the project's chosen approach.
   - Bit 1 `internal_Rsense = 0`: the modules use external sense resistors, and 1 would rescale the current.
   - Bit 2 `en_SpreadCycle = 0` selects StealthChop. Set bit 2 (→ `0x000001C4`) if SpreadCycle is chosen. Bit 3 `shaft` is optional, for direction inversion.
4. **CHOPCONF by read-modify-write** (or start from the reset value `0x10000053`; check it against your datasheet revision). Change only MRES[27:24], intpol (bit 28), dedge (bit 29) and vsense (bit 17). **`toff = 0` disables the driver outputs**, so never write a CHOPCONF with toff[3:0] = 0 unless that is the intent.
5. Then IHOLD_IRUN (0x10) and TPOWERDOWN (0x11).
6. **Verify every write by IFCNT**, which increments on each accepted write. Read it before and after.
7. Only after all fitted addresses on all three buses are configured and verified, drive EN low for the axes in use.

**Detect driver resets at runtime.**
- If VMOT dips far enough, a TMC2209 resets and every register returns to its default. Causes include overloading the 60 W PSU, a loose input connector, or hot-plugging.
- The MCU may keep running on the buck and LDO; whether it does depends on the exact thresholds.
- With EN still low, the reset driver then runs on the Vref-pot current, with microsteps set by the MS pins, which are the address jumpers.
- So poll **GSTAT (0x01)** for its reset, uv_cp and drv_err bits. Do it periodically (when the bus is idle) and after any motion fault.
- On a reset: drive that driver's EN high, rerun steps 1–6 for it, clear GSTAT (write 1s), verify, then re-enable.
- The cost is one 4-byte read per driver now and then.

**TMC-API:** if you use ADI's TMC-API, define `TMC2209_IC_CACHE_COUNT` before including `TMC2209.h`, for example with a `-D` build flag.
- Its default is 1 (`#ifndef` guarded). It sets the first dimension of `tmc2209_shadowRegister[][]` and `tmc2209_dirtyBits[][]`.
- `tmc/ic/TMC2209/README.md` says to "increment its value to the number of chips connected". The earlier 2-driver setup used 2.
- `icID` indexes those arrays directly. Use icID 0–9 with a count of 10; icID 1–10 would need 11.
- `TMC2209_CACHE` and `TMC2209_ENABLE_TMC_CACHE` both default to 1.
- Map icID to (bus, node address) yourself, using the slot table in section 2. Note the README condition: node address + ADx < 255.
- Checked against TMC-API master on 2026-11-27.

Current formula: `I_rms = (CS+1)/32 · V_fs/(R_sense + 0.02 Ω) · 1/√2`, where `V_fs` = 0.325 V (vsense = 0) or 0.180 V (vsense = 1). R_sense depends on the module **[UNKNOWN, ask]**.

The PSU is only 24 V / 2.5 A (60 W) for all 10 axes. Choose IRUN, IHOLD and the number of simultaneously moving axes with that budget in mind. Use IHOLD < IRUN, with standstill reduction.

### 5.2 Step generation
- The 10 STEP pins are spread over ports A, B, D and E (table in section 2). Most are not on usable timer outputs, so don't plan on hardware PWM per axis without checking CubeMX.
- Recommended approach: one fixed-rate timer ISR (e.g. 20–50 kHz) running a DDA/Bresenham per axis.
  - Write STEP bits with one `BSRR` write per port, set and then clear.
  - Optionally set `CHOPCONF.dedge = 1` so each toggle is a step, which halves the ISR work.
  - The minimum STEP high/low time is about 100 ns (datasheet), so ISR-based toggling is fine.
  - Set DIR before the STEP edge.
- An alternative for velocity-mode axes is `VACTUAL` over UART. It needs UART traffic during motion; see the timing caveat in 5.1.
- Drivers are disabled after reset (EN pulled high). Drive EN low only once the driver is configured.

### 5.3 Encoders
- The encoders are **AMT102-V** (5 V quadrature). At 2048 PPR that is 4 × 2048 = **8192 counts/rev**. **[VERIFY]** the DIP setting with the user. Signals pass through CD4050 non-inverting buffers powered at 3.3 V.
- **Unplugged encoder ports float.** The `ENCx_A/B/Z_5` nets go straight from the connector to the CD4050 input, with no pull resistors (checked in the board file). An unplugged port can produce spurious counts and Z-line EXTI storms on `EXTI15_10_IRQn`. Enable Z interrupts only for axes that are configured as connected, and treat counts on unconfigured axes as noise.
- Enable the timer input filter (ICxFilter ≈ 10) on all encoder timers.
- Timer mapping is in section 4. TIM1/TIM3/TIM4 are 16-bit: extend them to 32 or 64 bits in software (overflow interrupt or frequent polling with a signed delta). TIM2/TIM5 are 32-bit.
- **Encoder 1 has A/B swapped on the timer channels.** Invert its polarity, or negate its count.
- The Z index goes to EXTI (section 4). Use it for homing or index verification.

### 5.4 Optical sensors and buttons
- **Optical sensors:**
  - LED driven at about 17.5 mA: `(3.3 V − Vf)/120 Ω` with Vf ≈ 1.2 V. The sensor part number is unknown; ask.
  - The signal is a phototransistor collector with a 10 kΩ pull-up. Beam clear → LOW. Beam blocked → HIGH. **Unplugged → HIGH** too.
  - So if a sensor is a limit or e-stop, treat HIGH as "stop". That makes a cut cable fail-safe.
  - There is no hardware filter: debounce in software, or qualify with a timer.
- **Buttons:** active-low. Each has a 10 kΩ pull-up and 100 nF to GND (τ = 1 ms), with the switch to GND through 100 Ω. A light software debounce (5–20 ms) is still advisable.
- Pin quirks:
  - PB4 (BUTTON5) and PA15 (M10_DIR) are JTAG pins after reset (NJTRST / JTDI, AF0). STM32F4 has no AFIO remap: configuring them as GPIO is enough. In CubeMX, set Debug = **Serial Wire** so it doesn't reserve them.
  - PB3 is SWO on the SWD header.
  - PB2 is BOOT1 at reset, which is irrelevant here because BOOT0 = 0.

### 5.5 RS-485 link
- USART3: PD8 TX → DI, PD9 RX ← RO, AF7. DE = PD10, active high, 10 kΩ pull-down, so the driver is off by default. /RE is tied to GND, so the receiver is always enabled.
- **Topology is full duplex:**
  - The main controller drives pair A/B (RJ45 pins 1–2), and every slave receives it.
  - Slaves drive pair Y/Z (pins 4–5) back to the master.
  - Consequences:
    - A slave never hears its own transmission or other slaves' transmissions, so there is no collision detection.
    - The protocol should be **master-polled**: a slave transmits only when addressed, and releases DE promptly.
- **DE release:** wait for **TC** (transmission complete), not TXE, before pulling DE low. The STM32F4 USART has no hardware DE.
- **Link:** about 20 m of Cat5e. The main controller is in another room (from the project history).
- **Bias and termination:**
  - The master has a fixed 110 Ω termination (R29) plus 560 Ω bias (R30 to 3.3 V on A, R31 to GND on B) on its receive pair, which is the slaves' Y/Z. Checked in the master board file.
  - **The last slave closes JP1 (A–B, 110 Ω) only. Leave JP2 (Y–Z) open.**
    - Idle differential voltage: `V_idle = 3.3 V · R_eq / (560 + 560 + R_eq)`, with `R_eq = R_T,master ∥ R_T,far ∥ R_in` and `R_in ≥ 12 kΩ`.
    - JP2 open: R_eq ≈ 109 Ω → V_idle ≈ 0.29 V, above the ±0.2 V receiver threshold.
    - JP2 fitted: R_eq ≈ 55 Ω → V_idle ≈ 0.15 V, so idle is not guaranteed and the master may read garbage between slave replies.
    - The ADM3491 fail-safe guarantees a high output only for open or floating inputs (datasheet), not for a terminated idle bus. That is why the bias voltage matters.
    - JP2 only matters for reflections at roughly ≥ 1 Mbps on this 20 m run. If you ever go that fast, the master bias must also drop to ≤ 330 Ω, which is a hardware change.
  - The slaves' receive pair (A/B) has **no bias resistors**. **The master should keep its DE permanently high**: it is the only driver on that pair, so the line never floats in normal operation.
  - **But the master's DE has a 10 kΩ pull-down (PG12)**, so while the master is in reset or booting, A/B is undriven and slaves can receive garbage. **Frame sync + CRC are mandatory, not optional.** Slaves must also tolerate and discard junk after a master reset.
- **Slave DE discipline:**
  - Slave DE has a 10 kΩ pull-down (R9), so a slave in reset stays off the shared Y/Z pair.
  - A hung slave with DE high jams the return pair for **all** slaves. Raise DE only for a TC-guarded transmission, and run the **IWDG** so a hung slave resets and releases the bus.
- **No hardware slave address.** The board has no RS-485 address DIP or jumper; JP3–JP22 are TMC2209 addresses. Each slave's bus address must be compiled in or stored in flash. Decide which with the user.
- The cable is a straight T568B Cat5e. Master J1 pins 1/2 (Y/Z) land on slave pins 1/2 (A/B), and 4/5 on 4/5.
- RJ45 pins 3/6 are spare wires reserved for future use (J2/J3 sockets). They are not used by firmware.
- Protocol is to be designed with the user. Suggestions to propose, not decisions:
  - Framing: slave address + length + command + payload + CRC-16.
  - Receive with USART IDLE-line interrupt + DMA.
  - Add a response timeout and retry on the master side.
  - Add a heartbeat or watchdog, so that a slave stops (disables) its motors if it loses the master.
- J5 LEDs (PE15 LED1, PB7 LED2) are probably active-low **[UNVERIFIED polarity]**. Use them for RX/TX or status indication.

### 5.6 Homing: no DIAG/INDEX
- The 16-pin StepStick socket carries **no DIAG or INDEX**. This was checked in the board file: the pins are GND, VDD, 1B, 1A, 2A, 2B, GND, VMOT, EN, MS1, MS2, MS3 (not connected), RESET position (PDN_UART), SLEEP (not connected), STEP and DIR.
- So there is no pin-based StallGuard (sensorless) homing. Home with the optical sensors or the encoders.
- The earlier firmware detected a stall like this:
  - Measure encoder counts over a **step-counted window**, i.e. per N commanded steps, not per fixed time.
  - Declare a stall when the counts fall **below 30 % of the expected count for consecutive windows**.
  - A step-counted window keeps the test independent of speed and acceleration.
- SG_RESULT can be polled over UART, but the bus is shared and bit-banged, so it's slow.

### 5.7 Debug and flashing
- **SWD only.**
  - Connect SWDIO (pin 3), SWCLK (pin 4), GND (pin 6), and preferably NRST (pin 2).
  - The board must be powered from 24 V.
  - A genuine ST-Link may use pin 1 (+3.3 V) as VTref sense. **Do not let a clone ST-Link drive 3.3 V into the board.**
- `printf` goes over USART2 → CH340 (COM port), or over ITM/SWO on PB3.
- Unconnected MCU pins (no trace on the board): PD11, PD14, PE12, PE13.
- **Bench safety, worth repeating to the user:**
  - **Latch-up.** Don't leave an externally powered device (Nucleo, USB-UART, logic analyser with its own supply) driving the UART1, I2C or SPI header pins while this board is unpowered. Current flows through the clamp diodes into the dead 3.3 V rail. A Nucleo was lost this way in the project history, and "5 V tolerant" doesn't help when unpowered.
  - **Q1 tab.** The tab and its screw are the raw, unfused input, while the mounting holes are GND. The manual covers this.

### 5.8 Firmware architecture: design intent from the project history (confirm with the user)
- **Klipper-style split:** the host plans motion and the MCU executes timing. Confirm with the user which device is the "host": the main controller or a PC behind it.
- **Superloop + interrupts, no RTOS.**
- **Table-driven** `Motor` / `InEnc` structs (arrays indexed by axis), not per-axis copy-pasted code.
- **Ratios as integer num/den accumulators with remainder carry**, for example steps per encoder count and gear ratios. These are drift-free; float accumulation drifts.
  - Example: 8192 counts/rev (AMT102-V at 2048 PPR) against 3200 microsteps/rev (1.8° motor, 1/16 microstepping) gives steps/count = 3200/8192 = **25/64**.
- **Never put a deadband or filter on encoder deltas before the fractional accumulator.** It throws counts away for good, so position drifts. In the project history this was the root cause of the earlier slow-speed motion failure. Filter *after* accumulation, or on the derived velocity, if at all.
- Encoder timers use the input filter (ICxFilter ≈ 10).

---

## 6. Main controller (other board): what matters for the link

- **KiCad project:** `D:\endoscope_control_box_v1\endoscope_control_box_v1\` on the hardware PC. It has its own firmware project; ask the user where it lives.
- **MCU:** STM32F446ZET6 (LQFP-144), 8 MHz HSE, SWD on a 4-pin socket (SWDIO, SWCLK, SWO, GND).
- **Power:** 5 V barrel jack → IRLML6401 reverse protection → +5 V → AP2114 → +3.3 V.
- **RS-485:**
  - USART1, with PA9 = TX → DI and PA10 = RX ← RO. DE = PG12 (10 kΩ pull-down). /RE is tied low.
  - RJ45 J1 pinout: 1 Y, 2 Z, 3/6 spare (to J23), 4 A, 5 B, 7/8 GND.
  - Fixed 110 Ω across A/B, plus 560 Ω bias (A to 3.3 V, B to GND).
  - The RJ45 LEDs are driven through TPL7407 U3 OUT6/OUT7 from PD14/PD15. A high input sinks, so the LED is on.
- **Operator inputs, at a glance** (useful when designing the command set):
  - 9 quadrature encoders: ENC1–4 come in on the DE-15 "Handheld controller", ENC5 on the DE-15 "Feeder controller", and ENC6–9 on JST 5-pin.
  - 12 analog inputs, ADC1–12 (pots), on 3-pin JST.
  - 12 buttons on PG0–PG11.
  - I2C1 (handheld DE-15), I2C2 (feeder DE-15 and a JST), SPI2, SPI3.
  - 12 sink outputs through 2× TPL7407 to a 2×12 header J22 (even pins are +3.3 V). There is also a 32-pin spare GPIO header J10.
- **Future nodes** (from the project history):
  - A **feeder control board** (2 steppers + 1 encoder) is under review as the next slave on this bus.
  - The **FAIRINO** cobot's flange RS-485 is **2-wire half-duplex**, so it **cannot join this 4-wire full-duplex bus**. A robot link needs a separate port, for example this board's UART1 header plus an external half-duplex transceiver, as a Modbus RTU slave at 115200 8N1. The robot end is always master, and host commands are ≤ 16 B.
  - Details are in the project doc `fairino-rs485-compatibility.md`; ask the user for it.
- **Main-controller hardware limits to check in CubeMX** (seen while reading the board file, not verified on hardware):
  - **Flag this to the user rather than designing around it (rule 3).** The project history planned 6 hardware-decoded encoders (TIM1–TIM5, TIM8) plus 3 software ones (PF0–PF5).
  - The board file shows only **5** encoder-capable pin pairs: ENC1 PA0/PA1 on TIM2 or TIM5, ENC2 PC6/PC7 on TIM8, ENC3 PA6/PA7 on TIM3, ENC4 PE9/PE11 on TIM1, ENC5 PD12/PD13 on TIM4.
  - **ENC6 is on PB8/PB9.** Those are TIM4_CH3/CH4 (encoder mode only works on CH1/CH2), and TIM10/TIM11 are single-channel. PB8/PB9 also share EXTI8/9 with the PF8/PF9 Z lines (ENC3/ENC4 Z). If the main controller board is already built, ENC6 needs polled software decoding.
  - ENC7–9 (PF0–PF5) are software-decoded, as planned.
  - The PF0–PF5 vs PG0–PG5 (buttons) EXTI overlap doesn't matter, because the buttons are polled by design.

---

## 7. Suggested bring-up order

1. **Power.** Check with StepSticks and motors removed: D3 lit, +5 V on J22 pin 1, +3.3 V on I2C1 pin 4.
2. **SWD.** Connect, set the clock to 180 MHz, and blink a J5 LED (PE15/PB7). Confirm the LED polarity and record it.
3. **Console.** Print over USART2/CH340 at 115200.
4. **Inputs.** Read the 6 buttons and 4 optical sensors and print their states (expect HIGH with sensors unplugged).
5. **TMC2209, per bus.** Follow the order in section 5.1:
   - Write SLAVECONF (SENDDELAY ≥ 2) to addresses 0–3.
   - Read IOIN from each fitted address and expect VERSION 0x21.
   - Write GCONF = `0x000001C0` and check that IFCNT increments.
   - Then CHOPCONF (read-modify-write, toff ≠ 0) and IHOLD_IRUN.
   - Report any non-responding address to the user (module type, address jumpers).
6. **First motor.** One motor at low IRUN: EN low, slow steps, check direction.
7. **Encoders.** Counts, direction (remember ENC1 is inverted) and Z interrupt.
8. **RS-485.** Echo or loopback test with the main controller, then implement the agreed protocol.

---

## 8. Open questions (ask the user; record answers in section 9)

- [ ] Axis mapping: M1–M10, ENC1–4, optical sensors 1–4, BUTTON1–6.
- [ ] RS-485 protocol: baud (20 m link; ≥ 1 Mbps would need hardware changes), framing (sync + CRC mandatory), command set, timeouts, fault behaviour (stop motors on link loss).
- [ ] Slave address: compiled in or stored in flash (no hardware address pins).
- [ ] Who is the "host" in the Klipper-style split: the main controller or a PC?
- [ ] Motors: model, rated current, microstepping, speed and acceleration limits per axis.
- [ ] StepStick module brand and R_SENSE, needed for the IRUN → current formula. `I_scale_analog = 0` is the project's chosen approach.
- [ ] Encoder model and PPR setting (AMT102?).
- [ ] Optical sensor part number; role of each sensor (home, limit or e-stop).
- [ ] Where the old demo code is, and what parts of its behaviour to keep.
- [ ] Toolchain, framework, programmer, repository layout.
- [ ] Location of the main-controller firmware project.

---

## 9. Decisions log

*(empty; append dated decisions here as they are made with the user)*

---

## 10. Files (hardware folder)

| Path | Content |
|---|---|
| `endoscope_kicad_files_v2.kicad_pcb` | Board file (authoritative) |
| `power / uC / steppers / sensors .kicad_sch` | Schematics |
| `docs/manual/main.pdf` (+ `main.tex`) | Korean user manual |
| `docs/mechanical/*.step, *.dxf` | 3D model and outline |
| `docs/pinout/*.pdf` | A3 pinout drawings (pin labels and MCU pins on the board plot): `motor_controller_v2_pinout.pdf` (this board), `control_box_v1_pinout.pdf` (main controller). Generated from the board files by `make_slave.py` / `make_master.py`. |
| `jlc/out/` | Fabrication outputs (gerbers, BOM, CPL) |
| `autoroute_kit/autoroute/CLAUDE.md` | Hardware routing and review log. Not needed for firmware. |
