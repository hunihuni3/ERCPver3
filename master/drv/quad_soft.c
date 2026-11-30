#include "quad_soft.h"

static volatile int32_t s_count[QUAD_SOFT_N];
static volatile uint32_t s_err[QUAD_SOFT_N];
static uint8_t s_prev[QUAD_SOFT_N];

/* Index = previous AB (2 bits) : current AB (2 bits), with A = even pin, B = odd pin.
 * +1 / -1 for a valid single-line change, 0 for no change, 2 when both lines changed
 * (a sample was missed). The counting direction matches a hardware timer in encoder
 * mode with A on channel 1 and B on channel 2: A leading B counts up. */
static const int8_t quad_step[16] = {
     0, -1, +1,  2,
    +1,  0,  2, -1,
    -1,  2,  0, +1,
     2, +1, -1,  0
};

static inline uint8_t ab_of(uint32_t bits, int i)
{
    return (uint8_t)((((bits >> (2 * i)) & 1u) << 1) | ((bits >> (2 * i + 1)) & 1u));
}

void quad_soft_init(uint32_t port_bits)
{
    for (int i = 0; i < QUAD_SOFT_N; i++) {
        s_prev[i] = ab_of(port_bits, i);
        s_count[i] = 0;
        s_err[i] = 0;
    }
}

void quad_soft_sample(uint32_t port_bits)
{
    for (int i = 0; i < QUAD_SOFT_N; i++) {
        uint8_t ab = ab_of(port_bits, i);
        int8_t s = quad_step[(s_prev[i] << 2) | ab];
        s_prev[i] = ab;
        if (s == 2)
            s_err[i]++;
        else
            s_count[i] += s;
    }
}

int32_t quad_soft_count(int i)
{
    return s_count[i];
}

uint32_t quad_soft_errors(int i)
{
    return s_err[i];
}
