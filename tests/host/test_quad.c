/* PC test of the master's software quadrature decoder (master/drv/quad_soft.c). */
#include <stdio.h>
#include <stdlib.h>
#include "quad_soft.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* Quadrature levels (A, B) for an encoder at position "count": A leads B going up. */
static uint32_t ab_bits(int32_t count)
{
    static const uint8_t seq[4] = { 0x0, 0x1, 0x3, 0x2 };   /* bit0 = A, bit1 = B */
    return seq[((count % 4) + 4) % 4];
}

/* Port value for three encoders on pins 0/1, 2/3, 4/5 (A = even pin, B = odd pin). */
static uint32_t port_of(const int32_t pos[3])
{
    uint32_t v = 0;
    for (int i = 0; i < 3; i++)
        v |= ab_bits(pos[i]) << (2 * i);
    return v | 0xFFC0u;     /* unrelated pins of the port are high: must not matter */
}

int main(void)
{
    int32_t pos[3] = { 0, 0, 0 };

    /* 1. three encoders turning at different speeds and directions, sampled faster than they move */
    quad_soft_init(port_of(pos));
    uint32_t seed = 7;
    for (int n = 0; n < 2000000; n++) {
        seed = seed * 1664525u + 1013904223u;
        if ((seed >> 28) < 5) pos[0]++;                     /* forward, about 62500 edges/s */
        if (((seed >> 20) & 0xFF) < 40) pos[1]--;           /* reverse */
        if (((seed >> 12) & 0xFF) < 3) pos[2] += (n < 1000000) ? 1 : -1;    /* forward, then back */
        quad_soft_sample(port_of(pos));
    }
    for (int i = 0; i < 3; i++) {
        CHECK(quad_soft_count(i) == pos[i], "encoder %d: decoded %ld, real %ld", i, (long)quad_soft_count(i), (long)pos[i]);
        CHECK(quad_soft_errors(i) == 0, "encoder %d: %lu errors without missed samples", i, (unsigned long)quad_soft_errors(i));
    }
    printf("decoded %ld / %ld / %ld counts without error\n", (long)pos[0], (long)pos[1], (long)pos[2]);

    /* 2. one full turn at the fastest rate that still gives one sample per edge */
    pos[0] = pos[1] = pos[2] = 0;
    quad_soft_init(port_of(pos));
    for (int n = 0; n < 8192; n++) {
        pos[0]++;
        quad_soft_sample(port_of(pos));
    }
    CHECK(quad_soft_count(0) == 8192 && quad_soft_errors(0) == 0, "one turn at one edge per sample: %ld", (long)quad_soft_count(0));
    printf("one sample per edge at %u Hz = %u turns per second of a 2048 PPR encoder\n",
           (unsigned)QUAD_SOFT_RATE_HZ, (unsigned)(QUAD_SOFT_RATE_HZ / 8192u));

    /* 3. too fast (two edges between samples): counted as an error, never as a wrong direction */
    quad_soft_init(port_of(pos));
    int32_t start = quad_soft_count(0);
    for (int n = 0; n < 1000; n++) {
        pos[0] += 2;
        quad_soft_sample(port_of(pos));
    }
    CHECK(quad_soft_errors(0) == 1000, "skipped edges must be counted as errors (%lu)", (unsigned long)quad_soft_errors(0));
    CHECK(quad_soft_count(0) == start, "skipped edges must not move the count (%ld)", (long)(quad_soft_count(0) - start));

    /* 4. a floating input toggling wildly costs nothing but errors and jitter of +-1 */
    pos[0] = pos[1] = pos[2] = 0;
    quad_soft_init(port_of(pos));
    for (int n = 0; n < 100000; n++) {
        seed = seed * 1664525u + 1013904223u;
        quad_soft_sample((seed >> 13) & 0x3Fu);
    }
    CHECK(labs((long)quad_soft_count(0)) < 3000, "random input drifts like a random walk, not systematically (%ld)", (long)quad_soft_count(0));

    printf(fails ? "test_quad: %d FAILURES\n" : "test_quad: all checks passed\n", fails);
    return fails ? 1 : 0;
}
