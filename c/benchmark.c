/*
 * benchmark.c — pure-C per-update timing (no Python / ctypes overhead).
 *
 * Builds a fixed batch of synthetic samples, then times each filter processing
 * the batch several times and reports the best ns/update. Compare against the
 * Python-driven numbers from `python -m sensorfusion benchmark` to see the cost
 * of the FFI boundary versus the math itself.
 *
 * Built by c/build.bat into c/build/sensorfusion_bench.exe.
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include "sensorfusion.h"

#define N_SAMPLES 200000
#define REPEATS   5

static double accel[N_SAMPLES][3];
static double gyro[N_SAMPLES][3];

static void make_batch(void) {
    /* A gentle wobble: gravity in a slowly rotating body frame + small gyro. */
    for (int i = 0; i < N_SAMPLES; ++i) {
        double t = i * 0.01;
        double roll = 0.6 * sin(2*M_PI*0.20*t);
        double pitch = 0.4 * sin(2*M_PI*0.13*t + 1.0);
        /* approximate body-frame gravity for small angles */
        accel[i][0] = -sin(pitch);
        accel[i][1] =  sin(roll) * cos(pitch);
        accel[i][2] =  cos(roll) * cos(pitch);
        gyro[i][0] = 0.6 * 2*M_PI*0.20 * cos(2*M_PI*0.20*t);
        gyro[i][1] = 0.4 * 2*M_PI*0.13 * cos(2*M_PI*0.13*t + 1.0);
        gyro[i][2] = 0.0;
    }
}

static double now_ns(void) {
    struct timespec ts;
    timespec_get(&ts, TIME_UTC);
    return ts.tv_sec * 1e9 + ts.tv_nsec;
}

#define BENCH(label, init_call, update_call)                         \
    do {                                                             \
        double best = 1e30;                                          \
        double q_out[4];                                             \
        for (int r = 0; r < REPEATS; ++r) {                          \
            init_call;                                               \
            double t0 = now_ns();                                    \
            for (int i = 0; i < N_SAMPLES; ++i) {                    \
                update_call;                                         \
            }                                                        \
            double per = (now_ns() - t0) / N_SAMPLES;                \
            if (per < best) best = per;                              \
        }                                                            \
        printf("%-16s %10.1f ns/update  %14.0f updates/s\n",         \
               label, best, 1e9 / best);                             \
    } while (0)

int main(void) {
    make_batch();
    const double dt = 0.01;

    comp_t comp; madgwick_t mad; ekf_t ekf;

    printf("pure-C benchmark: best of %d passes over %d samples\n\n",
           REPEATS, N_SAMPLES);

    BENCH("Complementary",
          comp_init(&comp, 0.98, 0.25),
          comp_update(&comp, dt, accel[i], gyro[i], q_out));
    BENCH("Madgwick",
          madgwick_init(&mad, 0.1),
          madgwick_update(&mad, dt, accel[i], gyro[i], q_out));
    BENCH("EKF",
          ekf_init(&ekf, 1e-6, 1e-2),
          ekf_update(&ekf, dt, accel[i], gyro[i], q_out));

    return 0;
}
