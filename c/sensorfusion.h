/*
 * sensorfusion.h — C API for the three attitude filters.
 *
 * Each filter is a plain struct (state laid out so ctypes can mirror it) with an
 * `init` and an `update`. `update` takes an explicit dt and the raw accel (g) and
 * gyro (rad/s) vectors, writes the new quaternion to q_out, and also leaves it in
 * the struct's `q`. The Python binding (cbind/native.py) owns dt bookkeeping so
 * the C side stays a pure math hot-path, which is what the benchmark measures.
 */
#ifndef SENSORFUSION_H
#define SENSORFUSION_H

#ifdef _WIN32
#define SF_EXPORT __declspec(dllexport)
#else
#define SF_EXPORT __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Complementary -------------------------------------------------- */
typedef struct {
    double q[4];
    double alpha;
    double accel_reject;
} comp_t;

SF_EXPORT void comp_init(comp_t* f, double alpha, double accel_reject);
SF_EXPORT void comp_update(comp_t* f, double dt, const double accel[3],
                           const double gyro[3], double q_out[4]);

/* ---- Madgwick ------------------------------------------------------- */
typedef struct {
    double q[4];
    double beta;
} madgwick_t;

SF_EXPORT void madgwick_init(madgwick_t* f, double beta);
SF_EXPORT void madgwick_update(madgwick_t* f, double dt, const double accel[3],
                               const double gyro[3], double q_out[4]);

/* ---- EKF ------------------------------------------------------------ */
typedef struct {
    double q[4];
    double P[16];        /* 4x4 row-major covariance */
    double process_var;
    double accel_var;
} ekf_t;

SF_EXPORT void ekf_init(ekf_t* f, double process_var, double accel_var);
SF_EXPORT void ekf_update(ekf_t* f, double dt, const double accel[3],
                          const double gyro[3], double q_out[4]);

#ifdef __cplusplus
}
#endif

#endif /* SENSORFUSION_H */
