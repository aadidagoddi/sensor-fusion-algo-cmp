/* complementary.c — see src/sensorfusion/filters/complementary.py */
#include "sensorfusion.h"
#include "quaternion.h"

SF_EXPORT void comp_init(comp_t* f, double alpha, double accel_reject) {
    f->q[0] = 1.0; f->q[1] = f->q[2] = f->q[3] = 0.0;
    f->alpha = alpha;
    f->accel_reject = accel_reject;
}

SF_EXPORT void comp_update(comp_t* f, double dt, const double accel[3],
                           const double gyro[3], double q_out[4]) {
    /* 1. Gyro prediction. */
    double q_pred[4];
    q_integrate(f->q, gyro, dt, q_pred);

    /* 2. Accept the accelerometer only when it looks like ~1 g of gravity. */
    double an = sqrt(accel[0]*accel[0] + accel[1]*accel[1] + accel[2]*accel[2]);
    if (an > 1e-6 && fabs(an - 1.0) <= f->accel_reject) {
        double a[3] = {accel[0]/an, accel[1]/an, accel[2]/an};
        double g[3];
        q_gravity_body(q_pred, g);

        /* 3. Body-frame correction: axis = a_meas × g_pred. */
        double axis[3] = {
            a[1]*g[2] - a[2]*g[1],
            a[2]*g[0] - a[0]*g[2],
            a[0]*g[1] - a[1]*g[0]
        };
        double s = sqrt(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2]);
        double c = a[0]*g[0] + a[1]*g[1] + a[2]*g[2];
        if (c > 1.0) c = 1.0; else if (c < -1.0) c = -1.0;
        if (s > 1e-9) {
            double angle = atan2(s, c);
            double gain = 1.0 - f->alpha;
            double axn[3] = {axis[0]/s, axis[1]/s, axis[2]/s};
            double dq[4], qn[4];
            q_from_axis_angle(axn, gain * angle, dq);
            q_mul(q_pred, dq, qn);
            q_copy(qn, q_pred);
        }
    }

    q_normalize(q_pred);
    q_copy(q_pred, f->q);
    q_copy(q_pred, q_out);
}
