/* madgwick.c — see src/sensorfusion/filters/madgwick.py */
#include "sensorfusion.h"
#include "quaternion.h"

SF_EXPORT void madgwick_init(madgwick_t* f, double beta) {
    f->q[0] = 1.0; f->q[1] = f->q[2] = f->q[3] = 0.0;
    f->beta = beta;
}

SF_EXPORT void madgwick_update(madgwick_t* f, double dt, const double accel[3],
                               const double gyro[3], double q_out[4]) {
    double w = f->q[0], x = f->q[1], y = f->q[2], z = f->q[3];

    /* Gyro-only quaternion derivative. */
    double qdot[4];
    q_derivative(f->q, gyro, qdot);

    double an = sqrt(accel[0]*accel[0] + accel[1]*accel[1] + accel[2]*accel[2]);
    if (an > 1e-6) {
        double ax = accel[0]/an, ay = accel[1]/an, az = accel[2]/an;

        /* Objective f(q): predicted body-gravity minus measured accel. */
        double f0 = 2.0*(x*z - w*y) - ax;
        double f1 = 2.0*(y*z + w*x) - ay;
        double f2 = (1.0 - 2.0*(x*x + y*y)) - az;

        /* grad = J^T f, with the 3x4 Jacobian J = df/dq. */
        double g0 = -2.0*y*f0 + 2.0*x*f1;
        double g1 =  2.0*z*f0 + 2.0*w*f1 - 4.0*x*f2;
        double g2 = -2.0*w*f0 + 2.0*z*f1 - 4.0*y*f2;
        double g3 =  2.0*x*f0 + 2.0*y*f1;

        double gn = sqrt(g0*g0 + g1*g1 + g2*g2 + g3*g3);
        if (gn > 1e-12) {
            double k = f->beta / gn;
            qdot[0] -= k*g0; qdot[1] -= k*g1; qdot[2] -= k*g2; qdot[3] -= k*g3;
        }
    }

    double qn[4] = {
        w + qdot[0]*dt, x + qdot[1]*dt, y + qdot[2]*dt, z + qdot[3]*dt
    };
    q_normalize(qn);
    q_copy(qn, f->q);
    q_copy(qn, q_out);
}
