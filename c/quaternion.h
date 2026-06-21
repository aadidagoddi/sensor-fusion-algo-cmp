/*
 * quaternion.h — minimal quaternion algebra mirroring
 * src/sensorfusion/quaternion.py one-to-one.
 *
 * Quaternions are double[4] in scalar-first order {w, x, y, z}, body-to-world.
 * All functions are static inline so each translation unit gets its own copy
 * with no link-time dependencies.
 */
#ifndef SF_QUATERNION_H
#define SF_QUATERNION_H

#include <math.h>

static inline void q_copy(const double a[4], double out[4]) {
    out[0] = a[0]; out[1] = a[1]; out[2] = a[2]; out[3] = a[3];
}

/* Hamilton product out = a (X) b (out may not alias a or b). */
static inline void q_mul(const double a[4], const double b[4], double out[4]) {
    out[0] = a[0]*b[0] - a[1]*b[1] - a[2]*b[2] - a[3]*b[3];
    out[1] = a[0]*b[1] + a[1]*b[0] + a[2]*b[3] - a[3]*b[2];
    out[2] = a[0]*b[2] - a[1]*b[3] + a[2]*b[0] + a[3]*b[1];
    out[3] = a[0]*b[3] + a[1]*b[2] - a[2]*b[1] + a[3]*b[0];
}

static inline void q_normalize(double q[4]) {
    double n = sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if (n < 1e-12) { q[0] = 1.0; q[1] = q[2] = q[3] = 0.0; return; }
    double inv = 1.0 / n;
    q[0] *= inv; q[1] *= inv; q[2] *= inv; q[3] *= inv;
}

/* Unit quaternion for rotation of `angle` rad about (already non-zero) axis. */
static inline void q_from_axis_angle(const double axis[3], double angle,
                                     double out[4]) {
    double n = sqrt(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2]);
    if (n < 1e-12) { out[0] = 1.0; out[1] = out[2] = out[3] = 0.0; return; }
    double half = 0.5 * angle;
    double s = sin(half) / n;
    out[0] = cos(half);
    out[1] = axis[0]*s; out[2] = axis[1]*s; out[3] = axis[2]*s;
}

/* q_dot = 0.5 * q (X) [0, omega]. */
static inline void q_derivative(const double q[4], const double omega[3],
                                double out[4]) {
    double w[4] = {0.0, omega[0], omega[1], omega[2]};
    q_mul(q, w, out);
    out[0] *= 0.5; out[1] *= 0.5; out[2] *= 0.5; out[3] *= 0.5;
}

/* Propagate q by body rate omega over dt (exponential map), re-normalized. */
static inline void q_integrate(const double q[4], const double omega[3],
                               double dt, double out[4]) {
    double theta[3] = {omega[0]*dt, omega[1]*dt, omega[2]*dt};
    double angle = sqrt(theta[0]*theta[0] + theta[1]*theta[1] + theta[2]*theta[2]);
    double dq[4];
    if (angle < 1e-9) {
        dq[0] = 1.0; dq[1] = 0.5*theta[0]; dq[2] = 0.5*theta[1]; dq[3] = 0.5*theta[2];
    } else {
        q_from_axis_angle(theta, angle, dq);
    }
    q_mul(q, dq, out);
    q_normalize(out);
}

/* Third row of R(q): the world-up direction expressed in the body frame. */
static inline void q_gravity_body(const double q[4], double g[3]) {
    double w = q[0], x = q[1], y = q[2], z = q[3];
    g[0] = 2.0 * (x*z - w*y);
    g[1] = 2.0 * (y*z + w*x);
    g[2] = 1.0 - 2.0 * (x*x + y*y);
}

#endif /* SF_QUATERNION_H */
