/* ekf.c — see src/sensorfusion/filters/ekf.py
 *
 * Fixed-size linear algebra (4x4 state covariance, 3x3 innovation) written out
 * explicitly. Matrices are row-major double arrays.
 */
#include "sensorfusion.h"
#include "quaternion.h"

/* C[n x p] = A[n x m] * B[m x p] */
static void matmul(const double* A, int n, int m, const double* B, int p,
                   double* C) {
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < p; ++j) {
            double s = 0.0;
            for (int k = 0; k < m; ++k) s += A[i*m + k] * B[k*p + j];
            C[i*p + j] = s;
        }
}

/* Out[m x n] = transpose(A[n x m]) */
static void transpose(const double* A, int n, int m, double* Out) {
    for (int i = 0; i < n; ++i)
        for (int j = 0; j < m; ++j) Out[j*n + i] = A[i*m + j];
}

/* Right-multiplication matrix M (4x4) so that M @ q == q (X) p. */
static void right_mult_matrix(const double p[4], double M[16]) {
    double pw = p[0], px = p[1], py = p[2], pz = p[3];
    double tmp[16] = {
        pw, -px, -py, -pz,
        px,  pw,  pz, -py,
        py, -pz,  pw,  px,
        pz,  py, -px,  pw
    };
    for (int i = 0; i < 16; ++i) M[i] = tmp[i];
}

/* Measurement Jacobian H = d h(q)/d q (3x4). */
static void measurement_jacobian(const double q[4], double H[12]) {
    double w = q[0], x = q[1], y = q[2], z = q[3];
    double tmp[12] = {
        -2.0*y, 2.0*z, -2.0*w, 2.0*x,
         2.0*x, 2.0*w,  2.0*z, 2.0*y,
         0.0,  -4.0*x, -4.0*y, 0.0
    };
    for (int i = 0; i < 12; ++i) H[i] = tmp[i];
}

/* In-place 3x3 inverse (cofactor method). Returns 0 on success. */
static int inv3(const double A[9], double Inv[9]) {
    double a = A[0], b = A[1], c = A[2];
    double d = A[3], e = A[4], f = A[5];
    double g = A[6], h = A[7], i = A[8];
    double det = a*(e*i - f*h) - b*(d*i - f*g) + c*(d*h - e*g);
    if (det > -1e-18 && det < 1e-18) return -1;
    double inv_det = 1.0 / det;
    Inv[0] =  (e*i - f*h) * inv_det;
    Inv[1] = -(b*i - c*h) * inv_det;
    Inv[2] =  (b*f - c*e) * inv_det;
    Inv[3] = -(d*i - f*g) * inv_det;
    Inv[4] =  (a*i - c*g) * inv_det;
    Inv[5] = -(a*f - c*d) * inv_det;
    Inv[6] =  (d*h - e*g) * inv_det;
    Inv[7] = -(a*h - b*g) * inv_det;
    Inv[8] =  (a*e - b*d) * inv_det;
    return 0;
}

SF_EXPORT void ekf_init(ekf_t* f, double process_var, double accel_var) {
    f->q[0] = 1.0; f->q[1] = f->q[2] = f->q[3] = 0.0;
    for (int i = 0; i < 16; ++i) f->P[i] = 0.0;
    for (int i = 0; i < 4; ++i) f->P[i*4 + i] = 1e-3;
    f->process_var = process_var;
    f->accel_var = accel_var;
}

SF_EXPORT void ekf_update(ekf_t* f, double dt, const double accel[3],
                          const double gyro[3], double q_out[4]) {
    /* --- Predict --- */
    double theta[3] = {gyro[0]*dt, gyro[1]*dt, gyro[2]*dt};
    double angle = sqrt(theta[0]*theta[0] + theta[1]*theta[1] + theta[2]*theta[2]);
    double dq[4];
    if (angle < 1e-9) {
        dq[0] = 1.0; dq[1] = 0.5*theta[0]; dq[2] = 0.5*theta[1]; dq[3] = 0.5*theta[2];
    } else {
        q_from_axis_angle(theta, angle, dq);
    }

    double F[16];
    right_mult_matrix(dq, F);

    double q_pred[4];
    matmul(F, 4, 4, f->q, 1, q_pred);   /* q_pred = F @ q (4x1) */
    q_normalize(q_pred);

    /* P_pred = F P F^T + Q */
    double FP[16], Ft[16], P_pred[16];
    matmul(F, 4, 4, f->P, 4, FP);
    transpose(F, 4, 4, Ft);
    matmul(FP, 4, 4, Ft, 4, P_pred);
    for (int i = 0; i < 4; ++i) P_pred[i*4 + i] += f->process_var;

    /* --- Update (accelerometer) --- */
    double an = sqrt(accel[0]*accel[0] + accel[1]*accel[1] + accel[2]*accel[2]);
    if (an < 1e-6) {
        for (int i = 0; i < 16; ++i) f->P[i] = P_pred[i];
        q_copy(q_pred, f->q);
        q_copy(q_pred, q_out);
        return;
    }
    double z[3] = {accel[0]/an, accel[1]/an, accel[2]/an};

    double h[3];
    q_gravity_body(q_pred, h);
    double H[12], Ht[12];
    measurement_jacobian(q_pred, H);
    transpose(H, 3, 4, Ht);

    /* S = H P_pred H^T + R  (3x3) */
    double PHt[12], S[9];
    matmul(P_pred, 4, 4, Ht, 3, PHt);   /* (4x3) */
    matmul(H, 3, 4, PHt, 3, S);         /* (3x3) */
    for (int i = 0; i < 3; ++i) S[i*3 + i] += f->accel_var;

    double Sinv[9];
    if (inv3(S, Sinv) != 0) {           /* singular: skip correction */
        for (int i = 0; i < 16; ++i) f->P[i] = P_pred[i];
        q_copy(q_pred, f->q);
        q_copy(q_pred, q_out);
        return;
    }

    /* K = P_pred H^T S^{-1}  (4x3) */
    double K[12];
    matmul(PHt, 4, 3, Sinv, 3, K);

    /* q = normalize(q_pred + K @ innovation) */
    double y[3] = {z[0]-h[0], z[1]-h[1], z[2]-h[2]};
    double Ky[4];
    matmul(K, 4, 3, y, 1, Ky);
    double q_upd[4] = {
        q_pred[0]+Ky[0], q_pred[1]+Ky[1], q_pred[2]+Ky[2], q_pred[3]+Ky[3]
    };
    q_normalize(q_upd);

    /* P = (I - K H) P_pred */
    double KH[16], P_new[16];
    matmul(K, 4, 3, H, 4, KH);          /* (4x4) */
    for (int i = 0; i < 16; ++i) KH[i] = -KH[i];
    for (int i = 0; i < 4; ++i) KH[i*4 + i] += 1.0;
    matmul(KH, 4, 4, P_pred, 4, P_new);

    for (int i = 0; i < 16; ++i) f->P[i] = P_new[i];
    q_copy(q_upd, f->q);
    q_copy(q_upd, q_out);
}
