# Extended Kalman Filter (quaternion state, 6-axis)

**Code:** [`filters/ekf.py`](../src/sensorfusion/filters/ekf.py)
· [`c/ekf.c`](../c/ekf.c)

The EKF is the statistically principled member of the trio. Where the other two
use a *fixed* gain (`1-α`, `β`), the EKF computes the optimal gain every step from
an explicit model of how uncertain the state and the measurement are. The price
is bookkeeping: a covariance matrix, a Jacobian linearization, and a matrix
inverse per update.

## State and covariance

$$ x = q = [w,x,y,z], \qquad P \in \mathbb{R}^{4\times4}. $$

`P` is the covariance of the orientation estimate — our uncertainty about each
quaternion component. We keep `q` unit-length by renormalizing after each step
(a pragmatic 4-state quaternion EKF; the fully rigorous alternative is a 3-state
error-state / multiplicative EKF).

## Prediction (gyro as control input)

Over one step the quaternion is propagated by the integration delta
`dq = \exp(\tfrac12[0,\omega]dt)`:

$$ q^- = q \otimes dq. $$

Right-multiplication by `dq` is **linear in `q`**, so the state-transition
Jacobian is simply the 4×4 matrix that represents that product:

$$ q^- = F\,q, \qquad
F = \Omega_R(dq) =
\begin{bmatrix}
 d_w & -d_x & -d_y & -d_z \\
 d_x &  d_w &  d_z & -d_y \\
 d_y & -d_z &  d_w &  d_x \\
 d_z &  d_y & -d_x &  d_w
\end{bmatrix}, \quad dq = [d_w,d_x,d_y,d_z]. $$

The covariance propagates with the process noise `Q = q_\text{proc} I`:

$$ P^- = F P F^\top + Q. $$

## Measurement update (accelerometer = gravity direction)

The measurement model is the same gravity-direction bridge the other filters use,
`h(q) = R(q)^\top[0,0,1]`, with Jacobian `H = \partial h/\partial q` — **identical
to the Madgwick Jacobian** `J`. With normalized accel `z` and measurement noise
`R = r\,I`:

$$
\begin{aligned}
y &= z - h(q^-) && \text{(innovation)} \\
S &= H P^- H^\top + R && \text{(innovation covariance, } 3\times3) \\
K &= P^- H^\top S^{-1} && \text{(Kalman gain, } 4\times3) \\
q &= \text{normalize}(q^- + K\,y) \\
P &= (I - K H)\,P^-.
\end{aligned}
$$

The only matrix inverse is the 3×3 `S^{-1}`, done in closed form (cofactors) in
both the Python and C versions.

## What the covariance buys you

- **Adaptive gain.** When `P` is large (just started, or after a long gyro-only
  stretch), `K` is large and the accelerometer is trusted more; as the estimate
  settles, `K` shrinks. The complementary/Madgwick gains never adapt.
- **Honest yaw uncertainty.** Because `H` has no sensitivity to yaw (gravity is
  yaw-invariant), the yaw subspace of `P` is never reduced by updates — its
  variance *grows*. The filter explicitly represents "I don't know yaw," which is
  the truth for a 6-axis system. (It still can't *correct* yaw without a
  magnetometer.)

## Tuning

| Parameter      | Effect                                                          |
|----------------|----------------------------------------------------------------|
| `process_var` ↑| Trusts the gyro less; larger steady-state gain, snappier, noisier.|
| `accel_var` ↑  | Trusts the accelerometer less; smoother, slower drift correction.|

Only the **ratio** `process_var / accel_var` sets the steady-state behavior, just
like `α`/`β` do for the simpler filters — the EKF just reaches that gain
automatically and varies it during transients.

## Cost

The most expensive of the three: several 4×4 matrix products and a 3×3 inverse
per update. This is where the C port should show the largest absolute speedup —
see [benchmarks](benchmarks.md).
