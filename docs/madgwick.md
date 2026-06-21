# Madgwick filter (6-axis / IMU)

**Code:** [`filters/madgwick.py`](../src/sensorfusion/filters/madgwick.py)
· [`c/madgwick.c`](../c/madgwick.c)

Sebastian Madgwick's filter (2010) replaces the complementary filter's explicit
geometric correction with a single **gradient-descent** step that drives the
gravity error to zero. It is famous for being cheap (one normalization, no matrix
inverse) yet accurate, which is why it is everywhere in hobby IMUs.

## The objective function

Define the accelerometer error as the mismatch between the predicted body-gravity
direction and the measured one. With `q = [w,x,y,z]` and normalized accel `a`:

$$
f(q) = R(q)^\top[0,0,1] - a =
\begin{bmatrix} 2(xz - wy) - a_x \\ 2(yz + wx) - a_y \\ (1 - 2x^2 - 2y^2) - a_z \end{bmatrix}.
$$

We want the `q` that makes `f(q) = 0`. Its 3×4 Jacobian is

$$
J(q) = \frac{\partial f}{\partial q} =
\begin{bmatrix}
-2y & 2z & -2w & 2x \\
 2x & 2w &  2z & 2y \\
 0  & -4x & -4y & 0
\end{bmatrix}.
$$

The gradient of `½‖f‖²` is `∇ = J^\top f`, a 4-vector pointing along the steepest
increase of gravity error. The **normalized** gradient `∇/‖∇‖` is the direction
to step the quaternion to reduce that error.

## Fusing gradient and gyro

The gyro gives the rate of change of orientation; the gradient gives the
correction direction. Madgwick subtracts a fixed-size step `β` along the
normalized gradient from the gyro derivative:

$$
\dot q = \underbrace{\tfrac12 q\otimes[0,\omega]}_{\text{gyro}}
\;-\; \beta\,\frac{\nabla}{\lVert\nabla\rVert}, \qquad
q \leftarrow \text{normalize}(q + \dot q\, dt).
$$

`β` (rad/s) is the assumed gyroscope measurement error — it sets how hard the
accelerometer pulls the estimate back. Normalizing the gradient is the key trick:
the correction's _magnitude_ is decoupled from how far off we are, giving a
stable, well-behaved convergence rate `β` regardless of the error size.

## Relationship to the complementary filter

Both blend "integrate the gyro" with "pull toward gravity." The complementary
filter computes the pull geometrically (axis–angle between two vectors); Madgwick
computes it analytically as a gradient. They produce nearly identical roll/pitch;
Madgwick is slightly cheaper because it never forms a rotation matrix or an
`atan2`/axis-angle.

## Tuning

| Parameter | Effect                                                                |
| --------- | --------------------------------------------------------------------- |
| `beta` ↑  | Faster drift correction, more accelerometer noise in the output.      |
| `beta` ↓  | Smoother, trusts the gyro more, slower to settle after a disturbance. |

A common heuristic is `β = \sqrt{3/4}\,\tilde\omega_\text{err}` where
`\tilde\omega_\text{err}` is the expected gyro error (rad/s). `0.1` is a good
default for ~100 Hz parts.

## Cost

In our measurements Madgwick is the **cheapest** of the three — no rotation
matrix, no `atan2`, no matrix inverse, just a Jacobian-transpose-times-vector and
one normalization. See [benchmarks](benchmarks.md).
