# Complementary filter

**Code:** [`filters/complementary.py`](../src/sensorfusion/filters/complementary.py)
· [`c/complementary.c`](../c/complementary.c)

## Intuition

The gyroscope and accelerometer have complementary error spectra:

- The **gyro** is accurate over short times but its integral drifts (bias,
  noise accumulate) — it is a good *high-pass* source of orientation change.
- The **accelerometer** is noisy instant-to-instant but, because it senses
  gravity, it is drift-free for roll and pitch over long times — a good
  *low-pass* source of absolute tilt.

A complementary filter is literally that pair of filters summing to one:

$$ q \;\leftarrow\; \underbrace{\alpha}_{\text{gyro, high-pass}} (\text{integrated gyro})
\;\oplus\; \underbrace{(1-\alpha)}_{\text{accel, low-pass}} (\text{accel tilt}). $$

`α ∈ [0,1]` is the gyro trust (0.98 typical at 100 Hz). The two weights add to 1,
which is what makes the blend "complementary."

## Quaternion formulation used here

Doing the blend directly on Euler angles breaks near gimbal lock, so we work on
the quaternion.

**1. Predict with the gyro** (exact exponential map):

$$ q_\text{pred} = \text{integrate}(q, \omega, dt). $$

**2. Measure gravity.** Normalize the accelerometer to get world-up in the body
frame, `a = \hat{\text{accel}}`. The same direction predicted from the state is
`g_\text{pred} = R(q_\text{pred})^\top[0,0,1]` (the third row of `R`).

**3. Correct toward the measurement.** We need the small body-frame rotation
`dq` such that, applied on the right (`q' = q_\text{pred}\otimes dq`), the new
predicted body-up matches `a`. Because

$$ g_\text{body}(q_\text{pred}\otimes dq) = R(dq)^\top g_\text{pred}, $$

requiring this to equal `a` means `R(dq)` must rotate `a → g_\text{pred}`, hence

$$ \text{axis} = a \times g_\text{pred}, \qquad
\theta = \operatorname{atan2}(\lVert a\times g_\text{pred}\rVert,\; a\cdot g_\text{pred}). $$

We apply only a fraction `(1-α)` of that rotation:

$$ dq = \exp\!\big(\tfrac12 (1-\alpha)\,\theta\, \hat{\text{axis}}\big), \qquad
q \leftarrow \text{normalize}(q_\text{pred} \otimes dq). $$

> The sign of `axis` is the whole ballgame. Using `g_\text{pred}\times a` instead
> reverses the correction and the filter diverges — this is exactly the bug the
> convergence test in [`tests/test_filters.py`](../tests/test_filters.py) guards
> against.

**Yaw** is never touched by step 3 (gravity is yaw-invariant), so it is pure gyro
integration and drifts — see the [overview](overview.md#the-yaw-caveat).

## Gating on linear acceleration

When the board is also linearly accelerating, the accelerometer no longer points
along gravity, so the tilt measurement is wrong. We reject the correction when
`|‖accel‖ − 1 g| > accel_reject` (default 0.25 g), falling back to gyro-only for
that step.

## Tuning

| Parameter      | Effect                                                          |
|----------------|----------------------------------------------------------------|
| `alpha` ↑      | Smoother, trusts gyro more, slower to correct drift.           |
| `alpha` ↓      | Snappier accel tracking, more accelerometer noise in the output.|
| `accel_reject` | Wider band accepts more accel corrections (incl. during motion).|

## Cost

Cheapest in raw operations but our Python version builds a rotation matrix and a
cross product per step. The arithmetic is `O(1)` with no matrix inverse — see
[benchmarks](benchmarks.md).
