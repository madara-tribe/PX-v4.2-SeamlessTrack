# PX v4.2 control design notes

Rewritten from the working notes in [dev-log/](dev-log/README.md) (Japanese).

## Camera and servo parameters

- Image: W = 1920, H = 1080
- FOV: HFOV = 70.4°, VFOV = 43.3°
- Servo home: `x_center_deg`, `y_center_deg` (for example X = 90°, Y = 60°)

## Pixel error to optical angle (rectilinear lens)

```
θ = atan( 2·tan(FOV/2) · Δ / extent )        [deg]
  X axis: Δ = u − W/2, extent = W, FOV = HFOV
  Y axis: Δ = v − H/2, extent = H, FOV = VFOV
```

In a single frame, |θ| can never exceed FOV/2 (±35.2° for X, ±21.65° for Y).

## Absolute vs. cumulative servo command

| Method | Formula | Notes |
|---|---|---|
| Absolute | `α = center_deg + k·θ`, clipped to [min, max] | Simple. The range is limited around the home position |
| Cumulative (integrating) | `acc_t = acc_{t−1} + k·θ_t`, `α = center_deg + acc_t`, clipped | Smoother, and it can keep turning past one field of view. Needs anti-windup at the limits |

v4.2 implements the cumulative form as a per-axis PD controller
(`px2/include/control/axis_pd_controller.hpp`): the position is updated by `Kp·error + Kd·Δerror`,
limited to `MAX_STEP` per frame and clamped to the servo range.
Gains were first explored offline with `tools/gain_simulation/simulate_gains.py`
(grid search over Kp and Kd on a recorded bbox trajectory):

![gain simulation](images/v42_gain_simulation.png)

## Two-axis (X / Y) control

What was applied:

- The setpoint offset (thirds) is applied to both X and Y.
- The home angle is a launch argument for each axis, and Y has its own min / max.
- Y direction: pitch is computed with the same sign as yaw. The physical inversion is handled only in px3.

X and Y interfered with each other when both moved at once. Countermeasures tried:

- A short sleep between the X and Y commands
- Separate publishers for X and Y
- Updating Y less often (for example, once every 5 detections)
- Mounting the X and Y servos more rigidly

Moving X or Y alone was smooth enough on this hardware.

## Open points at the end of v4.2

- Jitter suppression: returning "no move" while the bbox center is inside a tolerance band did not work well yet. (A proper dead zone was added in v4.3.)
- With absolute limits, a 360° servo cannot use its full range. Cumulative control removes this limit.
