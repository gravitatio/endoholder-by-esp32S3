# XY + continuous yaw reference

The defaults and scan table below retain the original geometry as regression
fixtures. Current firmware uses `R=68.90, r=16, h=95.75, L=89` mm. Pass that
`CableSphereModel` explicitly to reproduce the below-plane installation;
its circular workspace radius is 51.983243 mm. Tests cover that geometry and
the reported START snapshot separately. See
[above/below-plane correction](../../../docs/model_above_below_plane.md).

The original `ideal_cable_model/model.py` supplies the unchanged XY geometry
(`R=68.90`, `r=8.77`, `h=95.75`, `L=144.00` mm). This module adds
`s_i * 7 * radians(yaw)` in cable order `+x,+y,-x,-y`, with signs
`(-1,+1,-1,+1)`. The 7 mm yaw radius does not replace the 8.77 mm attachment
radius or the 9 mm motor winch radius.

`inverse(x,y,yaw_deg)` returns four signed effective lengths. Negative values
are valid. Subtracting the XY lengths at ZERO gives encoder-reference length
increments. All angles are continuous internal degrees; public START-relative
yaw is `internal_yaw - start_internal_yaw`. The reference has no ±270° clamp
and does not take the shortest path between angles.

`forward(observed, seed, residual_tol_mm)` fits three physical variables to
four observations. For each XY candidate, it analytically minimizes the linear
yaw displacement in millimetres. It then solves two XY normal equations with
the projected analytic Jacobian, a 20 mm maximum trial step, workspace bounds,
and backtracking. It checks Jacobian rank, convergence and the maximum absolute
per-cable residual. There is no extra common-mode parameter. Invalid geometry,
nonfinite inputs, inconsistent observations and nonconvergence raise
`ValueError`. The C++ implementation returns `false` without modifying output.

The C++ solver uses at most 32 iterations and 16 backtracking trials per
iteration. Its usual Newton-step convergence threshold is 0.00005 mm. If float
geometry roundoff prevents any further cost reduction with measurement noise,
it permits a step of at most 0.001 mm, still requiring the requested residual
gate. The double reference uses tighter thresholds (1e-9 mm normally, 1e-6 mm
when cost reduction is lost to rounding). These limits are independent of the
requested pose completion tolerances.

Run from the repository root:

```text
python -m unittest discover -s reference/kinematics/xy_yaw_model -p test_model.py
python reference/kinematics/xy_yaw_model/scan.py
```

The scan covers 7,321 points including the diamond boundary
`|x|+|y| <= 85/sqrt(2)` mm. Each of the three Jacobian columns is normalized to
unit length before computing singular values, so the reported condition is
independent of degree/radian/mm choice. With the current geometry:

| Quantity | Value |
|---|---:|
| Maximum normalized condition number | 1.335779181 |
| Minimum normalized singular value | 0.854421436 |
| Example maximum location, mm | (-13.022550, -47.081527) |
| Maximum count-quantized XY error, C++ float | 0.009554 mm |
| Maximum count-quantized yaw error, C++ float | 0.050515° |
| Maximum count-quantized XY error, Python double | 0.009555 mm |
| Maximum count-quantized yaw error, Python double | 0.050555° |

Quantization tests use absolute counts at `4096/(2*pi*9)` counts/mm, an XY ZERO
reference at (20,10), 85 XY grid points and seven internal yaw values from
−540° to +540°. Exact roundtrips additionally test 313 diamond grid points,
nine yaw values through ±1080°, and both zero and previous-pose seeds.

Uniform cable offsets are not removed. The following fits use a deliberately
wide 10 mm residual tolerance only to measure their bias; all these examples
are rejected by a 2 mm residual gate:

| XY, mm | Uniform offset, mm | XY bias, mm | Yaw bias, degrees | Maximum residual, mm |
|---|---:|---:|---:|---:|
| (20,10) | -2 | 0.623234 | +0.247533 | 2.367604 |
| (20,10) | -4 | 1.208453 | +0.477559 | 4.717139 |
| (60,0) | -2 | 1.732759 | +2.306405 | 2.695733 |
| (60,0) | -4 | 3.311147 | +4.432631 | 5.372535 |
| (30,30) | -2 | 1.548724 | approximately 0 | 2.397221 |

At the center, ±2 mm offsets have exactly 2 mm residual and zero pose bias;
float rounding may decide acceptance at that exact threshold. At (60,0),
positive 2–4 mm offsets drive the optimum beyond the geometric workspace and
are rejected as nonconverged. A larger residual tolerance changes which
inconsistent data are accepted; it does not compensate cable elasticity.

The conditioning and error figures describe this additive model only. They do
not establish physical cable tension, wrap geometry or measured rod accuracy.
