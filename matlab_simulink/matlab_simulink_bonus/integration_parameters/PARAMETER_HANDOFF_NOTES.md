# Role 5 → Role 3 Parameter Handoff Notes (`safe_mode.yaml` & `fast_mode.yaml`)

> **Workflow Note (`MCT443s_AMR_Team_Tasks_and_GitHub_Guide.pdf`, p. 3):** Role 5 delivers tuned/verified controller parameter tables to Role 3 for `control_node.py`. The existing files under `ros2_ws/src/amr_robot/config/` were **NOT** modified. The proposed files live strictly inside `matlab_simulink_bonus/integration_parameters/`.

---

## 1. Safe Mode vs. Fast Mode Comparison (with Diff vs. Existing Repo YAMLs)

| Parameter | Committed `safe_mode.yaml` | Proposed `safe_mode.yaml` (`safe_tuned`) | Committed `fast_mode.yaml` | Proposed `fast_mode.yaml` (`fast_tuned`) | Physical Meaning & Effect |
|---|---:|---:|---:|---:|---|
| `v_cruise` [m/s] | `0.55` | `0.55` *(unchanged)* | `0.74` | `0.74` *(unchanged)* | Max straight cruise speed (below measured `~0.76 m/s` loaded floor ceiling) |
| `v_min` [m/s] | `0.10` | `0.10` | `0.12` | `0.12` | Floor speed during error-adaptive slowdown |
| `v_switch` [m/s] | `0.36` | `0.36` | `0.58` | `0.58` | Speed during Task 2 S-curve lane switch |
| `speed_scale_ey` [1/m] | `5.0` | `5.0` | `1.5` | `1.5` | Stronger slowdown in Safe Mode for large lateral offsets |
| `speed_scale_epsi` [1/rad] | `1.5` | `1.5` | `0.6` | `0.6` | Slowdown penalty for heading misalignment |
| `k_psi` [s⁻¹] | `1.9` | `1.9` | `2.5` | `2.5` | Heading-error feedback gain |
| `k_e` [s⁻¹] | `1.2` | `1.2` | `2.4` | `2.4` | Stanley cross-track error gain |
| `k_w` [s⁻¹] | `1.0` | `1.0` | `1.0` | `1.0` | Gain on `atan2(k_e * e_y, v + k_soft)` |
| `k_soft` [m/s] | `0.15` | **`0.40`** *(updated)* | `0.15` | **`0.40`** *(updated)* | Low-speed Stanley softening denominator (eliminates startup dip & `-4 cm` FOPDT tape touch) |
| `k_d_yaw` [–] | `0.42` | `0.42` | `0.38` | `0.38` | EKF yaw-rate damping (suppresses weave under actuator lag `τ_w`) |
| `max_lin_accel` / `decel` [m/s²] | `1.2 / 1.5` | `1.2 / 1.5` | `2.60 / 2.00` | `2.60 / 2.00`\* | Linear slew limits (\*Gazebo DiffDrive clamps to `1.80 / 2.00`) |
| `max_ang_accel` [rad/s²] | `2.8` | `2.8` | `6.50` | `6.50`\* | Angular slew limit (\*Gazebo DiffDrive clamps to `3.50`) |
| `max_ang_vel` [rad/s] | `1.6` | `1.6` | `2.20` | `2.20` | Angular velocity saturation |
| `switch_length_m` [m] | `1.55` | `1.55` | `1.18` | `1.18` | Longitudinal span of skewed-cosine S-curve |
| `switch_profile_skew` `q` | `1.40` | `1.40` | `1.35` | `1.35` | Front-overhang-aware early-clearance skew exponent |
| `switch_ff_scale` | `0.95` | `0.95` | `1.02` | `1.02` | Curvature feedforward scaling (calibrated w/ `b_eff = 0.4289 m`) |
| `switch_lead_s` [s] | *(default `0.09`)* | **`0.09`** *(explicit)* | `0.05` | `0.05` | Lookahead on `ψ_ref, κ_ref` (raising to `0.12–0.18 s` caused early counter-steer!) |
| `adaptive_switch_plan` | *(default `true`)* | **`true`** *(explicit)* | `false` | `false` | Scales `(v_switch, L_sw)` down if obstacle detected closer than `1.15 m` |
| `k_psi_switch` [s⁻¹] | `1.9` | `1.9` | `2.2` | `2.2` | Heading gain during `SWITCH_TRANSITION` |
| `k_e_switch` [s⁻¹] | `1.2` | **`1.5`** *(updated)* | `1.5` | **`3.0`** *(updated)* | Lateral gain during `SWITCH_TRANSITION` (scales with `v_sw + k_soft` & cuts mid-switch lag) |
| `k_d_yaw_switch` [–] | `0.55` | `0.55` | `0.42` | `0.42` | Exit yaw-rate damping during switch |
| `switch_blend_start_u` | `0.70` | **`0.50`** *(updated)* | `0.50` | **`0.40`** *(updated)* | Normalized progress where EKF → camera handover begins (earlier slip cancellation) |
| `hard_estop_dist_m` [m] | `0.25` | `0.25` | `0.0` | **`0.18`** *(updated)* | Unconditional Task 2 close-range E-stop floor (0 false trips in Simulink) |
| `target_lane_blocked_dist_m` [m] | `0.42` | **`0.45`** *(updated)* | `0.35` | **`0.45`** *(updated)* | E-stop if new lane is blocked after crossing `0.18 m` laterally |
| `settle_dist_m` / `min_time_s` | `0.40 / 0.50` | `0.40 / 0.50` | `0.18 / 0.18` | `0.18 / 0.18` | Gate before exiting `LANE_SETTLE` |

> **Paired Launch Thresholds (Task 2, hardware):** Keep `obstacle_detect_dist_m:=1.08` and `obstacle_clear_dist_m:=1.28` when launching `real.launch.py` with these files (or `1.00 / 1.10` in Gazebo `sim.launch.py`).

---

## 2. Why Safe Mode and Fast Mode Differ

- **Safe Mode (`0.55 / 0.36 m/s`, `safe_tuned`)** is designed for **Run 1** (guaranteed completion with zero penalty points). Lower speed, stronger error-adaptive slowdown (`speed_scale_ey = 5.0`), lower `k_e` (`1.2`), higher `k_d_yaw` (`0.42`), a longer `1.55 m` S-curve, and tighter `0.25 m` hard E-stop give:
  - Linearized stability margins of **`GM = 32.3 dB`**, **`PM = 77.2°`**, **`DM = 0.750 s`**, **`ζ_min = 1.000`** (all 3 poles real / strictly overdamped; up from `72.9° / 0.846` in the committed YAML).
  - **Zero tape touches** even from a severe `-4.0 cm` initial lateral offset under both lumped (`+1.19 mm` margin, `0.0 mm` overshoot) and explicit FOPDT (`+0.82 mm` margin, `0.0 mm` overshoot — committed `safe_mode.yaml` touched by `-1.00 mm` under FOPDT).
  - **Zero collisions** on `0.22 m` SDF boxes (`22.24 s`, `10.66 / 10.50 cm` clearance, overshoot halved to `4.9 / 5.0 mm` vs. `9.6 / 9.4 mm` repo) and `0.40 m` full-lane boxes (`22.34 s`, `2.16 / 1.54 cm` lumped; `1.97 / 1.33 cm` FOPDT; `0` touches).
- **Fast Mode (`0.74 / 0.58 m/s`, `fast_tuned`)** targets **Runs 2–3** for the Section 7.4 speed-ranking bonus while staying just below the `~0.76 m/s` measured loaded floor motor ceiling so differential steering headroom is preserved:
  - Cuts Task 1 time from **`18.64 s → 13.90 s`** (`-25.4%`) and Task 2 time from **`22.24 s → 15.14 s`** (`-31.9%`).
  - Strengthens linearized stability margins to **`GM = 33.4 dB`**, **`PM = 64.3°`**, **`DM = 0.499 s`**, **`ζ_min = 0.909`** (up from `59.8° / 0.758` in the committed YAML).
  - With `k_soft = 0.40 m/s`, even a severe `-4.0 cm` Task 1 offset now finishes **touch-free** (`+0.79 mm` lumped, `+0.03 mm` FOPDT), though centering within `|y0| ≤ 2–3 cm` at launch remains good practice.

---

## 3. Justification of the Proposed Refinements (`analysis/test_enhancements.m`)

All refinements were tested against both the lumped hardware plant (`τ_v = 0.22 s, τ_w = 0.20 s`) and the explicit FOPDT plant (`L_v = 0.12 s, τ_v = 0.10 s, L_w = 0.08 s, τ_w = 0.12 s`, matching `bench_step_*.csv`), plus `±0.035 m/s` EKF lateral slip, late-battery sag (`v_lin_max = 0.68 m/s`), and raw lag (`τ_w = 0.35 s`).

1. **`k_soft: 0.15 → 0.40 m/s` (both modes):**
   - At `v = 0` startup with `k_soft = 0.15`, the Stanley ratio `k_e / (v + k_soft)` spiked to `2.4 / 0.15 = 16.0 s⁻¹`, causing a brief wrong-way steering kick (`w0 = -0.215 rad/s`, heading dip to `-5.65°` lumped / `-6.64°` FOPDT) on the `+3 cm / -5°` disturbance and clipping the inner tape on `-4.0 cm` starts (`-0.51 mm` Fast lumped, `-2.37 mm` Fast FOPDT, `-1.00 mm` Safe FOPDT).
   - Raising `k_soft` to `0.40 m/s` (balanced between `0.30` and `0.50`) eliminates the wrong-way kick (`min ψ = -5.00°`), slashes `+3 cm / -5°` overshoot (`Safe: 5.8 → 0.8 mm`, `Ts: 4.74 → 2.12 s`; `Fast: 10.0 → 2.8 mm`, `Ts: 3.14 → 2.78 s`; `Fast FOPDT: 13.5 → 3.2 mm`, `Ts: 3.26 → 2.98 s`), cuts noisy Fast peak steering rate `0.220 → 0.104 rad/s`, and clears `-4.0 cm` starts with **0 tape touches** in every mode and plant.
2. **`k_e_switch`: `1.5 → 3.0` (`fast_tuned`) and `1.2 → 1.5` (`safe_tuned`):**
   - Under explicit FOPDT lag and `±6 cm` EKF slip, committed `fast_mode.yaml` (`k_e_switch = 1.5`) lagged by `~89–98 mm` RMSE during switches and collided on **6 of 13** stress cases (`hw_slip±6`, `fopdt_box040`, `fopdt_slip±6`, `fopdt_8m`).
   - Raising `switch_lead_s` (`0.05 → 0.12–0.18 s`) *worsened* clearance (`8.89 → 7.24 cm`) because it triggered early counter-steering on the skewed cosine (`q = 1.35`).
   - Raising `k_soft` from `0.15 → 0.40` increases `v_switch + k_soft` from `0.73 → 0.98 m/s` (`1.34×`), so `k_e_switch = 2.5` (an earlier candidate without `k_soft = 0.40`) softened and grazed on `±6 cm` slip (`ft_v2`/`ft_v3`). Scaling `k_e_switch` to **`3.0`** restores effective switch gain (`3.0 / 0.98 = 3.06 s⁻¹`, close to `2.5 / 0.73 = 3.42 s⁻¹`), achieving **0 collisions and 0 tape touches across all tested Task 2 runs**:
     - `0.22 m` SDF: `15.14 s`, `11.34 / 11.57 cm` clearance, `0.0 / 0.0 mm` overshoot, `2.74 mm` LF RMSE.
     - `0.40 m` box: `2.65 / 2.40 cm` lumped (`2.47 / 2.21 cm` FOPDT; `2.42 / 2.52 cm` on 8 m FOPDT), `0.0 / 0.0 mm` overshoot.
     - `0.40 m` + `±6 cm` slip: `1.15 / 4.00 cm` (`+6`), `4.12 / 1.02 cm` (`-6`) lumped; `0.95 / 3.85 cm` (`+6`), `3.97 / 0.71 cm` (`-6`) FOPDT.
     - Raw lag (`τ_w = 0.35 s`): `12.80 / 13.45 cm`, `9.9 / 10.0 mm` overshoot (`3.2` reached `14.9 mm`, so `3.0` is the cleaner trade-off).
     - Late-battery sag (`v_lin_max = 0.68 m/s`, 8 m FOPDT): `13.06 s`, `3.36 / 3.42 cm`, `0.0 / 0.0 mm` overshoot.
   - For `safe_tuned`, `k_e_switch = 1.5` compensates for `v_sw + k_soft` (`0.51 → 0.76 m/s`) without the `2` tape touches (`42.4 mm` overshoot) seen when pushing `safe` to `k_e_switch = 1.8` under sustained `0.035 m/s` drift. *(Caveat: `hw_full_lane_040_slip` injects a fixed `0.035 m/s` drift rate; because Safe Mode's `1.55 m` switch at `0.36 m/s` lasts `~4.3 s` — over `2×` Fast Mode's `~2.0 s` — it accumulates far more than `6 cm` of drift, so both committed `safe` and `safe_tuned` clip the `0.40 m` box under that rate, though `safe_tuned` cuts tape touches `1 → 0` and halves overshoot `43.7 → 23.3 mm` lumped / `42.5 → 25.6 mm` FOPDT.)*
3. **`switch_blend_start_u`: `0.50 → 0.40` (`fast_tuned`) and `0.70 → 0.50` (`safe_tuned`):**
   - Begins blending EKF lateral position back to live camera `/perception/lane_state` earlier so 4WD lateral scrub/slip accumulated during the turn-in is cancelled sooner (still gated by `switch_blend_min_conf = 0.45` and `switch_cam_agree_m`).
4. **`target_lane_blocked_dist_m`: `0.35 → 0.45 m` (`fast_tuned`) and `0.42 → 0.45 m` (`safe_tuned`):**
   - Under explicit FOPDT lag on a blocked target lane, increases `fast_tuned` final latched `EMERGENCY_STOP` clearance to **`13.86 / 15.70 cm`** (up from `12.23 / 5.53 cm` at `0.35 m` with `k_e_switch = 2.5`, and `9.19 / 7.69 cm` for committed `fast_mode.yaml`). `safe_tuned` stops at **`17.48 / 27.77 cm`**.
5. **`hard_estop_dist_m: 0.0 → 0.18 m` (`fast_tuned`):**
   - Committed `fast_mode.yaml` disables `hard_estop_dist_m` (`0.0`) during Task 2. In Simulink, minimum filtered ToF distance during a clean fast switch is `~0.70 m` (and `0.55–0.86 m` in physical Runs #15–24), so `0.18 m` acts purely as an unconditional last-resort safety brake with **zero false trips** across all runs.

> **Before racing:** Validate `safe_tuned` and `fast_tuned` on the physical 8 m track first (watch for steering chatter or extra wheel slip from `k_e_switch = 3.0` on dusty tile; if overshoot rises above `1.5 cm`, step `k_e_switch` down to `2.8`).

---

## 4. Note on Simulink Grid-Optimal vs. Hardware-Validated Lane-Follow Gains

`analysis/tune_controllers.m` also evaluated unconstrained grid-optimal Stanley gains (`Safe: k_psi=2.6, k_e=2.6, k_d_yaw=0.15`; `Fast: k_psi=3.2, k_e=3.0, k_d_yaw=0.15`) on the idealized ITAE disturbance objective. Although those reduce disturbance settling time, they cut phase margin to `45.8°–48.0°` (vs. `64.3°–77.2°` for the proposed `safe_tuned`/`fast_tuned` YAMLs) and lower `k_d_yaw` to `0.15` (the same damping that caused weave in hardware Trial 2 under real Hiwonder deadband/lag). Therefore, the **hardware-validated `k_psi, k_e, k_d_yaw` values are intentionally preserved** in both proposed YAMLs for superior robustness.
