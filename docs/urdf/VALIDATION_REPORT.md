# Final Geometry, CAD Cleanup & URDF Validation Report (4WD + Long 30 mm Coupler + 84 mm Effective Wheel OD)

**Archive:** `autonomous_robot_description_4WD_84mm_long_coupler.zip`  
**Source CAD Assembly:** `Assem2.SLDASM` (refined: 0 errors, 0 warnings, 0 dangling mates, 0 interferences)  
**Target Stack:** Ubuntu 24.04 LTS | ROS 2 Jazzy Jalisco | Gazebo Harmonic (`gz-sim 8`)

---

## 1. SolidWorks CAD Modifications & Mate Cleanup (`Assem2.SLDASM`)

- **Wheel without embedded short coupler:** Created `Robot_Wheel_85mm_NoCoupler.SLDPRT` (copy of `Robot_Wheel_85mm_Hex_FIXED.step.SLDPRT` with a `Body-Delete/Keep 1` feature removing only the old 18 mm coupler body; original wheel file preserved untouched).
- **Long coupler integration:** Inserted 4 instances of `Coupler.SLDPRT` (`30.0 mm` total: `6.0 mm` hex head + `24.0 mm` cylindrical shank) and replaced all 4 wheels with `Robot_Wheel_85mm_NoCoupler.SLDPRT`:
  - Concentric to motor Ø4 mm shaft + `1.5 mm` clearance from `sides-1` outer motor wall (`7.5 mm` shaft engagement).
  - Bottomed in the wheel rim's `7.0 mm` hex pocket (`y = 0` coincident with `z = -8.0 mm`) + Parallel hex-flat lock + Concentric bore.
- **Assembly & part cleanup:**
  - Deleted 26 dangling mates (orphaned from removed caster, spacer, Dodge inserts, charging cover) and 1 duplicate concentric mate (`Concentric59`).
  - Re-constrained `top-2` horizontally to `sides-1` (2× M3 corner holes) and added anti-rotation screw-hole mates on `motor-1` and `motor-12`.
  - Removed broken stale equations referencing deleted sketches in `base.SLDPRT`, `middle.SLDPRT`, and `top.SLDPRT`, plus 1 dangling sketch relation in `top.SLDPRT` `Sketch1` (zero volume change).
  - Unhid `base-1`, `middle-2`, and `top-2`.
- **Verification:** `ForceRebuild3 = PASS`, `GetWhatsWrong = NONE`, `70` active mates (`0` errors, `0` warnings, `0` suppressed, `0` dangling), `0` interferences.

---

## 2. Summary of Mechanical Dimensions & Ground-Contact Alignment

| Parameter | Verified Value | Constraint / Note |
|---|---:|---|
| **Drive Architecture** | **4WD Skid-Steer** | 4 independent continuous wheel joints (no caster) |
| **Wheel Unloaded CAD OD (tip-to-tip)** | **`85.01 mm`** (`r = 0.0425 m`) | 80.0 mm smooth carcass + 2.5 mm discrete rubber studs (3 center rows) |
| **Wheel Effective Loaded OD (URDF collision)** | **`84.00 mm`** (`r = 0.0420 m`) | Accounts for ~0.5 mm stud deformation under ~3.55 kg (~8.7 N/wheel) load |
| Drive Wheel Tread / Tire / Full Width | `27.50 mm` / `38.00 mm` / `57.00 mm` | Collision cylinder length = `0.0275 m`; full width includes 30 mm coupler |
| **Wheel Separation (Left ↔ Right)** | **`257.00 mm`** (`0.2570 m`) | `Y = ±0.1285 m` (+12.0 mm/side from long coupler vs old 18 mm coupler) |
| **Wheelbase (Front ↔ Rear)** | **`180.00 mm`** (`0.1800 m`) | `X = ±0.0900 m` centered about `base_link` |
| **Overall Robot Width (incl. wheels)** | **`295.00 mm` (`29.50 cm`)** | **PASS: `<= 300.0 mm` (`5.0 mm` margin)** |
| Overall Robot Length × Height | `385.00 mm × 241.50 mm` | `X ∈ [-195.0, +190.0] mm`, `Z ∈ [0.00, 241.50] mm` |
| **Chassis Ground Clearance (`base-1` bottom)** | **`21.50 mm`** (`0.0215 m`) | At loaded `r_eff = 42.0 mm` (22.0 mm unloaded) |
| **4WD Collision Ground Contact (`Z_min`)** | **`0.0000 m` (all 4 wheels)** | Exact flush contact on `Z = 0`; visual stud tips embed `0.5 mm` |
| Default Camera Tilt | `30.0°` downward | Manually configurable via `camera_tilt_deg` (`0/15/30/45/60°`) |

---

## 3. Updated TF Tree Diagram (`12` Links, `11` Joints)

**Kinematic Reference Point:** `base_link` is located at the **geometric center of the 4-wheel rectangle** (`Z = 0.0420 m` directly above `base_footprint`). All frames follow ROS REP-103 (`+X` forward, `+Y` left, `+Z` upward).

```text
base_footprint (0.0000, 0.0000, 0.0000)
 └── [fixed] base_link (0.0000, 0.0000, 0.0420)  <-- Kinematic reference (4-wheel rectangle center)
      ├── [fixed] chassis_link (0.0000, 0.0000, 0.0420)
      │    ├── [fixed] camera_tilt_link (+0.1565, 0.0000, 0.2185, pitch = +30.0 deg)
      │    │    └── [fixed] camera_link (+0.1764, +0.0004, 0.2038, +X along optical axis)
      │    │         └── [fixed] camera_optical_frame (+0.1764, +0.0004, 0.2038, REP-103)
      │    ├── [fixed] tof_link (+0.1820, 0.0000, 0.1751, facing +X horizontally forward)
      │    └── [fixed] imu_link (0.0000, 0.0000, 0.1150, level on middle shelf centerline)
      ├── [continuous, axis=(0,1,0)] front_left_wheel_link  (+0.0900, +0.1285, 0.0420)
      ├── [continuous, axis=(0,1,0)] front_right_wheel_link (+0.0900, -0.1285, 0.0420)
      ├── [continuous, axis=(0,1,0)] rear_left_wheel_link   (-0.0900, +0.1285, 0.0420)
      └── [continuous, axis=(0,1,0)] rear_right_wheel_link  (-0.0900, -0.1285, 0.0420)
```

---

## 4. Adopted Masses & Validated Link Inertias (`3.553000 kg` Total)

All 8 inertial links strictly pass Sylvester positive-definiteness and triangle inequalities (zero double-counting; full breakdown in `config/robot_physical_parameters.yaml`):

| Link | Mass (kg) | Local CoM (m) | `ixx` | `iyy` | `izz` | `ixy` | `ixz` | `iyz` | Valid |
|---|---:|---|---:|---:|---:|---:|---:|---:|:---:|
| `chassis_link` | `3.143032` | `(-0.0004, -0.0001, 0.0489)` | `0.02613991` | `0.04363049` | `0.05242553` | `-0.00000725` | `-0.00025411` | `-0.00000296` | PASS |
| `front_left_wheel_link` | `0.095000` | `(0.0000, -0.0053, 0.0000)` | `0.00005652` | `0.00007679` | `0.00005652` | `0` | `0` | `0` | PASS |
| `front_right_wheel_link` | `0.095000` | `(0.0000, +0.0053, 0.0000)` | `0.00005652` | `0.00007679` | `0.00005652` | `0` | `0` | `0` | PASS |
| `rear_left_wheel_link` | `0.095000` | `(0.0000, -0.0053, 0.0000)` | `0.00005652` | `0.00007679` | `0.00005652` | `0` | `0` | `0` | PASS |
| `rear_right_wheel_link` | `0.095000` | `(0.0000, +0.0053, 0.0000)` | `0.00005652` | `0.00007679` | `0.00005652` | `0` | `0` | `0` | PASS |
| `camera_tilt_link` | `0.019968` | `(+0.0112, 0.0000, -0.0021)` | `0.00000213` | `0.00000228` | `0.00000312` | `-0.00000025` | `+0.00000016` | `+0.00000002` | PASS |
| `tof_link` | `0.005000` | `(0.0000, 0.0000, 0.0000)` | `0.00000013` | `0.00000006` | `0.00000009` | `0` | `0` | `0` | PASS |
| `imu_link` | `0.005000` | `(0.0000, 0.0000, 0.0000)` | `0.00000012` | `0.00000018` | `0.00000027` | `0` | `0` | `0` | PASS |
| **Total** | **`3.553000`** | — | — | — | — | — | — | — | **PASS** |

---

## 5. Orthographic & Isometric Views (SolidWorks `Assem2.SLDASM`)

![Isometric View](iso_view.png)
![Orthographic Side View](ortho_side.png)
![Orthographic Front View](ortho_front.png)
![Orthographic Top View](ortho_top.png)

---

## 6. Validation Matrix

### A. Executed & Passed on Windows
1. **SolidWorks rebuild & mates:** `0` errors, `0` warnings, `0` dangling mates, `0` interferences across all 26 components.
2. **Xacro expansion (`30°` and `15°`) & XML validity:** Clean expansion, zero unexpanded tokens; standalone `urdf/autonomous_robot.urdf` exported.
3. **4WD geometry & ground contact:** All 4 wheel collisions touch `Z = 0.0000 m` (`r = 0.0420 m`); wheelbase `180.0 mm`, separation `257.0 mm`, width `295.0 mm <= 300.0 mm`, clearance `21.5 mm`.
4. **Collision clearance & visual STL integrity:** 5 chassis boxes (zero mutual overlap, zero wheel overlap); all 16 visual mesh references resolve to valid binary STLs (`scale="1 1 1"`).
5. **Mass/inertia & launch checks:** `3.553000 kg` exact across 8 inertial links, all PD & triangle-inequality valid; `package.xml`, `empty.sdf`, and Python launch files valid.

### B. Runtime Verification on Ubuntu 24.04 (ROS 2 Jazzy / Gazebo Harmonic)
Run the following commands on your Ubuntu machine to validate `colcon build`, native `xacro` + `check_urdf`, `gz sdf -p`, RViz2 display, and empty Gazebo spawn stability (see also [RUN_MANUAL.md](../RUN_MANUAL.md#4-urdf-inspection--empty-world-launch)):
```bash
cd ~/MCT443s-AMR-Project/ros2_ws
colcon build --symlink-install && source install/setup.bash
xacro $(ros2 pkg prefix amr_sim)/share/amr_sim/urdf/amr_gz.urdf.xacro > /tmp/amr_gz.urdf
check_urdf /tmp/amr_gz.urdf
gz sdf -p /tmp/amr_gz.urdf > /dev/null && echo "SDF VALID"
ros2 launch amr_robot display.launch.py camera_tilt_deg:=30.0 gui:=true
```

> **Official Project Description Mechanical Note (Instructor Confirmation):** The validated physical chassis uses a **4WD skid-steer** architecture (`4× GA25-370` motors, `29.5 cm ≤ 30.0 cm` width, no caster) rather than a 2-motor differential-drive + caster layout. Flag this mechanical configuration for instructor confirmation prior to final grading.
