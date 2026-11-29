# Final Geometry & URDF Validation Report (85 mm Wheels + 2 mm Spacer + ToF)

**Archive:** `autonomous_robot_description_FINAL_85mm_2mm_ToF.zip`  
**Source CAD Assembly:** `Assem2.SLDASM` (original SolidWorks parts and mates preserved untouched)  
**Target Stack:** Ubuntu 24.04 LTS | ROS 2 Jazzy Jalisco | Gazebo Harmonic (`gz-sim 8`)

---

## 1. Summary of Mechanical Dimensions & Ground-Contact Alignment

| Parameter | Verified Value | Constraint / Note |
|---|---:|---|
| **Drive Wheel Outer Diameter (incl. tread)** | **`85.008 mm`** (`r = 0.0425 m`) | Original unscaled CAD wheel STL (`left_wheel.stl`, `right_wheel.stl`) + matching `r = 0.0425 m` cylinder collision |
| Drive Wheel Tread / Full Width | `27.50 mm` / `45.00 mm` | Collision cylinder length = `0.0275 m` |
| Wheel Separation (Tread Centers) | `240.00 mm` (`0.2400 m`) | `Y = ±0.1200 m` |
| Wheelbase (Rear Axle to Caster Center) | `190.00 mm` (`0.1900 m`) | `caster_x = +0.1900 m`, `caster_y = 0.0000 m` |
| **Overall Robot Width (incl. wheels)** | **`278.00 mm` (`27.80 cm`)** | **PASS: `<= 300.0 mm` (`22.0 mm` margin)** |
| Overall Robot Length × Height | `385.40 mm × 242.00 mm` | `X ∈ [-105.4, +280.0] mm`, `Z ∈ [0.00, 242.00] mm` |
| **Chassis Ground Clearance (`base-1` bottom)** | **`22.000 mm`** (`0.0220 m`) | Horizontal chassis (`0.000°` pitch) |
| **Caster Spacer Thickness (`caster_spacer.stl`)** | **`2.000 mm`** (`0.0020 m`) | Spans `Z = [20.000, 22.000] mm` flush between `base-1` bottom and caster flange |
| **Spherical Caster Height & Ball Radius** | **`20.000 mm` / `r = 7.9375 mm`** | Spans `Z = [0.000, 20.000] mm` (`5/8 in` steel ball) |
| **Drive Wheel Ground Contact (`Z_min`)** | **`0.0000 m` (Left & Right)** | Zero penetration, flush on `Z = 0` |
| **Caster Ground Contact Gap (`Z_min`)** | **`0.0000 m` (`0.000 mm`)** | Both wheels and spherical caster contact the exact same `Z = 0` ground plane |
| Default Camera Tilt | `30.0°` downward | Manually configurable via `camera_tilt_deg` (`0/15/30/45/60°`) |

---

## 2. Updated TF Tree Diagram (`11` Links, `10` Joints, No Ultrasonic)

**Kinematic Reference Point:** `base_link` is located at the midpoint of the rear drive-wheel axle (`Z = 0.0425 m` directly above `base_footprint`). All frames follow ROS REP-103 (`+X` forward, `+Y` left, `+Z` upward).

```text
base_footprint (0.0000, 0.0000, 0.0000)
 └── [fixed] base_link (0.0000, 0.0000, 0.0425)  <-- Kinematic reference (rear axle midpoint)
      ├── [fixed] chassis_link (0.0000, 0.0000, 0.0425)
      │    ├── [fixed] caster_link (0.1900, 0.0000, 0.0079)  [20 mm caster + 2 mm spacer -> Z_min = 0.000 m]
      │    ├── [fixed] camera_tilt_link (0.2465, 0.0000, 0.2190, pitch = +30.0 deg)
      │    │    └── [fixed] camera_link (0.2664, 0.0004, 0.2043, +X along optical axis)
      │    │         └── [fixed] camera_optical_frame (0.2664, 0.0004, 0.2043, REP-103: +Z fwd, +X right, +Y down)
      │    ├── [fixed] tof_link (0.2720, 0.0000, 0.1755, facing +X horizontally forward)
      │    └── [fixed] imu_link (0.0900, 0.0000, 0.1155, level on middle shelf centerline)
      ├── [continuous, axis=(0,1,0)] left_wheel_link (0.0000, +0.1200, 0.0425)
      └── [continuous, axis=(0,1,0)] right_wheel_link (0.0000, -0.1200, 0.0425)
```

- **Removed per final hardware spec:** `ultrasonic_link`, `ultrasonic_joint`, and all ultrasonic properties/visuals/collisions.

---

## 3. Confirmed & Assumed Materials and Preliminary Friction Parameters

| Component | Material | Density (`kg/m³`) | Modeling Note |
|---|---|---:|---|
| Base, middle, top plates | Acrylic (PMMA) | `1190` | Confirmed material |
| Side panels, camera holder, ToF holder, 2 mm caster spacer | 3D-printed PLA (30% infill assumed) | `1240` (base) | Not modeled as solid PLA; infill & material unconfirmed |
| Wheel tire / rim / coupler | Rubber / Plastic / Assumed Brass | `1100` / `1050` / `8500` | Combined in wheel+coupler mass (`0.085 kg` each) |
| Spherical caster / screws & nuts | Assumed Steel | `7850` | Preliminary estimate |

**Preliminary Uncalibrated Contact & Friction Assumptions (`urdf/gazebo_physics.xacro`):**
- Drive wheels (`left_wheel_link`, `right_wheel_link`): Coulomb sliding friction `mu1 = 0.8`, `mu2 = 0.8`.
- Passive spherical caster (`caster_link`): Rigidly fixed sphere with low effective contact friction `mu1 = 0.01`, `mu2 = 0.01` (passive rolling-support approximation; sliding friction is distinct from physical rolling resistance).
- Contact parameters preserved: `kp = 1e6`, `kd = 100.0`, `minDepth = 0.001`, `maxVel = 0.1`.

---

## 4. Adopted Masses, Internal Components & Validated Link Inertias

All masses below are adopted preliminary engineering estimates (exact sum = **`3.118000 kg`**, zero double-counting; also stored in `config/robot_physical_parameters.yaml`):

### Component Allocation (No Double-Counting)

| Adopted Component | Mass (kg) | Assigned Link | Position Source |
|---|---:|---|---|
| Acrylic base / middle / top plates | `0.296` / `0.429` / `0.603` | `chassis_link` | Exact CAD `base-1`, `middle-2`, `top-2` |
| Printed side panels combined (PLA 30% infill) | `0.750` | `chassis_link` | Exact CAD `sides-1` |
| Printed holders & 2 mm spacer combined (`0.080 kg` total) | `0.075884` + `0.004116` | `chassis_link` (incl. `0.00172 kg` spacer) + `camera_tilt_link` (`02_Frame_Locking_Tab`) | Split proportionally by CAD volume |
| Left & Right DC motors with encoders | `0.100` + `0.100` | `chassis_link` | Exact CAD `motor-10`, `motor-1` |
| Battery | `0.300` | `chassis_link` | Inside exact CAD `battery holder-1` cavity `(0.090, 0, 0.0385) m` |
| Raspberry Pi with cooling | `0.075` | `chassis_link` | Estimated on `middle-2` shelf `(0.090, 0, 0.123) m` |
| Motor driver, voltage converter & wiring | `0.120` | `chassis_link` | Estimated in lower/mid bay `(0.045, 0, 0.080) m` |
| Screws, nuts & fasteners (incl. inserts) | `0.030` | `chassis_link` | Distributed across chassis `(0.090, 0, 0.095) m` |
| Left & Right wheels with couplers | `0.085` + `0.085` | `left_wheel_link`, `right_wheel_link` | Exact CAD wheel transforms |
| Spherical caster | `0.040` | `caster_link` | Bottom-mounted below 2 mm spacer `(0.190, 0, 0.00794) m` |
| Camera | `0.015` | `camera_tilt_link` | Exact CAD `03_Camera_Reference` |
| ToF sensor | `0.005` | `tof_link` | Exact CAD `TOF_HOLDER-2` `(0.272, 0, 0.1755) m` |
| IMU | `0.005` | `imu_link` | Estimated on `middle-2` shelf centerline `(0.090, 0, 0.1155) m` |
| **Nominal Total Robot Mass** | **`3.118000`** | **7 Inertial Links** | **Exact match (zero double-counting)** |

### Resulting Link Inertial Tensors (All Sylvester Positive-Definite & Triangle-Inequality Valid)

| Link | Mass (kg) | Local CoM (m) | `ixx` | `iyy` | `izz` | `ixy` | `ixz` | `iyz` | Valid |
|---|---:|---|---:|---:|---:|---:|---:|---:|:---:|
| `chassis_link` | `2.878884` | `(0.0811, -0.0001, 0.0529)` | `0.02450511` | `0.04091130` | `0.04939182` | `-0.00005515` | `-0.00138438` | `-0.00000667` | PASS |
| `left_wheel_link` | `0.085000` | `(0.0000, +0.0002, 0.0000)` | `0.00005340` | `0.00008993` | `0.00005341` | `0` | `0` | `0` | PASS |
| `right_wheel_link` | `0.085000` | `(0.0000, -0.0002, 0.0000)` | `0.00005340` | `0.00008993` | `0.00005340` | `0` | `0` | `0` | PASS |
| `caster_link` | `0.040000` | `(0.0000, 0.0000, 0.0038)` | `0.00000346` | `0.00000294` | `0.00000389` | `0` | `0` | `0` | PASS |
| `camera_tilt_link` | `0.019116` | `(0.0117, 0.0000, -0.0022)` | `0.00000190` | `0.00000205` | `0.00000278` | `0.00000004` | `0.00000014` | `0.00000002` | PASS |
| `tof_link` | `0.005000` | `(0.0000, 0.0000, 0.0000)` | `0.00000013` | `0.00000006` | `0.00000009` | `0` | `0` | `0` | PASS |
| `imu_link` | `0.005000` | `(0.0000, 0.0000, 0.0000)` | `0.00000012` | `0.00000018` | `0.00000027` | `0` | `0` | `0` | PASS |
| **Total** | **`3.118000`** | **`(0.0803, -0.0001, 0.0920)`** | — | — | — | — | — | — | **PASS** |

---

## 5. Final Orthographic Views (Generated Directly from Expanded URDF)

![Orthographic Side View](docs/ortho_side.png)
![Orthographic Front View](docs/ortho_front.png)
![Orthographic Top View](docs/ortho_top.png)

---

## 6. Validation Matrix: Offline (Executed on Windows) vs. Runtime (Pending on Ubuntu)

### A. Offline Checks Executed & Passed on Windows

| # | Offline Verification Check | Status | Verified Result |
|---:|---|:---:|---|
| 1 | XML/Xacro/SDF well-formedness & full Xacro expansion | **PASS** | All `.xacro`, `package.xml`, `empty.sdf` valid; zero unexpanded expressions |
| 2 | Wheel diameter, radius, separation & wheelbase | **PASS** | Unscaled `85.01 mm` OD (`r = 0.0425 m`), sep `240.0 mm`, wheelbase `190.0 mm` |
| 3 | Overall robot dimensions & max width (`<= 300 mm`) | **PASS** | `385.40 × 278.00 × 242.00 mm` (`22.0 mm` width margin) |
| 4 | `caster_spacer.stl` thickness & placement | **PASS** | `2.000 mm` thick, `Z = [20.000, 22.000] mm` flush between caster & base plate |
| 5 | Wheel & caster ground-contact alignment (horizontal chassis) | **PASS** | Left wheel `Z = 0.0000 m`, Right wheel `Z = 0.0000 m`, Caster `Z = 0.0000 m`, Base `Z = 22.000 mm` |
| 6 | Collision clearances & visual/collision consistency | **PASS** | Zero overlaps between chassis/sensor boxes and wheels/caster; `12` binary STLs valid (`scale="1 1 1"`) |
| 7 | Ultrasonic removal & ToF/Camera/IMU sensor orientations | **PASS** | Zero ultrasonic refs; `tof_link` `+X` fwd; `camera_optical_frame` `30.00°` down (REP-103) |
| 8 | Mass (`3.118000 kg`), inertia PD & triangle inequalities | **PASS** | All 7 inertial links strictly valid; zero double-counting |
| 9 | Preliminary friction settings (`wheels=0.8`, `caster=0.01`) | **PASS** | Verified in expanded URDF |
| 10 | TF tree connectivity & `robot_physical_parameters.yaml` | **PASS** | `11` links, `10` joints, root `base_footprint`; YAML present & installed via CMake |

### B. Runtime Checks NOT Yet Executed (Require Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic)

No ROS 2, Gazebo, or WSL runtime exists on this Windows host. Execute `./scripts/verify_on_ubuntu.sh` and the launch files on Ubuntu to verify:
1. `colcon build --symlink-install` succeeds cleanly with all dependencies.
2. Native ROS 2 `xacro` expansion and `check_urdf` succeed.
3. Gazebo Harmonic `gz sdf -p` converts the URDF cleanly and resolves all `package://` STL meshes.
4. `python3 -m py_compile` on `display.launch.py` and `gazebo_empty.launch.py`.
5. Interactive RViz2 display (`display.launch.py`) and empty Gazebo Harmonic spawn stability (`gazebo_empty.launch.py`).
