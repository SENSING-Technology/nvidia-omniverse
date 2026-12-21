# sensing_camera_description

Standard ROS 2 camera description package for all **17** Sensing camera models (**21** calibrated cameras total), following REP-103 (body frames) and REP-105 (optical frames), aligned with official Sensing datasheets and matching the SimReady USD camera assets.

## Included Models (17 Total / 21 Calibrated Cameras)

### Stereo Cameras (4 models — macro: 3 joints / 3 links, standalone: 2 joints / 3 links, 60.0 mm nominal baseline)

| Slug | Size (L×W×H, mm) | Mass (datasheet) | Optical Recess | Resolution / Model | `camera_info` YAML |
|---|---|---|---|---|---|
| `s56c` | 39.7 × 84.0 × 30.0 | 0.150 kg | 0.37 mm | 2560×1984 `equidistant` | `s56c_left`, `s56c_right` |
| `s36a` | 41.8 × 84.0 × 27.0 | 0.085 kg | 4.73 mm | 1920×1536 `equidistant` | `s36a_left`, `s36a_right` |
| `s56d` | 43.3 × 84.0 × 27.0 | 0.082 kg | 4.456 mm | 2560×1984 `equidistant` | `s56d_left`, `s56d_right` |
| `s56y` | 43.3 × 84.0 × 27.0 | 0.085 kg | 4.456 mm | 2400×1800 `equidistant` | `s56y_left`, `s56y_right` |

### Monocular Cameras (13 models — macro: 2 joints / 2 links, standalone: 1 joint / 2 links, 2.0 mm nominal optical recess)

| Slug | Size (L×W×H, mm) | Mass (datasheet) | Resolution / Model | `camera_info` YAML |
|---|---|---|---|---|
| `sg2_ox03cc_5200_g2f_h60fa` | 50.4 × 30.0 × 30.0 | 0.048 kg | 1920×1080 `rational_polynomial` | ✅ |
| `sg2_ar0233c_5200_g2a_h60fa` | 49.7 × 30.0 × 30.0 | 0.048 kg | 1920×1080 `rational_polynomial` | ✅ |
| `sg2_ar0233c_5200_g2a_h100f1a` | 50.1 × 30.0 × 30.0 | 0.048 kg | 1920×1080 `rational_polynomial` | ✅ |
| `sg3s_isx031c_gmsl2f_h190xa` | 45.5 × 25.0 × 25.0 | 0.045 kg | 1920×1536 `equidistant` | ✅ |
| `sg5_imx490c_5300_gmsl2_h110sa` | 57.9 × 40.0 × 40.0 | 0.075 kg | 2880×1860 `rational_polynomial` | ✅ |
| `sg8s_ar0820c_5300_g2a_h30ya` | 62.2 × 30.0 × 30.0 | 0.075 kg | 3840×2160 `rational_polynomial` | ✅ |
| `sg8s_ar0820c_5300_g2a_h60sa` | 54.6 × 30.0 × 30.0 | 0.070 kg | 3840×2160 `rational_polynomial` | ✅ |
| `sg8s_ar0820c_5300_g2a_h120ya` | 60.2 × 30.0 × 30.0 | 0.072 kg | 3840×2160 `rational_polynomial` | ✅ |
| `shf3g` | 43.8 × 25.5 × 25.3 | 0.045 kg | 2064×1552 `equidistant` | ✅ |
| `shf3l` | 45.6 × 25.5 × 25.3 | 0.045 kg | 1920×1536 `equidistant` | ✅ |
| `m3a` | 39.7 × 33.0 × 23.3 | 0.035 kg | 1920×1536 `equidistant` | ✅ |
| `syf2g_1120` | 41.8 × 25.0 × 25.0 | 0.045 kg | 1920×1200 `equidistant` | ✅ |
| `syw2g` | 42.4 × 25.0 × 25.0 | 0.045 kg | 1920×1200 `rational_polynomial` | ✅ |

## Coordinate Conventions

- **Camera body frame (`<name>_link`)**: REP-103 right-handed (`+X` forward, `+Y` left, `+Z` up) with origin `(0, 0, 0)` at the **camera model center**. Carries the merged exterior mesh, simplified collision box, and whole-camera inertial. All 17 models match their official datasheet installation & imaging orientations (`SG5` and `S56C` 180° inverted source exports corrected).
  - In `*_macro.xacro`, `parent` attaches via `<name>_mount_joint -> <name>_link` (**mono = 2 joints + 2 links**, **stereo = 3 joints + 3 links**).
  - In standalone `*.urdf`, `<name>_link` is the root (**mono = 1 joint + 2 links**, **stereo = 2 joints + 3 links**).
- **Optical frame (`*_optical_frame` / `*_left_optical_frame` / `*_right_optical_frame`)**: Empty link connected directly by 1 fixed joint from `<name>_link` with optical origin recessed behind the front lens vertex per official datasheets (`S56C: 0.37 mm`, `S36A: 4.73 mm`, `S56D/S56Y: 4.456 mm`, monocular models: `2.0 mm` nominal) and standard ROS optical rotation `rpy="-pi/2 0 -pi/2"` (`+X` right, `+Y` down, `+Z` forward).
- **Camera calibration (`config/*_camera_info.yaml`)**: Standard ROS 2 `camera_info_manager` format for all **21** cameras. `S36A`, `S56D`, and `S56Y` are converted from factory Mei `omni-radtan` calibrations to monotonic OpenCV `equidistant` fisheye (`0.20–0.68 px` RMS fit error), with original `omni-radtan` parameters and stereo `R, T` preserved verbatim in YAML comments.
- **Units**: Meters and radians. All 15 models with 10× mm-vs-cm mismatch in legacy USD exports are corrected to true physical millimeter dimensions (`SHF3G` and `SHF3L` were already in meters).

## Usage

```bash
# Build in a ROS 2 workspace
colcon build --packages-select sensing_camera_description
source install/setup.bash

# Preview any camera in RViz2
ros2 launch sensing_camera_description display.launch.py model:=sg2_ox03cc_5200_g2f_h60fa

# Preview all 17 models side-by-side in Isaac Sim
<ISAAC_SIM_PATH>/python.sh sensing_camera_description/scripts/preview_in_isaacsim.py

# Regenerate & validate all 17 models
python3 sensing_camera_description/scripts/build_camera_description.py
python3 sensing_camera_description/scripts/validate_package.py
```
