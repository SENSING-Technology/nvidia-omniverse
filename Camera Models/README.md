# sensing_camera_usd

Standardized **OpenUSD / NVIDIA SimReady / Isaac Sim 6.0** camera asset library covering all **17** Sensing camera models, 100% geometrically and optically aligned with [sensing_camera_description/](../sensing_camera_description).

## What Was Fixed Compared to Legacy USDs

1. **Explicit Stage Units & Orientation**: Every asset explicitly authors `metersPerUnit = 1.0`, `upAxis = "Z"`, and `defaultPrim = /<MODEL>`.
2. **True Physical Millimeter Scale & Centered Origin**: Corrected the 10× cm-vs-mm scale error on all 15 affected models (`SHF3G`/`SHF3L` preserved at true scale), centered at `(0, 0, 0)` in REP-103 (`+X` forward, `+Y` left, `+Z` up), matching the URDFs to `< 0.01 mm`.
3. **Clean Self-Contained Visuals**: Preserved OmniPBR materials (+ `UsdPreviewSurface` fallback) under `/<MODEL>/Looks`, stripped all host absolute paths (`/home/sensing/...`), `/Root/TV`, `/Root/Cone`, `OmniverseKitViewportCameraMesh`, hidden internal PCBs/seals, and `M3A`'s trailing pigtail cable.
4. **SimReady Physics & Collision**: Applied `UsdPhysics.RigidBodyAPI` + `MassAPI` (whole-camera mass, CoM, inertia) on `/<MODEL>` and added a simplified guide-purpose `UsdPhysics.CollisionAPI` box under `/<MODEL>/Collision/Box`.
5. **Standard Optics & Calibrated Cameras**:
   - Every lens has a dedicated ROS optical frame Xform (`<slug>[_left|_right]_optical_frame`, recessed **2.0 mm** inside the front lens vertex; **60.0 mm** nominal baseline for stereo) with a child `UsdGeom.Camera` rotated `180°` about local X (`+X` right, `+Y` up, `-Z` forward).
   - 14 calibrated models carry exact OpenCV pinhole (`rational_polynomial`) or fisheye (`equidistant`) `omni:lensdistortion` attributes; the 3 uncalibrated stereo models (`S36A`, `S56D`, `S56Y`) carry working nominal 1920×1080 pinhole cameras tagged `calibrationStatus = "nominal_pending_factory_calibration"`.
6. **Complete ROS 2 OmniGraph (`/<MODEL>/ROS2_Graph`)**: Every asset ships with self-contained Isaac Sim 6.0 ROS 2 graphs publishing:
   - RGB `image_raw` (`ROS2CameraHelper`)
   - Exact calibrated `camera_info` (`ROS2PublishCameraInfo`, preserving distinct `fx` and `fy`)
   - `/tf` from body root to every optical frame (`ROS2PublishTransformTree`)

## Asset Structure

```text
/<MODEL>                           # defaultPrim, RigidBodyAPI, MassAPI (REP-103 body center)
├── Geometry/                      # Exterior visual meshes (meters, OmniPBR + UsdPreviewSurface)
├── Looks/                         # Portable built-in OmniPBR materials (0 external paths)
├── Collision/Box                  # Simplified guide-purpose CollisionAPI box
├── <slug>[_left|_right]_optical_frame/
│   └── [Left_|Right_]Camera       # UsdGeom.Camera + omni:lensdistortion intrinsics
└── ROS2_Graph/
    ├── ROS2_Camera (or ROS2_Left / ROS2_Right)
    └── ROS2_TF
```

## Regenerate & Audit

```bash
/home/sensing/miniforge3/bin/python3 sensing_camera_usd/scripts/build_standard_usd.py
/home/sensing/miniforge3/bin/python3 sensing_camera_usd/scripts/audit_standard_usd.py
```
