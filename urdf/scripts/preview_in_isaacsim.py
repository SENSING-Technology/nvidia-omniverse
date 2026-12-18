#!/usr/bin/env python3
"""Launch Isaac Sim 6.0 GUI and load all 17 refactored standard camera URDFs in a clean showroom grid.

Usage:
    /home/sensing/isaacsim6/python.sh sensing_camera_description/scripts/preview_in_isaacsim.py
"""

from __future__ import annotations

import shutil
from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({
    "headless": False,
    "width": 1600,
    "height": 960,
})

import omni.usd
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.viewports import set_camera_view
from pxr import Gf, UsdGeom, UsdLux

enable_extension("isaacsim.asset.importer.urdf")
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

PKG_ROOT = Path(__file__).resolve().parents[1]
OUT_BASE = Path("/tmp/isaac_urdf_preview_all17")
if OUT_BASE.exists():
    shutil.rmtree(OUT_BASE)
OUT_BASE.mkdir(parents=True, exist_ok=True)

ROWS = [
    (
        "Stereo_4",
        0.10,   # x
        0.13,   # y spacing
        0.025,  # z height (model-centered origin -> 25 mm above ground)
        [
            ("S56C", "s56c", None),
            ("S36A", "s36a", None),
            ("S56D", "s56d", None),
            ("S56Y", "s56y", None),
        ],
    ),
    (
        "Automotive_Mono_7",
        -0.06,  # x
        0.085,  # y spacing
        0.025,  # z height (model-centered origin -> 25 mm above ground)
        [
            ("SG2_OX03CC_5200_G2F_H60FA", "sg2_ox03cc_5200_g2f_h60fa", None),
            ("SG2_AR0233C_5200_G2A_H60FA", "sg2_ar0233c_5200_g2a_h60fa", None),
            ("SG2_AR0233C_5200_G2A_H100F1A", "sg2_ar0233c_5200_g2a_h100f1a", None),
            ("SG5_IMX490C_5300_GMSL2_H110SA", "sg5_imx490c_5300_gmsl2_h110sa", None),
            ("SG8S_AR0820C_5300_G2A_H30YA", "sg8s_ar0820c_5300_g2a_h30ya", None),
            ("SG8S_AR0820C_5300_G2A_H60SA", "sg8s_ar0820c_5300_g2a_h60sa", None),
            ("SG8S_AR0820C_5300_G2A_H120YA", "sg8s_ar0820c_5300_g2a_h120ya", None),
        ],
    ),
    (
        "Compact_Mono_6",
        -0.22,  # x
        0.085,  # y spacing
        0.025,  # z height (model-centered origin -> 25 mm above ground)
        [
            ("SG3S_ISX031C_GMSL2F_H190XA", "sg3s_isx031c_gmsl2f_h190xa", None),
            ("SHF3G", "shf3g", None),
            ("SHF3L", "shf3l", None),
            ("SYF2G_1120", "syf2g_1120", None),
            ("SYW2G", "syw2g", None),
            ("M3A", "m3a", None),
        ],
    ),
]


def convert_urdf_to_usd(urdf_path: Path, slug: str) -> Path:
    out_dir = OUT_BASE / slug
    out_dir.mkdir(parents=True, exist_ok=True)
    cfg = URDFImporterConfig(
        urdf_path=str(urdf_path),
        usd_path=str(out_dir),
        merge_fixed_joints=False,
        merge_mesh=False,
        fix_base=True,
        collision_from_visuals=False,
        ros_package_paths=[{"name": "sensing_camera_description", "path": str(PKG_ROOT)}],
    )
    result_path = URDFImporter(cfg).import_urdf()
    print(f"[IsaacSim URDF Import] {slug:30s} -> {result_path}", flush=True)
    return Path(result_path)


def main():
    # 1. Convert all 17 standard URDFs to USD
    imported: dict[str, Path] = {}
    for _, _, _, _, items in ROWS:
        for _, slug, _ in items:
            imported[slug] = convert_urdf_to_usd(PKG_ROOT / "urdf" / f"{slug}.urdf", slug)

    # 2. Build showroom stage
    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)

    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    # Lighting
    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(1200.0)
    distant = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    distant.CreateIntensityAttr(1500.0)
    distant.AddRotateXYZOp().Set(Gf.Vec3f(45.0, 20.0, 30.0))

    # Ground plane
    ground = UsdGeom.Mesh.Define(stage, "/World/GroundPlane")
    s = 2.0
    ground.CreatePointsAttr([(-s, -s, 0.0), (s, -s, 0.0), (s, s, 0.0), (-s, s, 0.0)])
    ground.CreateFaceVertexCountsAttr([4])
    ground.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    ground.CreateDisplayColorAttr([(0.32, 0.34, 0.38)])

    # Reference 10 cm x 10 cm x 10 cm cube (visual ruler!)
    ref_cube = UsdGeom.Cube.Define(stage, "/World/Reference_10cm_Cube")
    ref_cube.CreateSizeAttr(0.10)
    ref_cube.AddTranslateOp().Set(Gf.Vec3d(0.24, -0.34, 0.05))
    ref_cube.CreateDisplayColorAttr([(0.15, 0.65, 0.85)])

    # Place all 17 cameras in 3 organized rows, all facing +X
    total = 0
    for group_name, x_pos, y_step, default_z, items in ROWS:
        UsdGeom.Xform.Define(stage, f"/World/{group_name}")
        n = len(items)
        y_start = 0.5 * (n - 1) * y_step
        for idx, (label, slug, z_override) in enumerate(items):
            y_pos = y_start - idx * y_step
            z_pos = z_override if z_override is not None else default_z
            prim = UsdGeom.Xform.Define(stage, f"/World/{group_name}/{label}")
            prim.GetPrim().GetReferences().AddReference(str(imported[slug]))
            prim.AddTranslateOp().Set(Gf.Vec3d(x_pos, y_pos, z_pos))
            total += 1

    # Frame viewport nicely looking at all 17 cameras from front-elevated angle
    for _ in range(5):
        simulation_app.update()
    set_camera_view(
        eye=[0.62, 0.34, 0.38],
        target=[-0.06, 0.0, 0.05],
        camera_prim_path="/OmniverseKit_Persp",
    )

    print(f"[IsaacSim Preview Ready] All {total}/17 standard camera URDFs loaded into /World:", flush=True)
    print("  - /World/Stereo_4           (4 stereo: S56C, S36A, S56D, S56Y)", flush=True)
    print("  - /World/Automotive_Mono_7  (7 mono: SG2 x3, SG5 x1, SG8S x3)", flush=True)
    print("  - /World/Compact_Mono_6     (6 mono: SG3S, SHF3G, SHF3L, SYF2G_1120, SYW2G, M3A)", flush=True)
    print("  - /World/Reference_10cm_Cube (10 cm ruler cube)", flush=True)

    while simulation_app.is_running():
        simulation_app.update()

    simulation_app.close()


if __name__ == "__main__":
    main()
