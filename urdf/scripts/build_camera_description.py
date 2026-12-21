#!/usr/bin/env python3
"""Build the complete standard ROS 2 camera description package (sensing_camera_description).

Converts all 17 Sensing camera models from fragmented CAD/USD-exported URDFs
into clean, standard ROS 2 camera descriptions following REP-103 / REP-105:

* Single merged exterior visual mesh per camera model (meters, REP-103: +X fwd, +Y left, +Z up).
* Single simplified <box> collision envelope and single realistic <inertial> on <name>_link.
* Clean minimal TF tree (<name>_link origin at camera model/housing center):
    - Xacro macro (attaching to external robot parent):
        Monocular (2 joints, 2 links): parent -> <name>_link -> <name>_optical_frame
        Stereo    (3 joints, 3 links): parent -> <name>_link -> <name>_left_optical_frame
                                                             -> <name>_right_optical_frame
    - Standalone URDF (root = <name>_link, no external parent yet):
        Monocular (1 joint,  2 links): <name>_link -> <name>_optical_frame
        Stereo    (2 joints, 3 links): <name>_link -> <name>_left_optical_frame
                                                   -> <name>_right_optical_frame
* Complete ROS 2 camera_info YAML files (K, D, R, P) wherever calibration exists.

Only requires Python 3 standard library + numpy + PyYAML.
"""

from __future__ import annotations

import argparse
import math
import struct
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

PKG_NAME = "sensing_camera_description"
HALF_PI = math.pi / 2.0
ENTRANCE_PUPIL_RECESS_M = 0.002  # Nominal 2.0 mm entrance-pupil depth behind front lens vertex


# --------------------------------------------------------------------------- #
# Math & STL helpers
# --------------------------------------------------------------------------- #
def rpy_to_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def mat_to_rpy(rot: np.ndarray) -> tuple[float, float, float]:
    """Extract fixed-axis XYZ (roll, pitch, yaw) from a 3x3 rotation matrix."""
    sy = max(-1.0, min(1.0, float(-rot[2, 0])))
    pitch = math.asin(sy)
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(rot[2, 1], rot[2, 2])
        yaw = math.atan2(rot[1, 0], rot[0, 0])
    else:
        roll = math.atan2(-rot[1, 2], rot[1, 1])
        yaw = 0.0
    return tuple(0.0 if abs(v) < 1e-12 else v for v in (roll, pitch, yaw))


def fmt(v: float, prec: int = 6) -> str:
    if abs(v) < 5e-10:
        return "0"
    s = f"{v:.{prec}f}".rstrip("0").rstrip(".")
    return "0" if s in ("", "-0") else s


def read_binary_stl(path: Path) -> np.ndarray:
    """Read binary STL and return triangle vertices of shape (N, 3, 3)."""
    with open(path, "rb") as f:
        header = f.read(80)
        count_bytes = f.read(4)
        if len(count_bytes) < 4:
            raise ValueError(f"Invalid STL file: {path}")
        n_tris = struct.unpack("<I", count_bytes)[0]
        data = f.read(n_tris * 50)
        if len(data) < n_tris * 50:
            raise ValueError(f"Truncated binary STL: {path} (header={header[:20]!r})")

    tris = np.empty((n_tris, 3, 3), dtype=np.float64)
    for i in range(n_tris):
        vals = struct.unpack_from("<12f", data, i * 50)
        tris[i, 0] = vals[3:6]
        tris[i, 1] = vals[6:9]
        tris[i, 2] = vals[9:12]
    return tris


def write_binary_stl(path: Path, tris: np.ndarray, header_text: str = "") -> None:
    """Write triangle vertices of shape (N, 3, 3) to a binary STL file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    n_tris = len(tris)
    v0 = tris[:, 0, :]
    v1 = tris[:, 1, :]
    v2 = tris[:, 2, :]
    normals = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, norms, out=np.zeros_like(normals), where=norms > 1e-15)

    header = header_text.encode("ascii", errors="ignore")[:80].ljust(80, b"\x00")
    buf = bytearray(84 + n_tris * 50)
    buf[:80] = header
    struct.pack_into("<I", buf, 80, n_tris)

    offset = 84
    for i in range(n_tris):
        struct.pack_into(
            "<12fH",
            buf,
            offset,
            float(normals[i, 0]), float(normals[i, 1]), float(normals[i, 2]),
            float(v0[i, 0]), float(v0[i, 1]), float(v0[i, 2]),
            float(v1[i, 0]), float(v1[i, 1]), float(v1[i, 2]),
            float(v2[i, 0]), float(v2[i, 1]), float(v2[i, 2]),
            0,
        )
        offset += 50

    path.write_bytes(buf)


def box_inertia(mass: float, sx: float, sy: float, sz: float) -> tuple[float, float, float]:
    return (
        mass / 12.0 * (sy * sy + sz * sz),
        mass / 12.0 * (sx * sx + sz * sz),
        mass / 12.0 * (sx * sx + sy * sy),
    )


# --------------------------------------------------------------------------- #
# Source URDF FK parser
# --------------------------------------------------------------------------- #
def parse_source_urdf_fk(urdf_path: Path):
    """Compute world transforms of every link in a source URDF."""
    root = ET.parse(urdf_path).getroot()
    children: dict[str, list[tuple[str, np.ndarray]]] = {}
    parent_of: dict[str, str] = {}
    all_links = [el.attrib["name"] for el in root.findall("link")]

    for j in root.findall("joint"):
        par = j.find("parent").attrib["link"]
        ch = j.find("child").attrib["link"]
        o = j.find("origin")
        xyz = (
            np.array([float(x) for x in o.attrib.get("xyz", "0 0 0").split()], dtype=float)
            if o is not None
            else np.zeros(3)
        )
        rpy = (
            [float(x) for x in o.attrib.get("rpy", "0 0 0").split()]
            if o is not None
            else [0.0, 0.0, 0.0]
        )
        T = np.eye(4)
        T[:3, :3] = rpy_to_mat(*rpy)
        T[:3, 3] = xyz
        children.setdefault(par, []).append((ch, T))
        parent_of[ch] = par

    roots = [l for l in all_links if l not in parent_of]
    if len(roots) != 1:
        raise RuntimeError(f"Expected 1 root link in {urdf_path}, got {roots}")
    root_link = roots[0]

    poses: dict[str, np.ndarray] = {root_link: np.eye(4)}
    stack = [root_link]
    while stack:
        u = stack.pop()
        for v, T in children.get(u, []):
            poses[v] = poses[u] @ T
            stack.append(v)

    mesh_links: list[tuple[str, str, Path]] = []
    for l in root.findall("link"):
        name = l.attrib["name"]
        vis = l.find("visual/geometry/mesh")
        if vis is not None:
            mesh_links.append((name, parent_of.get(name, ""), urdf_path.parent / vis.attrib["filename"]))

    return poses, parent_of, mesh_links


# --------------------------------------------------------------------------- #
# Model specifications (all 17 Sensing camera models)
# --------------------------------------------------------------------------- #
@dataclass
class OpticalSpec:
    suffix: str                    # "" for mono, "left" / "right" for stereo
    source_link: str               # Link name in source URDF
    source_yaml: str | None        # Source camera_info yaml filename (or None if uncalibrated)
    yaml_out_suffix: str           # "" for mono, "_left" / "_right" for stereo
    note: str = ""


@dataclass
class CameraModelSpec:
    model_id: str                  # e.g. "SG2_OX03CC_5200_G2F_H60FA"
    slug: str                      # lowercase ROS identifier
    description: str
    source_dir: str                # relative to repo root
    source_urdf: str               # filename in source_dir
    scale_factor: float            # 0.1 for 10x cm-vs-mm models, 1.0 if already meters
    scale_note: str
    mass_kg: float                 # Estimated whole-camera mass in kg
    mass_note: str
    is_stereo: bool
    housing_parts: tuple[str, ...] # link or parent names defining main housing for origin centering
    exclude_parts: tuple[str, ...] # strictly internal link/parent names to drop from exterior STL
    origin_mode: str               # "housing_center" or "source_link:<name>"
    frame_mode: str = "optical_link"  # "optical_link", "stereo_cad_y_forward", "fakra_cad_frame"
    opticals: list[OpticalSpec] = field(default_factory=list)
    nominal_baseline_m: float | None = None
    calibrated_baseline_note: str = ""
    extra_urdf_note: str = ""
    min_z_clip_m: float | None = None  # Drop triangles extending below this Z in body frame (e.g. pigtail cable)
    entrance_pupil_recess_m: float = ENTRANCE_PUPIL_RECESS_M  # Entrance-pupil depth behind front lens vertex (m)
    roll_180: bool = False  # Rotate body 180 deg around +X (fixes source USD authored upside-down vs datasheet)
    pixel_pitch_um: float = 3.0  # Physical CMOS pixel pitch in micrometers (from official datasheet)
    nominal_intrinsics: dict | None = None  # Datasheet-derived nominal intrinsics when factory YAML is pending


def _std_mono_note(housing_mm: str, focal_note: str = "") -> str:
    extra = f", {focal_note}" if focal_note else ""
    return f"Corrected 10x unit mismatch (CAD authored in mm, USD metersPerUnit=0.01 -> {housing_mm} housing{extra})"


ALL_MODELS: dict[str, CameraModelSpec] = {
    # ---------------- Monocular GMSL2 (calibrated / authored optical) ----------------
    "SG2_OX03CC_5200_G2F_H60FA": CameraModelSpec(
        model_id="SG2_OX03CC_5200_G2F_H60FA",
        slug="sg2_ox03cc_5200_g2f_h60fa",
        description="Sensing SG2-OX03CC-5200-G2F-H60FA monocular automotive GMSL2 camera (60 deg HFOV)",
        source_dir="urdf/SG2_OX03CC_5200_G2F_H60FA",
        source_urdf="SG2_OX03CC_5200_G2F_H60FA.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("30x30x30 mm", "5.8 mm focal length"),
        mass_kg=0.048,
        mass_note="Datasheet weight <50 g (nominal 48 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("Top", "Bottom"),
        exclude_parts=("MainBoard", "Fakra_1", "SealRing"),
        origin_mode="housing_center",
        opticals=[OpticalSpec("", "root_sg2_ox03cc_5200_g2f_h60fa", "SG2_OX03CC_5200_G2F_H60FA_camera_info.yaml", "")],
    ),
    "SG2_AR0233C_5200_G2A_H60FA": CameraModelSpec(
        model_id="SG2_AR0233C_5200_G2A_H60FA",
        slug="sg2_ar0233c_5200_g2a_h60fa",
        description="Sensing SG2-AR0233C-5200-G2A-H60FA monocular automotive GMSL2 camera (60 deg HFOV)",
        source_dir="urdf/SG2_AR0233C_5200_G2A_H60FA",
        source_urdf="SG2_AR0233C_5200_G2A_H60FA.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("30x30x30 mm"),
        mass_kg=0.048,
        mass_note="Datasheet weight <50 g (nominal 48 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("top", "bottom"),
        exclude_parts=(),
        origin_mode="housing_center",
        opticals=[OpticalSpec("", "sg2_ar0233c_5200_g2a_h60fa_lens", "SG2_AR0233C_5200_G2A_H60FA_camera_info.yaml", "")],
    ),
    "SG2_AR0233C_5200_G2A_H100F1A": CameraModelSpec(
        model_id="SG2_AR0233C_5200_G2A_H100F1A",
        slug="sg2_ar0233c_5200_g2a_h100f1a",
        description="Sensing SG2-AR0233C-5200-G2A-H100F1A monocular automotive GMSL2 camera (100 deg HFOV)",
        source_dir="urdf/SG2_AR0233C_5200_G2A_H100F1A",
        source_urdf="SG2_AR0233C_5200_G2A_H100F1A.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("30x30x30 mm"),
        mass_kg=0.048,
        mass_note="Datasheet weight <50 g (nominal 48 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("top", "bottom"),
        exclude_parts=(),
        origin_mode="housing_center",
        opticals=[OpticalSpec("", "sg2_ar0233c_5200_g2a_h100f1a_lens", "SG2_AR0233C_5200_G2A_H100F1A_camera_info.yaml", "")],
    ),
    "SG3S_ISX031C_GMSL2F_H190XA": CameraModelSpec(
        model_id="SG3S_ISX031C_GMSL2F_H190XA",
        slug="sg3s_isx031c_gmsl2f_h190xa",
        description="Sensing SG3S-ISX031C-GMSL2F-H190XA monocular surround-view fisheye camera (190 deg HFOV)",
        source_dir="urdf/SG3S_ISX031C_GMSL2F_H190XA",
        source_urdf="SG3S_ISX031C_GMSL2F_H190XA.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("25x25 mm", "re-centered and de-tilted from oblique CAD world pose"),
        mass_kg=0.045,
        mass_note="Datasheet weight <50 g (nominal 45 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("top", "bottom"),
        exclude_parts=(),
        origin_mode="housing_center",
        opticals=[OpticalSpec("", "sg3s_isx031c_gmsl2f_h190xa_lens", "SG3S_ISX031C_GMSL2F_H190XA_camera_info.yaml", "")],
    ),
    "SG5_IMX490C_5300_GMSL2_H110SA": CameraModelSpec(
        model_id="SG5_IMX490C_5300_GMSL2_H110SA",
        slug="sg5_imx490c_5300_gmsl2_h110sa",
        description="Sensing SG5-IMX490C-5300-GMSL2-H110SA monocular automotive GMSL2 camera (110 deg HFOV)",
        source_dir="urdf/SG5_IMX490C_5300_GMSL2_H110SA",
        source_urdf="SG5_IMX490C_5300_GMSL2_H110SA.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("40x40 mm"),
        mass_kg=0.075,
        mass_note="Datasheet weight <80 g (nominal 75 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("Top", "Bottom"),
        exclude_parts=(),
        origin_mode="housing_center",
        roll_180=True,  # Source USD Camera had Fakra at -Z (180 deg flipped vs all other 11 single-lens models)
        opticals=[OpticalSpec("", "root_sg5_imx490c_5300_gmsl2_h110sa", "SG5_IMX490C_5300_GMSL2_H110SA_camera_info.yaml", "")],
    ),
    "SG8S_AR0820C_5300_G2A_H30YA": CameraModelSpec(
        model_id="SG8S_AR0820C_5300_G2A_H30YA",
        slug="sg8s_ar0820c_5300_g2a_h30ya",
        description="Sensing SG8S-AR0820C-5300-G2A-H30YA monocular 8MP telephoto GMSL2 camera (30 deg HFOV)",
        source_dir="urdf/SG8S_AR0820C_5300_G2A_H30YA",
        source_urdf="SG8S_AR0820C_5300_G2A_H30YA.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("30x30 mm"),
        mass_kg=0.075,
        mass_note="Datasheet weight <80 g (nominal 75 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("top", "bottom"),
        exclude_parts=(),
        origin_mode="housing_center",
        pixel_pitch_um=2.1,
        opticals=[OpticalSpec("", "sg8s_ar0820c_5300_g2a_h30ya_lens", "SG8S_AR0820C_5300_G2A_H30YA_camera_info.yaml", "")],
    ),
    "SG8S_AR0820C_5300_G2A_H60SA": CameraModelSpec(
        model_id="SG8S_AR0820C_5300_G2A_H60SA",
        slug="sg8s_ar0820c_5300_g2a_h60sa",
        description="Sensing SG8S-AR0820C-5300-G2A-H60SA monocular 8MP GMSL2 camera (60 deg HFOV)",
        source_dir="urdf/SG8S_AR0820C_5300_G2A_H60SA",
        source_urdf="SG8S_AR0820C_5300_G2A_H60SA.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("30x30 mm"),
        mass_kg=0.070,
        mass_note="Datasheet weight <80 g (nominal 70 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("top", "bottom"),
        exclude_parts=(),
        origin_mode="housing_center",
        pixel_pitch_um=2.1,
        opticals=[OpticalSpec("", "sg8s_ar0820c_5300_g2a_h60sa_lens", "SG8S_AR0820C_5300_G2A_H60SA_camera_info.yaml", "")],
    ),
    "SG8S_AR0820C_5300_G2A_H120YA": CameraModelSpec(
        model_id="SG8S_AR0820C_5300_G2A_H120YA",
        slug="sg8s_ar0820c_5300_g2a_h120ya",
        description="Sensing SG8S-AR0820C-5300-G2A-H120YA monocular 8MP wide-angle GMSL2 camera (120 deg HFOV)",
        source_dir="urdf/SG8S_AR0820C_5300_G2A_H120YA",
        source_urdf="SG8S_AR0820C_5300_G2A_H120YA.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("30x30 mm"),
        mass_kg=0.072,
        mass_note="Datasheet weight <80 g (nominal 72 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("Top", "Botton"),
        exclude_parts=(),
        origin_mode="housing_center",
        pixel_pitch_um=2.1,
        opticals=[OpticalSpec("", "sg8s_ar0820c_5300_g2a_h120ya_lens", "SG8S_AR0820C_5300_G2A_H120YA_camera_info.yaml", "")],
    ),
    "SHF3G": CameraModelSpec(
        model_id="SHF3G",
        slug="shf3g",
        description="Sensing SHF3G compact monocular fisheye GMSL2 camera",
        source_dir="urdf/SHF3G",
        source_urdf="SHF3G.urdf",
        scale_factor=1.0,
        scale_note="Already authored at true meter scale (25.1x25.1x43.8 mm); re-centered to REP-103 body frame",
        mass_kg=0.045,
        mass_note="Datasheet weight <50 g (nominal 45 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("Top", "Bottom"),
        exclude_parts=("MainBoard",),
        origin_mode="housing_center",
        pixel_pitch_um=2.25,
        opticals=[OpticalSpec("", "SHF3G_lens_0", "SHF3G_camera_info.yaml", "")],
    ),
    "SHF3L": CameraModelSpec(
        model_id="SHF3L",
        slug="shf3l",
        description="Sensing SHF3L compact monocular GMSL2 camera",
        source_dir="urdf/SHF3L",
        source_urdf="SHF3L.urdf",
        scale_factor=1.0,
        scale_note="Already authored at true meter scale (26.6x26.4x45.6 mm); re-centered and de-tilted to REP-103",
        mass_kg=0.045,
        mass_note="Datasheet weight <50 g (nominal 45 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("Top", "Bottom"),
        exclude_parts=("MainBoard", "SealRing", "Fakra_01"),
        origin_mode="housing_center",
        opticals=[OpticalSpec("", "SHF3L_lens_0", "SHF3L_camera_info.yaml", "")],
    ),
    "M3A": CameraModelSpec(
        model_id="M3A",
        slug="m3a",
        description="Sensing M3A compact monocular fisheye camera module (pigtail cable & Fakra plug omitted)",
        source_dir="urdf/M3A",
        source_urdf="M3A.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("17x17 mm head + 33 mm rear flange", "trailing pigtail cable and Fakra plug removed"),
        mass_kg=0.035,
        mass_note="Estimated camera-head mass without pigtail cable (35 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("Top",),
        exclude_parts=("Fakra",),
        origin_mode="housing_center",
        opticals=[OpticalSpec("", "m3a_1_optical", "M3A_camera_info.yaml", "")],
        min_z_clip_m=-0.020,
    ),
    # ---------------- Monocular compact preview models (CAD Fakra/Lens frame) ----------------
    "SYF2G_1120": CameraModelSpec(
        model_id="SYF2G_1120",
        slug="syf2g_1120",
        description="Sensing SYF2G-1120 compact monocular fisheye GMSL2 camera",
        source_dir="urdf/SYF2G_1120",
        source_urdf="SYF2G_1120.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("25x25 mm", "re-centered and de-tilted from CAD Fakra/Lens axes"),
        mass_kg=0.045,
        mass_note="Estimated whole-camera mass (45 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("Top", "Bottom"),
        exclude_parts=("Board",),
        origin_mode="housing_center",
        frame_mode="fakra_cad_frame",
        opticals=[OpticalSpec("", "LENS", "SYF2G_1120_camera_info.yaml", "", note="Nominal CAD lens-front optical pose")],
        extra_urdf_note="Optical frame origin is derived from CAD LENS front tip (verify against factory extrinsics).",
    ),
    "SYW2G": CameraModelSpec(
        model_id="SYW2G",
        slug="syw2g",
        description="Sensing SYW2G compact monocular wide-angle GMSL2 camera",
        source_dir="urdf/SYW2G",
        source_urdf="SYW2G.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("25x25 mm", "re-centered and de-tilted from CAD Fakra/Lens axes"),
        mass_kg=0.045,
        mass_note="Estimated whole-camera mass (45 g); replace with measured value if used for dynamics",
        is_stereo=False,
        housing_parts=("Top", "Bottom"),
        exclude_parts=("Board",),
        origin_mode="housing_center",
        frame_mode="fakra_cad_frame",
        opticals=[OpticalSpec("", "Lens0", "SYW2G_camera_info.yaml", "", note="Nominal CAD lens-front optical pose")],
        extra_urdf_note="Optical frame origin is derived from CAD Lens0 front tip (verify against factory extrinsics).",
    ),
    # ---------------- Stereo cameras ----------------
    "S56C": CameraModelSpec(
        model_id="S56C",
        slug="s56c",
        description="Sensing S56C stereo GMSL2 fisheye camera (60 mm nominal baseline)",
        source_dir="urdf/S56C",
        source_urdf="S56C.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("84x30 mm", "60.0 mm nominal baseline"),
        mass_kg=0.150,
        mass_note="Datasheet weight <200 g (nominal 150 g); replace with measured value if used for dynamics",
        is_stereo=True,
        housing_parts=("Top", "Bottom"),
        exclude_parts=("MainBoard", "Fakra_01"),
        origin_mode="source_link:S56C",
        roll_180=True,  # Official Astra S56x datasheet shows Fakra locking tab on -Y (right); source USD was 180 deg inverted
        entrance_pupil_recess_m=0.00037,  # Official Astra S56C datasheet p.4: 0.37 mm behind lens front surface
        pixel_pitch_um=2.25,
        opticals=[
            # After 180 deg roll about +X, source Camera_1_optical sits at +Y (Left / camera0) and Camera_optical at -Y (Right / camera1)
            OpticalSpec("left", "Camera_1_optical", "S56C_Camera_1_camera_info.yaml", "_left", note="Left lens (camera0, +Y)"),
            OpticalSpec("right", "Camera_optical", "S56C_Camera_camera_info.yaml", "_right", note="Right lens (camera1, -Y)"),
        ],
        nominal_baseline_m=0.060,
        calibrated_baseline_note="Nominal CAD baseline is 0.060 m; override the 'baseline' xacro parameter for per-unit stereo calibration (e.g. 0.058826 m).",
    ),
    "S36A": CameraModelSpec(
        model_id="S36A",
        slug="s36a",
        description="Sensing S36A stereo GMSL2 camera (60 mm nominal baseline, 1920x1536, 120 deg HFOV)",
        source_dir="urdf/S36A",
        source_urdf="S36A.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("84x27 mm", "60.0 mm nominal baseline"),
        mass_kg=0.085,
        mass_note="Official S36A datasheet weight: 85 +/- 10 g",
        is_stereo=True,
        housing_parts=("Top", "Bottom"),
        exclude_parts=("Board",),
        origin_mode="source_link:S36A",
        frame_mode="stereo_cad_y_forward",
        entrance_pupil_recess_m=0.00473,  # Official S36A datasheet p.4: -4.73 mm from lens top surface
        pixel_pitch_um=3.0,
        nominal_intrinsics={
            "width": 1920, "height": 1536,
            "fx": 980.0, "fy": 980.0, "cx": 960.0, "cy": 768.0,  # EFL=2.94mm / 3.0um
            "distortion_model": "equidistant", "D": [0.0, 0.0, 0.0, 0.0],
        },
        opticals=[
            OpticalSpec("left", "Lens0", "factory:omni-radtan", "_left", note="Left lens (camera0, +Y), converted from factory omni-radtan"),
            OpticalSpec("right", "Lens1", "factory:omni-radtan", "_right", note="Right lens (camera1, -Y), converted from factory omni-radtan"),
        ],
        nominal_baseline_m=0.060,
        calibrated_baseline_note="Nominal CAD baseline is 0.060 m; override the 'baseline' xacro parameter for per-unit stereo calibration (factory sample H120TA-D60-I11210150: 0.060037 m).",
        extra_urdf_note="Optical origin recessed 4.73 mm behind front lens surface per official S36A datasheet.",
    ),
    "S56D": CameraModelSpec(
        model_id="S56D",
        slug="s56d",
        description="Sensing S56D stereo GMSL2 camera (60 mm nominal baseline, 2560x1984, 140 deg HFOV)",
        source_dir="urdf/S56D",
        source_urdf="S56D.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("84x27 mm", "60.0 mm nominal baseline"),
        mass_kg=0.082,
        mass_note="Official S56D datasheet weight: 82 +/- 10 g",
        is_stereo=True,
        housing_parts=("Top", "Bottom"),
        exclude_parts=("Board",),
        origin_mode="source_link:S56D",
        frame_mode="stereo_cad_y_forward",
        entrance_pupil_recess_m=0.004456,  # Official S56D datasheet p.4: -4.456 mm from lens top surface
        pixel_pitch_um=2.25,
        nominal_intrinsics={
            "width": 2560, "height": 1984,
            "fx": 1186.6667, "fy": 1186.6667, "cx": 1280.0, "cy": 992.0,  # EFL=2.67mm / 2.25um
            "distortion_model": "equidistant", "D": [0.0, 0.0, 0.0, 0.0],
        },
        opticals=[
            OpticalSpec("left", "Lens1", "factory:omni-radtan", "_left", note="Left lens (camera0, +Y), converted from factory omni-radtan"),
            OpticalSpec("right", "Lens0", "factory:omni-radtan", "_right", note="Right lens (camera1, -Y), converted from factory omni-radtan"),
        ],
        nominal_baseline_m=0.060,
        calibrated_baseline_note="Nominal CAD baseline is 0.060 m; override the 'baseline' xacro parameter for per-unit stereo calibration (factory sample: 0.059947 m).",
        extra_urdf_note="Optical origin recessed 4.456 mm behind front lens surface per official S56D datasheet.",
    ),
    "S56Y": CameraModelSpec(
        model_id="S56Y",
        slug="s56y",
        description="Sensing S56Y stereo GMSL2 camera (60 mm nominal baseline, 2400x1800, 128 deg HFOV)",
        source_dir="urdf/S56Y",
        source_urdf="S56Y.urdf",
        scale_factor=0.1,
        scale_note=_std_mono_note("84x27 mm", "60.0 mm nominal baseline"),
        mass_kg=0.085,
        mass_note="Official S56Y datasheet weight: 85 +/- 10 g",
        is_stereo=True,
        housing_parts=("Top", "Bottom"),
        exclude_parts=("Board",),
        origin_mode="source_link:S56Y",
        frame_mode="stereo_cad_y_forward",
        entrance_pupil_recess_m=0.004456,  # Official S56Y datasheet p.4: -4.456 mm from lens top surface
        pixel_pitch_um=2.25,
        nominal_intrinsics={
            "width": 2400, "height": 1800,
            "fx": 1186.6667, "fy": 1186.6667, "cx": 1200.0, "cy": 900.0,  # EFL=2.67mm / 2.25um
            "distortion_model": "equidistant", "D": [0.0, 0.0, 0.0, 0.0],
        },
        opticals=[
            OpticalSpec("left", "Lens1", "factory:omni-radtan", "_left", note="Left lens (camera0, +Y), converted from factory omni-radtan"),
            OpticalSpec("right", "Lens0", "factory:omni-radtan", "_right", note="Right lens (camera1, -Y), converted from factory omni-radtan"),
        ],
        nominal_baseline_m=0.060,
        calibrated_baseline_note="Nominal CAD baseline is 0.060 m; override the 'baseline' xacro parameter for per-unit stereo calibration (factory sample H130TA-D60-I12160005: 0.060050 m).",
        extra_urdf_note="Optical origin recessed 4.456 mm behind front lens surface per official S56Y datasheet.",
    ),
}

# Backwards-compatible alias
PILOT_MODELS = ALL_MODELS


# --------------------------------------------------------------------------- #
# Core conversion logic
# --------------------------------------------------------------------------- #
def _part_matches(link_name: str, parent_name: str, targets: tuple[str, ...]) -> bool:
    tset = {t.lower() for t in targets}
    return link_name.lower() in tset or parent_name.lower() in tset


def compute_body_frame(spec: CameraModelSpec, poses: dict[str, np.ndarray], mesh_links: list) -> np.ndarray:
    """Compute T_raw_body (4x4 in scaled meters) aligning camera to REP-103 (+X fwd, +Y left, +Z up)."""
    if spec.frame_mode == "optical_link":
        # Optical frame has +X = right, +Y = down, +Z = forward
        # REP-103 body has  +X = forward (+Z_opt), +Y = left (-X_opt), +Z = up (-Y_opt)
        R_opt = poses[spec.opticals[0].source_link][:3, :3]
        R_body = np.column_stack([R_opt[:, 2], -R_opt[:, 0], -R_opt[:, 1]])
    elif spec.frame_mode == "stereo_cad_y_forward":
        # Stereo preview CADs (S36A/S56D/S56Y): lenses look along +Y_raw, left is -X_raw, up is +Z_raw
        R_body = np.column_stack([
            np.array([0.0, 1.0, 0.0]),
            np.array([-1.0, 0.0, 0.0]),
            np.array([0.0, 0.0, 1.0]),
        ])
    elif spec.frame_mode == "fakra_cad_frame":
        # SYF2G_1120 / SYW2G: Fakra X points backward (-fwd), Y points left (+left), Z points down (-up)
        R_f = poses["Fakra"][:3, :3]
        R_body = np.column_stack([-R_f[:, 0], R_f[:, 1], -R_f[:, 2]])
    else:
        raise ValueError(f"Unknown frame_mode: {spec.frame_mode}")

    # Re-orthonormalize cleanly
    u, _, vt = np.linalg.svd(R_body)
    R_body = u @ vt
    if np.linalg.det(R_body) < 0:
        R_body[:, 2] *= -1.0

    if spec.roll_180:
        # Rotate body frame 180 deg around +X (+X forward preserved, +Y left and +Z up inverted)
        R_body[:, 1] *= -1.0
        R_body[:, 2] *= -1.0

    # Determine origin in scaled raw coordinates
    s = spec.scale_factor
    if spec.origin_mode == "housing_center":
        housing_pts = []
        for link_name, parent_name, stl_path in mesh_links:
            if _part_matches(link_name, parent_name, spec.housing_parts):
                tris = read_binary_stl(stl_path) * s
                T = poses[link_name].copy()
                T[:3, 3] *= s
                pts = tris.reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]
                housing_pts.append(pts)
        if not housing_pts:
            raise RuntimeError(f"{spec.model_id}: no meshes matched housing_parts={spec.housing_parts}")
        all_h = np.vstack(housing_pts)
        # Compute housing bounding box center in the aligned body frame so oblique models center cleanly!
        h_in_body = all_h @ R_body
        center_in_body = 0.5 * (h_in_body.min(axis=0) + h_in_body.max(axis=0))
        origin = R_body @ center_in_body
    elif spec.origin_mode.startswith("source_link:"):
        ref_link = spec.origin_mode.split(":", 1)[1]
        origin = poses[ref_link][:3, 3].copy() * s
    else:
        raise ValueError(f"Unknown origin_mode: {spec.origin_mode}")

    T_raw_body = np.eye(4)
    T_raw_body[:3, :3] = R_body
    T_raw_body[:3, 3] = origin
    return T_raw_body


def merge_exterior_meshes(
    spec: CameraModelSpec,
    poses: dict[str, np.ndarray],
    mesh_links: list,
    T_raw_body: np.ndarray,
) -> tuple[np.ndarray, dict]:
    """Transform and merge all exterior STL triangles into the REP-103 body frame."""
    T_body_raw = np.linalg.inv(T_raw_body)
    s = spec.scale_factor

    merged_list = []
    included_parts = []
    excluded_parts = []

    for link_name, parent_name, stl_path in mesh_links:
        if spec.exclude_parts and _part_matches(link_name, parent_name, spec.exclude_parts):
            excluded_parts.append(f"{parent_name}/{link_name}")
            continue
        tris = read_binary_stl(stl_path) * s
        T_raw_mesh = poses[link_name].copy()
        T_raw_mesh[:3, 3] *= s
        T_body_mesh = T_body_raw @ T_raw_mesh

        flat = tris.reshape(-1, 3)
        transformed = (flat @ T_body_mesh[:3, :3].T + T_body_mesh[:3, 3]).reshape(-1, 3, 3)
        if spec.min_z_clip_m is not None:
            keep = transformed[:, :, 2].min(axis=1) >= spec.min_z_clip_m
            dropped = int((~keep).sum())
            if dropped:
                excluded_parts.append(f"{parent_name}/{link_name}:clipped_{dropped}_cable_tris")
            transformed = transformed[keep]
        if len(transformed) > 0:
            merged_list.append(transformed)
            included_parts.append(f"{parent_name}/{link_name} ({len(transformed)} tris)")

    merged = np.concatenate(merged_list, axis=0)
    flat_all = merged.reshape(-1, 3)
    mn = flat_all.min(axis=0)
    mx = flat_all.max(axis=0)
    ext = mx - mn
    center = 0.5 * (mn + mx)

    info = {
        "n_tris": len(merged),
        "included_count": len(included_parts),
        "excluded_parts": excluded_parts,
        "bbox_min": mn,
        "bbox_max": mx,
        "bbox_extents": ext,
        "bbox_center": center,
    }
    return merged, info


def compute_optical_poses_in_body(
    spec: CameraModelSpec,
    poses: dict[str, np.ndarray],
    T_raw_body: np.ndarray,
    mesh_info: dict,
) -> list[dict]:
    """Express each optical frame in the model-centered REP-103 <name>_link frame."""
    T_body_raw = np.linalg.inv(T_raw_body)
    s = spec.scale_factor
    front_x = float(mesh_info["bbox_max"][0])
    R_opt_std = rpy_to_mat(-HALF_PI, 0.0, -HALF_PI)

    results = []
    for opt in spec.opticals:
        T_raw_opt = poses[opt.source_link].copy()
        T_raw_opt[:3, 3] *= s
        if spec.frame_mode == "optical_link" and not spec.roll_180:
            T_body_opt = T_body_raw @ T_raw_opt
            xyz = T_body_opt[:3, 3].copy()
            rpy = mat_to_rpy(T_body_opt[:3, :3])
        else:
            # CAD lens-tip link or 180-deg rolled housing: take exact 3D position and canonical ROS optical rotation
            p_raw = T_raw_opt[:3, 3]
            xyz = (T_body_raw[:3, :3] @ p_raw) + T_body_raw[:3, 3]
            T_body_opt = np.eye(4)
            T_body_opt[:3, :3] = R_opt_std
            rpy = (-HALF_PI, 0.0, -HALF_PI)

        # Apply uniform nominal entrance-pupil depth behind front lens vertex
        xyz[0] = front_x - spec.entrance_pupil_recess_m
        T_body_opt[:3, 3] = xyz

        results.append({
            "spec": opt,
            "xyz": xyz,
            "rpy": rpy,
            "T_body_opt": T_body_opt,
        })

    # Safety check for stereo: guarantee index 0 is left (+Y_body) and index 1 is right (-Y_body)
    if spec.is_stereo:
        assert len(results) == 2
        assert results[0]["xyz"][1] > 0 and results[1]["xyz"][1] < 0, (
            f"{spec.model_id}: stereo left/right Y mismatch: left={results[0]['xyz']}, right={results[1]['xyz']}"
        )
    return results


# --------------------------------------------------------------------------- #
# File generators: camera_info YAML, xacro macro, wrapper xacro, standalone URDF
# --------------------------------------------------------------------------- #
def _parse_factory_paramout_txt(path: Path) -> dict:
    """Parse a factory ParamOut *.txt calibration file."""
    kv = {}
    for line in path.read_text(errors="ignore").splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            kv[k.strip()] = v.strip().split()[0]
    ctype = kv.get("type", "pinhole").lower()
    width = int(float(kv["imageWidth"]))
    height = int(float(kv["imageHeight"]))
    fx, fy = float(kv["fx"]), float(kv["fy"])
    cx, cy = float(kv["cx"]), float(kv["cy"])
    if ctype == "fisheye":
        dist_model = "equidistant"
        D = [float(kv[k]) for k in ("k1", "k2", "k3", "k4")]
    else:
        dist_model = "rational_polynomial"
        D = [float(kv.get(k, 0.0)) for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")]
    return {
        "width": width, "height": height,
        "fx": fx, "fy": fy, "cx": cx, "cy": cy,
        "distortion_model": dist_model, "D": D,
    }


# Authoritative factory ParamOut overrides for models whose legacy urdf/*_camera_info.yaml
# misclassified 8-parameter pinhole calibration as 4-parameter equidistant fisheye.
FACTORY_PARAMOUT_OVERRIDES: dict[str, str] = {
    "sg8s_ar0820c_5300_g2a_h120ya": "Camera Models/ParamOut/SG8S-AR0820C-5300-G2A-H120YA/H120YA-I07106537.txt",
    "sg8s_ar0820c_5300_g2a_h60sa": "Camera Models/ParamOut/SG8S-AR0820C-5300-G2A-H60SA/H60SA-I07106508.txt",
}

# Verified factory Mei omni-radtan calibrations converted via monotonic least-squares fit
# to standard ROS 2 / OpenCV equidistant fisheye (opencvFisheye, k4 >= 0.0005, min d(theta_d)/d(theta) >= 0.30).
# Original factory omni-radtan parameters and stereo R/T are preserved verbatim in YAML comments.
FACTORY_OMNI_CONVERTED_OVERRIDES: dict[str, dict] = {
    "s36a_left": {
        "source_label": "factory omni-radtan H120TA-D60-I11210150/paramOut.txt (CAM0, Left)",
        "width": 1920, "height": 1536,
        "fx": 984.338891, "fy": 984.841283, "cx": 957.321066, "cy": 782.390111,
        "distortion_model": "equidistant",
        "D": [-0.04559040, -0.01527243, -0.00042233, 0.00065677],
        "extra_comments": [
            "# conversion: omni-radtan -> OpenCV equidistant fisheye (fit RMS=0.475 px, P95=0.964 px, max_theta=83.7 deg)",
            "# raw factory omni-radtan (CAM0): xi=3.5571628866, fx=4484.5191823195, fy=4486.8603371724, cx=956.9436831958, cy=782.2393362072, k1=0.2810047756, k2=-4.4413673858, p1=0.0010477082, p2=0.0021658458 (calib RMS=0.1994 px)",
            "# raw factory stereo CAM0->CAM1: T=[-60.036830, -0.140108, 0.132035] mm, R=[0.99997968, -0.00637280, -0.00014573; 0.00637268, 0.99997936, -0.00081379; 0.00015091, 0.00081285, 0.99999966]",
            "# focal length: 2.953 mm (3.0 um pixel pitch, paraxial omni f/(1+xi)=2.952 mm)",
            "# projection type: equidistant",
        ],
    },
    "s36a_right": {
        "source_label": "factory omni-radtan H120TA-D60-I11210150/paramOut.txt (CAM1, Right)",
        "width": 1920, "height": 1536,
        "fx": 985.128698, "fy": 985.153372, "cx": 959.961196, "cy": 775.761130,
        "distortion_model": "equidistant",
        "D": [-0.04424372, -0.01720013, 0.00062030, 0.00050000],
        "extra_comments": [
            "# conversion: omni-radtan -> OpenCV equidistant fisheye (fit RMS=0.681 px, P95=1.371 px, max_theta=82.4 deg)",
            "# raw factory omni-radtan (CAM1): xi=3.5296745871, fx=4461.7432268262, fy=4461.7622490364, cx=959.4118045551, cy=775.9615220144, k1=0.2712117215, k2=-4.4418196858, p1=-0.0013952039, p2=0.0031304954 (calib RMS=0.2005 px)",
            "# raw factory stereo CAM0->CAM1: T=[-60.036830, -0.140108, 0.132035] mm, R=[0.99997968, -0.00637280, -0.00014573; 0.00637268, 0.99997936, -0.00081379; 0.00015091, 0.00081285, 0.99999966]",
            "# focal length: 2.955 mm (3.0 um pixel pitch, paraxial omni f/(1+xi)=2.955 mm)",
            "# projection type: equidistant",
        ],
    },
    "s56d_left": {
        "source_label": "factory omni-radtan s56d/paramOut.txt (CAM0, Left)",
        "width": 2560, "height": 1984,
        "fx": 1174.963967, "fy": 1174.502529, "cx": 1273.826062, "cy": 983.175719,
        "distortion_model": "equidistant",
        "D": [-0.07392773, 0.00565818, -0.00562034, 0.00106921],
        "extra_comments": [
            "# conversion: omni-radtan -> OpenCV equidistant fisheye (fit RMS=0.428 px, P95=0.915 px, max_theta=85.0 deg)",
            "# raw factory omni (CAM0): xi=3.5845058355, fx=5384.3956038842, fy=5382.3184846131, cx=1273.5178177724, cy=983.3887316573, k1=-0.2786126597, k2=1.8942574546, p1=-0.0010282007, p2=0.0011783313 (calib RMS=0.3768 px)",
            "# raw factory stereo CAM0->CAM1: T=[-59.946648, -0.001509, 0.202463] mm, R=[0.99999693, 0.00054330, 0.00241573; -0.00054773, 0.99999817, 0.00183280; -0.00241473, -0.00183412, 0.99999540]",
            "# focal length: 2.644 mm (2.25 um pixel pitch, paraxial omni f/(1+xi)=2.643 mm)",
            "# projection type: equidistant",
        ],
    },
    "s56d_right": {
        "source_label": "factory omni-radtan s56d/paramOut.txt (CAM1, Right)",
        "width": 2560, "height": 1984,
        "fx": 1174.019777, "fy": 1173.520162, "cx": 1275.560883, "cy": 984.674996,
        "distortion_model": "equidistant",
        "D": [-0.07397963, 0.00559408, -0.00562108, 0.00107347],
        "extra_comments": [
            "# conversion: omni-radtan -> OpenCV equidistant fisheye (fit RMS=0.524 px, P95=1.065 px, max_theta=85.0 deg)",
            "# raw factory omni (CAM1): xi=3.5887208455, fx=5384.9920186943, fy=5382.7204573087, cx=1275.1101984462, cy=984.7444081403, k1=-0.2772256649, k2=1.8438408279, p1=-0.0003349510, p2=0.0017270659 (calib RMS=0.3517 px)",
            "# raw factory stereo CAM0->CAM1: T=[-59.946648, -0.001509, 0.202463] mm, R=[0.99999693, 0.00054330, 0.00241573; -0.00054773, 0.99999817, 0.00183280; -0.00241473, -0.00183412, 0.99999540]",
            "# focal length: 2.642 mm (2.25 um pixel pitch, paraxial omni f/(1+xi)=2.640 mm)",
            "# projection type: equidistant",
        ],
    },
    "s56y_left": {
        "source_label": "factory omni-radtan H130TA-D60-I12160005/paramOut.txt (CAM0, Left)",
        "width": 2400, "height": 1800,
        "fx": 1179.537412, "fy": 1179.002698, "cx": 1198.896289, "cy": 899.519969,
        "distortion_model": "equidistant",
        "D": [-0.07746473, 0.00536687, -0.00460954, 0.00087587],
        "extra_comments": [
            "# conversion: omni-radtan -> OpenCV equidistant fisheye (fit RMS=0.204 px, P95=0.437 px, max_theta=79.7 deg)",
            "# raw factory omni (CAM0): xi=3.5556757067, fx=5372.5919073140, fy=5370.1407404879, cx=1198.7707126526, cy=899.6436426983, k1=-0.3929240150, k2=2.3463249485, p1=-0.0006974221, p2=0.0005496086 (calib RMS=0.2386 px)",
            "# raw factory stereo CAM0->CAM1: T=[-60.049135, -0.230417, -0.126825] mm, R=[0.99999558, -0.00143999, 0.00259935; 0.00144489, 0.99999718, -0.00188393; -0.00259663, 0.00188767, 0.99999485]",
            "# focal length: 2.654 mm (2.25 um pixel pitch, paraxial omni f/(1+xi)=2.653 mm)",
            "# projection type: equidistant",
        ],
    },
    "s56y_right": {
        "source_label": "factory omni-radtan H130TA-D60-I12160005/paramOut.txt (CAM1, Right)",
        "width": 2400, "height": 1800,
        "fx": 1179.666783, "fy": 1179.201717, "cx": 1199.175208, "cy": 899.888200,
        "distortion_model": "equidistant",
        "D": [-0.07710521, 0.00495683, -0.00452924, 0.00087478],
        "extra_comments": [
            "# conversion: omni-radtan -> OpenCV equidistant fisheye (fit RMS=0.231 px, P95=0.495 px, max_theta=79.7 deg)",
            "# raw factory omni (CAM1): xi=3.5695379805, fx=5389.5280466130, fy=5387.3881237434, cx=1199.0287871969, cy=900.0252547699, k1=-0.3807932739, k2=2.2343455630, p1=-0.0007755431, p2=0.0006431061 (calib RMS=0.2282 px)",
            "# raw factory stereo CAM0->CAM1: T=[-60.049135, -0.230417, -0.126825] mm, R=[0.99999558, -0.00143999, 0.00259935; 0.00144489, 0.99999718, -0.00188393; -0.00259663, 0.00188767, 0.99999485]",
            "# focal length: 2.654 mm (2.25 um pixel pitch, paraxial omni f/(1+xi)=2.654 mm)",
            "# projection type: equidistant",
        ],
    },
}


def build_camera_info_yaml(
    src_yaml_path: Path | None,
    dst_yaml_path: Path,
    camera_name: str,
    scale_factor: float,
    extra_notes: list[str],
    pixel_pitch_um: float = 3.0,
    repo_root: Path | None = None,
) -> None:
    """Convert source camera_info YAML (or factory calibration override) into standard ROS 2 format."""
    notes = list(extra_notes)
    comment_lines: list[str] = []

    if camera_name in FACTORY_OMNI_CONVERTED_OVERRIDES:
        ov = FACTORY_OMNI_CONVERTED_OVERRIDES[camera_name]
        width, height = ov["width"], ov["height"]
        fx, fy, cx, cy = ov["fx"], ov["fy"], ov["cx"], ov["cy"]
        dist_model = ov["distortion_model"]
        D = list(ov["D"])
        source_label = ov["source_label"]
        comment_lines.extend(ov["extra_comments"])
    else:
        assert src_yaml_path is not None
        raw_text = src_yaml_path.read_text()
        data = yaml.safe_load(raw_text)
        base_repo = repo_root if repo_root is not None else src_yaml_path.resolve().parents[2]
        if camera_name in FACTORY_PARAMOUT_OVERRIDES:
            param_txt = base_repo / FACTORY_PARAMOUT_OVERRIDES[camera_name]
            parsed = _parse_factory_paramout_txt(param_txt)
            width, height = parsed["width"], parsed["height"]
            fx, fy, cx, cy = parsed["fx"], parsed["fy"], parsed["cx"], parsed["cy"]
            dist_model = parsed["distortion_model"]
            D = parsed["D"]
            source_label = FACTORY_PARAMOUT_OVERRIDES[camera_name]
            notes.append("Restored authoritative 8-param pinhole calibration from factory ParamOut (legacy YAML mislabeled as equidistant)")
        else:
            width = int(data["image_width"])
            height = int(data["image_height"])
            K = [float(v) for v in data["camera_matrix"]["data"]]
            fx, _, cx, _, fy, cy, _, _, _ = K
            dist_model = str(data["distortion_model"])
            D = [float(v) for v in data["distortion_coefficients"]["data"]]
            source_label = src_yaml_path.name
            # Fix missing 'e-5' scientific exponent on legacy S56C fisheye k4 (2.249 / 8.594 -> 2.249e-5 / 8.594e-5)
            if camera_name in ("s56c_left", "s56c_right") and dist_model == "equidistant" and len(D) >= 4 and abs(D[3]) > 1.0:
                old_k4 = D[3]
                D[3] = old_k4 * 1e-5
                notes.append(f"Fixed legacy S56C k4 missing e-5 exponent ({old_k4:.6f} -> {D[3]:.9g}, matching s56c_camera_info_binding_notes.md)")

        # Compute authoritative physical EFL and projection type from K and official pixel pitch
        # (never copy corrupted legacy USD-export comments such as 50.000 mm / unknown / mislabeled fisheye)
        efl_mm = fx * pixel_pitch_um * 1e-3
        proj_label = "equidistant" if dist_model == "equidistant" else f"pinhole ({dist_model})"
        comment_lines.append(f"# focal length: {efl_mm:.3f} mm ({pixel_pitch_um:g} um pixel pitch)")
        comment_lines.append(f"# projection type: {proj_label}")

    lines = [
        f"# Standard ROS 2 camera_info for {camera_name}",
        f"# Source intrinsics from {source_label}",
    ]
    for n in notes:
        lines.append(f"# NOTE: {n}")
    lines += [
        f"image_width: {width}",
        f"image_height: {height}",
        f"camera_name: {camera_name}",
        "camera_matrix:",
        "  rows: 3",
        "  cols: 3",
        f"  data: [{fx:.6f}, 0.0, {cx:.6f},",
        f"         0.0, {fy:.6f}, {cy:.6f},",
        "         0.0, 0.0, 1.0]",
        f"distortion_model: {dist_model}",
        "distortion_coefficients:",
        "  rows: 1",
        f"  cols: {len(D)}",
        "  data: [" + ", ".join(f"{v:.9g}" for v in D) + "]",
        "rectification_matrix:",
        "  rows: 3",
        "  cols: 3",
        "  data: [1.0, 0.0, 0.0,",
        "         0.0, 1.0, 0.0,",
        "         0.0, 0.0, 1.0]",
        "projection_matrix:",
        "  rows: 3",
        "  cols: 4",
        f"  data: [{fx:.6f}, 0.0, {cx:.6f}, 0.0,",
        f"         0.0, {fy:.6f}, {cy:.6f}, 0.0,",
        "         0.0, 0.0, 1.0, 0.0]",
    ]
    lines += comment_lines
    dst_yaml_path.parent.mkdir(parents=True, exist_ok=True)
    dst_yaml_path.write_text("\n".join(lines) + "\n")


def render_mono_macro(spec: CameraModelSpec, mesh_info: dict, opt_poses: list[dict]) -> str:
    ext = mesh_info["bbox_extents"]
    ctr = mesh_info["bbox_center"]
    ixx, iyy, izz = box_inertia(spec.mass_kg, float(ext[0]), float(ext[1]), float(ext[2]))
    opt = opt_poses[0]
    ox, oy, oz = opt["xyz"]
    mesh_uri = f"package://{PKG_NAME}/meshes/{spec.model_id}.stl"
    extra = f"\n  Note      : {spec.extra_urdf_note}" if spec.extra_urdf_note else ""
    pupil_note = f"Entrance pupil set {fmt(spec.entrance_pupil_recess_m * 1000, prec=3)} mm recessed inside front lens vertex"

    return f"""<?xml version="1.0"?>
<!--
  Standard ROS 2 camera macro for {spec.model_id}
  {spec.description}

  TF Tree (2 joints, 2 links in macro; REP-103 / REP-105):
    parent -> ${{name}}_link (camera model center: +X fwd, +Y left, +Z up)
           -> ${{name}}_optical_frame (ROS optical frame: +X right, +Y down, +Z fwd)
  Optical   : {pupil_note}
  Scale note: {spec.scale_note}
  Mass note : {spec.mass_note}{extra}
-->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:macro name="{spec.slug}" params="name:={spec.slug} parent *origin">
    <!-- External robot/arm attachment joint -->
    <joint name="${{name}}_mount_joint" type="fixed">
      <xacro:insert_block name="origin"/>
      <parent link="${{parent}}"/>
      <child link="${{name}}_link"/>
    </joint>

    <link name="${{name}}_link">
      <visual>
        <origin xyz="0 0 0" rpy="0 0 0"/>
        <geometry>
          <mesh filename="{mesh_uri}"/>
        </geometry>
        <material name="${{name}}_dark_gray">
          <color rgba="0.2 0.2 0.22 1.0"/>
        </material>
      </visual>
      <collision>
        <origin xyz="{fmt(ctr[0])} {fmt(ctr[1])} {fmt(ctr[2])}" rpy="0 0 0"/>
        <geometry>
          <box size="{fmt(ext[0])} {fmt(ext[1])} {fmt(ext[2])}"/>
        </geometry>
      </collision>
      <inertial>
        <origin xyz="{fmt(ctr[0])} {fmt(ctr[1])} {fmt(ctr[2])}" rpy="0 0 0"/>
        <mass value="{fmt(spec.mass_kg)}"/>
        <inertia ixx="{ixx:.9g}" ixy="0" ixz="0" iyy="{iyy:.9g}" iyz="0" izz="{izz:.9g}"/>
      </inertial>
    </link>

    <!-- Lens optical frame -->
    <joint name="${{name}}_optical_joint" type="fixed">
      <origin xyz="{fmt(ox)} {fmt(oy)} {fmt(oz)}" rpy="${{-pi/2}} 0 ${{-pi/2}}"/>
      <parent link="${{name}}_link"/>
      <child link="${{name}}_optical_frame"/>
    </joint>

    <link name="${{name}}_optical_frame"/>
  </xacro:macro>
</robot>
"""


def render_mono_standalone_urdf(spec: CameraModelSpec, mesh_info: dict, opt_poses: list[dict]) -> str:
    ext = mesh_info["bbox_extents"]
    ctr = mesh_info["bbox_center"]
    ixx, iyy, izz = box_inertia(spec.mass_kg, float(ext[0]), float(ext[1]), float(ext[2]))
    opt = opt_poses[0]
    ox, oy, oz = opt["xyz"]
    mesh_uri = f"package://{PKG_NAME}/meshes/{spec.model_id}.stl"
    neg_half_pi = fmt(-HALF_PI, prec=9)
    extra = f"\n  Note      : {spec.extra_urdf_note}" if spec.extra_urdf_note else ""
    pupil_note = f"Entrance pupil set {fmt(spec.entrance_pupil_recess_m * 1000, prec=3)} mm recessed inside front lens vertex"

    return f"""<?xml version="1.0"?>
<!--
  Standalone ROS 2 URDF for {spec.model_id}
  {spec.description}

  TF Tree (standalone: 1 joint, 2 links; use *_macro.xacro for 2 joints + 2 links on robot):
    {spec.slug}_link (camera model center: +X fwd, +Y left, +Z up)
      -> {spec.slug}_optical_frame (ROS optical frame: +X right, +Y down, +Z fwd)
  Optical   : {pupil_note}
  Scale note: {spec.scale_note}
  Mass note : {spec.mass_note}{extra}
-->
<robot name="{spec.slug}">
  <material name="sensing_camera_dark_gray">
    <color rgba="0.2 0.2 0.22 1.0"/>
  </material>

  <link name="{spec.slug}_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="{mesh_uri}"/>
      </geometry>
      <material name="sensing_camera_dark_gray"/>
    </visual>
    <collision>
      <origin xyz="{fmt(ctr[0])} {fmt(ctr[1])} {fmt(ctr[2])}" rpy="0 0 0"/>
      <geometry>
        <box size="{fmt(ext[0])} {fmt(ext[1])} {fmt(ext[2])}"/>
      </geometry>
    </collision>
    <inertial>
      <origin xyz="{fmt(ctr[0])} {fmt(ctr[1])} {fmt(ctr[2])}" rpy="0 0 0"/>
      <mass value="{fmt(spec.mass_kg)}"/>
      <inertia ixx="{ixx:.9g}" ixy="0" ixz="0" iyy="{iyy:.9g}" iyz="0" izz="{izz:.9g}"/>
    </inertial>
  </link>

  <!-- Lens optical frame -->
  <joint name="{spec.slug}_optical_joint" type="fixed">
    <origin xyz="{fmt(ox)} {fmt(oy)} {fmt(oz)}" rpy="{neg_half_pi} 0 {neg_half_pi}"/>
    <parent link="{spec.slug}_link"/>
    <child link="{spec.slug}_optical_frame"/>
  </joint>

  <link name="{spec.slug}_optical_frame"/>
</robot>
"""


def render_stereo_macro(spec: CameraModelSpec, mesh_info: dict, opt_poses: list[dict]) -> str:
    ext = mesh_info["bbox_extents"]
    ctr = mesh_info["bbox_center"]
    ixx, iyy, izz = box_inertia(spec.mass_kg, float(ext[0]), float(ext[1]), float(ext[2]))
    left = opt_poses[0]
    right = opt_poses[1]
    baseline = float(left["xyz"][1] - right["xyz"][1])
    cam_x = float(0.5 * (left["xyz"][0] + right["xyz"][0]))
    cam_z = float(0.5 * (left["xyz"][2] + right["xyz"][2]))
    mesh_uri = f"package://{PKG_NAME}/meshes/{spec.model_id}.stl"
    extra = f"\n  Note         : {spec.extra_urdf_note}" if spec.extra_urdf_note else ""
    pupil_note = f"Entrance pupil set {fmt(spec.entrance_pupil_recess_m * 1000, prec=3)} mm recessed inside front lens vertex"

    return f"""<?xml version="1.0"?>
<!--
  Standard ROS 2 stereo camera macro for {spec.model_id}
  {spec.description}

  TF Tree (3 joints, 3 links in macro; REP-103 / REP-105):
    parent -> ${{name}}_link (camera model center: +X fwd, +Y left, +Z up)
               |- ${{name}}_left_optical_frame  (left ROS optical frame: +X right, +Y down, +Z fwd)
               |- ${{name}}_right_optical_frame (right ROS optical frame: +X right, +Y down, +Z fwd)
  Optical      : {pupil_note}
  Scale note   : {spec.scale_note}
  Baseline note: {spec.calibrated_baseline_note}
  Mass note    : {spec.mass_note}{extra}
-->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:macro name="{spec.slug}" params="name:={spec.slug} parent baseline:={fmt(baseline)} *origin">
    <!-- External robot/arm attachment joint -->
    <joint name="${{name}}_mount_joint" type="fixed">
      <xacro:insert_block name="origin"/>
      <parent link="${{parent}}"/>
      <child link="${{name}}_link"/>
    </joint>

    <link name="${{name}}_link">
      <visual>
        <origin xyz="0 0 0" rpy="0 0 0"/>
        <geometry>
          <mesh filename="{mesh_uri}"/>
        </geometry>
        <material name="${{name}}_dark_gray">
          <color rgba="0.2 0.2 0.22 1.0"/>
        </material>
      </visual>
      <collision>
        <origin xyz="{fmt(ctr[0])} {fmt(ctr[1])} {fmt(ctr[2])}" rpy="0 0 0"/>
        <geometry>
          <box size="{fmt(ext[0])} {fmt(ext[1])} {fmt(ext[2])}"/>
        </geometry>
      </collision>
      <inertial>
        <origin xyz="{fmt(ctr[0])} {fmt(ctr[1])} {fmt(ctr[2])}" rpy="0 0 0"/>
        <mass value="{fmt(spec.mass_kg)}"/>
        <inertia ixx="{ixx:.9g}" ixy="0" ixz="0" iyy="{iyy:.9g}" iyz="0" izz="{izz:.9g}"/>
      </inertial>
    </link>

    <!-- Left Lens Optical Frame -->
    <joint name="${{name}}_left_optical_joint" type="fixed">
      <origin xyz="{fmt(cam_x)} ${{baseline/2.0}} {fmt(cam_z)}" rpy="${{-pi/2}} 0 ${{-pi/2}}"/>
      <parent link="${{name}}_link"/>
      <child link="${{name}}_left_optical_frame"/>
    </joint>

    <link name="${{name}}_left_optical_frame"/>

    <!-- Right Lens Optical Frame -->
    <joint name="${{name}}_right_optical_joint" type="fixed">
      <origin xyz="{fmt(cam_x)} ${{-baseline/2.0}} {fmt(cam_z)}" rpy="${{-pi/2}} 0 ${{-pi/2}}"/>
      <parent link="${{name}}_link"/>
      <child link="${{name}}_right_optical_frame"/>
    </joint>

    <link name="${{name}}_right_optical_frame"/>
  </xacro:macro>
</robot>
"""


def render_stereo_standalone_urdf(spec: CameraModelSpec, mesh_info: dict, opt_poses: list[dict]) -> str:
    ext = mesh_info["bbox_extents"]
    ctr = mesh_info["bbox_center"]
    ixx, iyy, izz = box_inertia(spec.mass_kg, float(ext[0]), float(ext[1]), float(ext[2]))
    left = opt_poses[0]
    right = opt_poses[1]
    lx, ly, lz = left["xyz"]
    rx, ry, rz = right["xyz"]
    mesh_uri = f"package://{PKG_NAME}/meshes/{spec.model_id}.stl"
    neg_half_pi = fmt(-HALF_PI, prec=9)
    extra = f"\n  Note         : {spec.extra_urdf_note}" if spec.extra_urdf_note else ""
    pupil_note = f"Entrance pupil set {fmt(spec.entrance_pupil_recess_m * 1000, prec=3)} mm recessed inside front lens vertex"

    return f"""<?xml version="1.0"?>
<!--
  Standalone ROS 2 URDF for {spec.model_id}
  {spec.description}

  TF Tree (standalone: 2 joints, 3 links; use *_macro.xacro for 3 joints + 3 links on robot):
    {spec.slug}_link (camera model center: +X fwd, +Y left, +Z up)
      |- {spec.slug}_left_optical_frame  (left ROS optical frame: +X right, +Y down, +Z fwd)
      |- {spec.slug}_right_optical_frame (right ROS optical frame: +X right, +Y down, +Z fwd)
  Optical      : {pupil_note}
  Scale note   : {spec.scale_note}
  Baseline note: {spec.calibrated_baseline_note}
  Mass note    : {spec.mass_note}{extra}
-->
<robot name="{spec.slug}">
  <material name="sensing_camera_dark_gray">
    <color rgba="0.2 0.2 0.22 1.0"/>
  </material>

  <link name="{spec.slug}_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="{mesh_uri}"/>
      </geometry>
      <material name="sensing_camera_dark_gray"/>
    </visual>
    <collision>
      <origin xyz="{fmt(ctr[0])} {fmt(ctr[1])} {fmt(ctr[2])}" rpy="0 0 0"/>
      <geometry>
        <box size="{fmt(ext[0])} {fmt(ext[1])} {fmt(ext[2])}"/>
      </geometry>
    </collision>
    <inertial>
      <origin xyz="{fmt(ctr[0])} {fmt(ctr[1])} {fmt(ctr[2])}" rpy="0 0 0"/>
      <mass value="{fmt(spec.mass_kg)}"/>
      <inertia ixx="{ixx:.9g}" ixy="0" ixz="0" iyy="{iyy:.9g}" iyz="0" izz="{izz:.9g}"/>
    </inertial>
  </link>

  <!-- Left Lens Optical Frame -->
  <joint name="{spec.slug}_left_optical_joint" type="fixed">
    <origin xyz="{fmt(lx)} {fmt(ly)} {fmt(lz)}" rpy="{neg_half_pi} 0 {neg_half_pi}"/>
    <parent link="{spec.slug}_link"/>
    <child link="{spec.slug}_left_optical_frame"/>
  </joint>

  <link name="{spec.slug}_left_optical_frame"/>

  <!-- Right Lens Optical Frame -->
  <joint name="{spec.slug}_right_optical_joint" type="fixed">
    <origin xyz="{fmt(rx)} {fmt(ry)} {fmt(rz)}" rpy="{neg_half_pi} 0 {neg_half_pi}"/>
    <parent link="{spec.slug}_link"/>
    <child link="{spec.slug}_right_optical_frame"/>
  </joint>

  <link name="{spec.slug}_right_optical_frame"/>
</robot>
"""


def render_top_level_xacro(spec: CameraModelSpec) -> str:
    baseline_arg = ""
    baseline_pass = ""
    if spec.is_stereo and spec.nominal_baseline_m is not None:
        baseline_arg = f'\n  <xacro:arg name="baseline" default="{fmt(spec.nominal_baseline_m)}"/>'
        baseline_pass = ' baseline="$(arg baseline)"'

    return f"""<?xml version="1.0"?>
<!-- Standalone xacro entry for {spec.model_id} (use with robot_state_publisher / RViz) -->
<robot name="{spec.slug}" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:arg name="name" default="{spec.slug}"/>
  <xacro:arg name="parent" default="base_link"/>{baseline_arg}

  <xacro:include filename="$(find {PKG_NAME})/urdf/{spec.slug}_macro.xacro"/>

  <link name="$(arg parent)"/>

  <xacro:{spec.slug} name="$(arg name)" parent="$(arg parent)"{baseline_pass}>
    <origin xyz="0 0 0" rpy="0 0 0"/>
  </xacro:{spec.slug}>
</robot>
"""


def build_model(repo_root: Path, pkg_root: Path, spec: CameraModelSpec) -> dict:
    src_dir = repo_root / spec.source_dir
    src_urdf = src_dir / spec.source_urdf

    poses, _, mesh_links = parse_source_urdf_fk(src_urdf)
    T_raw_body = compute_body_frame(spec, poses, mesh_links)
    merged_tris, mesh_info = merge_exterior_meshes(spec, poses, mesh_links, T_raw_body)
    opt_poses = compute_optical_poses_in_body(spec, poses, T_raw_body, mesh_info)

    # 1. Write merged exterior STL
    stl_out = pkg_root / "meshes" / f"{spec.model_id}.stl"
    write_binary_stl(
        stl_out,
        merged_tris,
        header_text=f"{spec.model_id} merged exterior mesh (meters, REP-103)",
    )

    # 2. Write xacro macro, top-level xacro, and standalone URDF
    urdf_dir = pkg_root / "urdf"
    urdf_dir.mkdir(parents=True, exist_ok=True)
    if spec.is_stereo:
        macro_xml = render_stereo_macro(spec, mesh_info, opt_poses)
        standalone_xml = render_stereo_standalone_urdf(spec, mesh_info, opt_poses)
    else:
        macro_xml = render_mono_macro(spec, mesh_info, opt_poses)
        standalone_xml = render_mono_standalone_urdf(spec, mesh_info, opt_poses)

    (urdf_dir / f"{spec.slug}_macro.xacro").write_text(macro_xml)
    (urdf_dir / f"{spec.slug}.urdf.xacro").write_text(render_top_level_xacro(spec))
    (urdf_dir / f"{spec.slug}.urdf").write_text(standalone_xml)

    # 3. Write complete ROS 2 camera_info YAML(s) if available
    yaml_outputs = []
    for opt_entry in opt_poses:
        opt = opt_entry["spec"]
        cam_name = f"{spec.slug}{opt.yaml_out_suffix}"
        if opt.source_yaml is None and cam_name not in FACTORY_OMNI_CONVERTED_OVERRIDES:
            continue
        if cam_name in FACTORY_OMNI_CONVERTED_OVERRIDES:
            src_yaml = None
        else:
            src_yaml = src_dir / opt.source_yaml
            if not src_yaml.is_file():
                continue
        dst_yaml = pkg_root / "config" / f"{cam_name}_camera_info.yaml"
        notes = []
        if opt.note:
            notes.append(opt.note)
        build_camera_info_yaml(
            src_yaml,
            dst_yaml,
            cam_name,
            spec.scale_factor,
            notes,
            pixel_pitch_um=spec.pixel_pitch_um,
            repo_root=repo_root,
        )
        yaml_outputs.append(dst_yaml)

    return {
        "model_id": spec.model_id,
        "slug": spec.slug,
        "stl": stl_out,
        "mesh_info": mesh_info,
        "opt_poses": opt_poses,
        "yamls": yaml_outputs,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "models",
        nargs="*",
        default=list(ALL_MODELS.keys()),
        help="Models to build (default: all 17 Sensing models)",
    )
    ap.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parents[2],
        help="Repository root containing urdf/",
    )
    ap.add_argument(
        "--pkg-root",
        type=Path,
        default=Path(__file__).resolve().parents[1],
        help="Output ROS 2 package root",
    )
    args = ap.parse_args()

    for model_key in args.models:
        if model_key not in ALL_MODELS:
            raise SystemExit(f"Unknown model: {model_key}. Available: {', '.join(ALL_MODELS)}")
        res = build_model(args.repo_root, args.pkg_root, ALL_MODELS[model_key])
        mi = res["mesh_info"]
        ext_mm = mi["bbox_extents"] * 1000.0
        opt_str = ", ".join(
            f"{(op['spec'].suffix or 'mono')}=({op['xyz'][0]*1000:.1f},{op['xyz'][1]*1000:.1f},{op['xyz'][2]*1000:.1f})mm"
            for op in res["opt_poses"]
        )
        print(
            f"[OK] {res['model_id']:30s} tris={mi['n_tris']:6d} "
            f"size=({ext_mm[0]:5.1f}x{ext_mm[1]:5.1f}x{ext_mm[2]:5.1f})mm "
            f"yamls={len(res['yamls'])} opt=[{opt_str}]"
        )
    print(f"\nBuilt {len(args.models)}/{len(ALL_MODELS)} camera models successfully.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
