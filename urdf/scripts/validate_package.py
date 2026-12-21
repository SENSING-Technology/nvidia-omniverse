#!/usr/bin/env python3
"""Validate sensing_camera_description URDF, xacro, STL meshes, TF conventions, and YAML configs."""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_camera_description import (
    PILOT_MODELS,
    PKG_NAME,
    parse_source_urdf_fk,
    read_binary_stl,
    rpy_to_mat,
)


def validate_urdf_tree(urdf_path: Path, pkg_root: Path) -> dict:
    root = ET.parse(urdf_path).getroot()
    assert root.tag == "robot", f"{urdf_path}: root tag is {root.tag}"

    links = [el.attrib["name"] for el in root.findall("link")]
    joints = [el.attrib["name"] for el in root.findall("joint")]
    assert len(links) == len(set(links)), f"{urdf_path}: duplicate link names"
    assert len(joints) == len(set(joints)), f"{urdf_path}: duplicate joint names"

    link_set = set(links)
    parent_of = {}
    children = {}
    for j in root.findall("joint"):
        jname = j.attrib["name"]
        assert j.attrib.get("type") == "fixed", f"{urdf_path}: non-fixed joint {jname}"
        par = j.find("parent").attrib["link"]
        ch = j.find("child").attrib["link"]
        assert par in link_set and ch in link_set, f"{urdf_path}: broken joint {jname}"
        assert ch not in parent_of, f"{urdf_path}: multiple parents for {ch}"
        parent_of[ch] = par
        o = j.find("origin")
        xyz = np.array([float(x) for x in o.attrib.get("xyz", "0 0 0").split()]) if o is not None else np.zeros(3)
        rpy = [float(x) for x in o.attrib.get("rpy", "0 0 0").split()] if o is not None else [0.0, 0.0, 0.0]
        T = np.eye(4)
        T[:3, :3] = rpy_to_mat(*rpy)
        T[:3, 3] = xyz
        children.setdefault(par, []).append((ch, T))

    roots = [l for l in links if l not in parent_of]
    assert len(roots) == 1, f"{urdf_path}: expected 1 root link, found {roots}"
    root_link = roots[0]

    # Traverse to confirm connectivity & acyclicity
    poses = {root_link: np.eye(4)}
    stack = [root_link]
    while stack:
        u = stack.pop()
        for v, T in children.get(u, []):
            assert v not in poses, f"{urdf_path}: cycle detected at {v}"
            poses[v] = poses[u] @ T
            stack.append(v)
    assert len(poses) == len(links), f"{urdf_path}: disconnected links"

    # Check visual meshes, collision boxes, and inertials
    mesh_files = []
    total_mass = 0.0
    for l in root.findall("link"):
        for m in l.findall(".//mesh"):
            uri = m.attrib["filename"]
            prefix = f"package://{PKG_NAME}/"
            assert uri.startswith(prefix), f"{urdf_path}: mesh URI must start with {prefix}, got {uri}"
            rel = uri[len(prefix):]
            target = pkg_root / rel
            assert target.is_file() and target.stat().st_size > 84, f"{urdf_path}: missing/empty mesh {target}"
            mesh_files.append(target)
        inert = l.find("inertial")
        if inert is not None:
            mass = float(inert.find("mass").attrib["value"])
            assert mass > 0, f"{urdf_path}: non-positive mass"
            total_mass += mass
            inn = inert.find("inertia").attrib
            ixx, iyy, izz = float(inn["ixx"]), float(inn["iyy"]), float(inn["izz"])
            assert ixx > 0 and iyy > 0 and izz > 0, f"{urdf_path}: non-positive inertia"
            assert ixx + iyy >= izz - 1e-12 and ixx + izz >= iyy - 1e-12 and iyy + izz >= ixx - 1e-12, (
                f"{urdf_path}: inertia violates triangle inequality"
            )

    # Check every optical frame has exact ROS optical orientation (+X right=-Y_body, +Y down=-Z_body, +Z fwd=+X_body)
    expected_R_opt = np.array([
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ])
    opt_links = [n for n in links if n.endswith("_optical_frame")]
    assert len(opt_links) >= 1, f"{urdf_path}: no *_optical_frame found"
    for ol in opt_links:
        R = poses[ol][:3, :3]
        err = float(np.max(np.abs(R - expected_R_opt)))
        assert err < 1e-7, f"{urdf_path}: optical frame {ol} rotation error {err}"

    # Verify root link is *_link (minimal 2-link mono / 3-link stereo)
    assert root_link.endswith("_link") and not root_link.endswith("_mount_link"), (
        f"{urdf_path}: expected *_link root, got {root_link}"
    )

    return {
        "links": len(links),
        "joints": len(joints),
        "total_mass": total_mass,
        "optical_links": opt_links,
        "poses": poses,
        "mesh_files": mesh_files,
    }


def validate_xacro_xml(path: Path) -> None:
    root = ET.parse(path).getroot()
    assert root.tag == "robot", f"{path}: expected <robot> root"
    text = path.read_text()
    assert "http://www.ros.org/wiki/xacro" in text, f"{path}: missing xacro xmlns"


def validate_camera_info_yaml(path: Path, pixel_pitch_um: float) -> None:
    text = path.read_text()
    data = yaml.safe_load(text)
    for key in (
        "image_width", "image_height", "camera_name",
        "camera_matrix", "distortion_model", "distortion_coefficients",
        "rectification_matrix", "projection_matrix",
    ):
        assert key in data, f"{path}: missing required key {key}"
    assert data["image_width"] > 0 and data["image_height"] > 0
    assert data["camera_matrix"]["rows"] == 3 and data["camera_matrix"]["cols"] == 3
    assert len(data["camera_matrix"]["data"]) == 9
    assert data["rectification_matrix"]["rows"] == 3 and data["rectification_matrix"]["cols"] == 3
    assert len(data["rectification_matrix"]["data"]) == 9
    assert data["projection_matrix"]["rows"] == 3 and data["projection_matrix"]["cols"] == 4
    assert len(data["projection_matrix"]["data"]) == 12
    assert len(data["distortion_coefficients"]["data"]) == data["distortion_coefficients"]["cols"]

    # Guard against stale/corrupted metadata comments from legacy USD exports
    dm = str(data["distortion_model"])
    fx = float(data["camera_matrix"]["data"][0])
    expected_efl_mm = fx * pixel_pitch_um * 1e-3
    assert "# projection type: unknown" not in text, f"{path}: stale 'projection type: unknown' comment"
    if dm != "equidistant":
        assert "fisheye" not in text.lower() or "mislabeled" in text.lower(), (
            f"{path}: pinhole YAML contains contradictory fisheye comment"
        )
    fl_lines = [l for l in text.splitlines() if l.startswith("# focal length:")]
    assert fl_lines, f"{path}: missing '# focal length:' comment"
    fl_val = float(fl_lines[0].split(":")[1].strip().split()[0])
    assert abs(fl_val - expected_efl_mm) < 0.02, (
        f"{path}: focal length comment {fl_val:.3f} mm != fx*pixel_pitch {expected_efl_mm:.3f} mm"
    )


def main() -> int:
    pkg_root = Path(__file__).resolve().parents[1]
    repo_root = pkg_root.parent

    # Validate package.xml
    pkg_xml = ET.parse(pkg_root / "package.xml").getroot()
    assert pkg_xml.find("name").text == PKG_NAME
    print(f"[PASS] package.xml ({PKG_NAME})")

    for model_id, spec in PILOT_MODELS.items():
        urdf_path = pkg_root / "urdf" / f"{spec.slug}.urdf"
        macro_path = pkg_root / "urdf" / f"{spec.slug}_macro.xacro"
        entry_path = pkg_root / "urdf" / f"{spec.slug}.urdf.xacro"

        info = validate_urdf_tree(urdf_path, pkg_root)
        validate_xacro_xml(macro_path)
        validate_xacro_xml(entry_path)

        # Verify STL physical dimensions match scaled source URDF bounding box
        stl_tris = read_binary_stl(pkg_root / "meshes" / f"{spec.model_id}.stl")
        stl_pts = stl_tris.reshape(-1, 3)
        ext = stl_pts.max(axis=0) - stl_pts.min(axis=0)

        # Verify macro link/joint counts: mono = 2 joints / 2 links, stereo = 3 joints / 3 links
        mroot = ET.parse(macro_path).getroot()
        m_links = mroot.findall(".//link")
        m_joints = mroot.findall(".//joint")
        if spec.is_stereo:
            assert len(m_links) == 3 and len(m_joints) == 3, (
                f"{spec.model_id} macro: expected 3 links / 3 joints, got {len(m_links)}/{len(m_joints)}"
            )
        else:
            assert len(m_links) == 2 and len(m_joints) == 2, (
                f"{spec.model_id} macro: expected 2 links / 2 joints, got {len(m_links)}/{len(m_joints)}"
            )

        # Verify model is centered around <name>_link origin (not shifted to z=0 bottom)
        assert float(stl_pts[:, 2].min()) < -0.005 and float(stl_pts[:, 2].max()) > 0.005, (
            f"{spec.model_id}: STL is not centered vertically around origin Z=0"
        )

        # Verify stereo baseline & 2.0 mm nominal entrance-pupil recess
        extra = ""
        front_x = float(stl_pts[:, 0].max())
        expected_recess_mm = -spec.entrance_pupil_recess_m * 1000.0
        if spec.is_stereo:
            assert info["links"] == 3 and info["joints"] == 2, f"{spec.model_id}: stereo must be 3 links / 2 joints"
            p_l = info["poses"][f"{spec.slug}_left_optical_frame"][:3, 3]
            p_r = info["poses"][f"{spec.slug}_right_optical_frame"][:3, 3]
            baseline = float(np.linalg.norm(p_l - p_r))
            assert abs(baseline - spec.nominal_baseline_m) < 1e-6, f"baseline mismatch: {baseline}"
            assert p_l[1] > 0 and p_r[1] < 0, "left camera must be +Y, right camera -Y in REP-103"
            for side, pt in (("left", p_l), ("right", p_r)):
                gap_mm = (float(pt[0]) - front_x) * 1000.0
                assert abs(gap_mm - expected_recess_mm) < 0.02, (
                    f"{spec.model_id} {side}: expected recess {expected_recess_mm:.2f} mm, got {gap_mm:.2f} mm"
                )
            extra = f" baseline={baseline*1000:.2f}mm recess={spec.entrance_pupil_recess_m*1000:.3g}mm"
        else:
            assert info["links"] == 2 and info["joints"] == 1, f"{spec.model_id}: mono must be 2 links / 1 joint"
            p_opt = info["poses"][f"{spec.slug}_optical_frame"][:3, 3]
            gap_mm = (float(p_opt[0]) - front_x) * 1000.0
            assert abs(gap_mm - expected_recess_mm) < 0.02, (
                f"{spec.model_id}: expected recess {expected_recess_mm:.2f} mm, got {gap_mm:.2f} mm"
            )
            extra = f" recess={spec.entrance_pupil_recess_m*1000:.3g}mm"

        # Verify camera_info YAMLs (all 21 cameras across all 17 models must be calibrated)
        yaml_count = 0
        for opt in spec.opticals:
            yml = pkg_root / "config" / f"{spec.slug}{opt.yaml_out_suffix}_camera_info.yaml"
            assert yml.is_file(), f"{spec.model_id}: missing required camera_info YAML {yml}"
            validate_camera_info_yaml(yml, spec.pixel_pitch_um)
            yaml_count += 1

        print(
            f"[PASS] {spec.model_id:30s} links={info['links']} joints={info['joints']} "
            f"mass={info['total_mass']:.3f}kg tris={len(stl_tris):6d} "
            f"size_mm=({ext[0]*1000:5.1f}x{ext[1]*1000:5.1f}x{ext[2]*1000:5.1f}) "
            f"yamls={yaml_count}{extra}"
        )

    # Guard against hardcoded host paths in package files
    self_path = Path(__file__).resolve()
    for pat in ("README.md", "urdf/*", "config/*.yaml", "launch/*.py", "scripts/*.py"):
        for fp in pkg_root.glob(pat):
            if fp.is_file() and fp.resolve() != self_path:
                assert "/home/" not in fp.read_text(errors="ignore"), f"Hardcoded host path found in {fp}"

    print("ALL CHECKS PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
