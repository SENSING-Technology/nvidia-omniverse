#!/usr/bin/env python3
"""Render multi-view 3D verification proof images directly from the generated URDF + STL files.

Draws:
  - Shaded 3D triangles from the actual binary STL (vectorized Z-buffer rasterizer)
  - Simplified <collision> box wireframe (cyan dashed/solid lines)
  - REP-103 body frame axes (X=Red forward, Y=Green left, Z=Blue up)
  - ROS optical frame axes (X=Red right, Y=Green down, Z=Blue forward)
  - Side-by-side scale comparison (Legacy 10x URDF vs New Standard URDF on same meter grid)
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_camera_description import (
    PILOT_MODELS,
    PKG_NAME,
    parse_source_urdf_fk,
    read_binary_stl,
    rpy_to_mat,
)


def load_font(size: int):
    for p in (
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ):
        if Path(p).is_file():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def load_urdf_scene(urdf_path: Path, pkg_root: Path):
    """Parse standalone URDF into link poses, meshes, collision boxes, and optical frames."""
    root = ET.parse(urdf_path).getroot()
    children = {}
    parent_of = {}
    links = [el.attrib["name"] for el in root.findall("link")]
    for j in root.findall("joint"):
        par = j.find("parent").attrib["link"]
        ch = j.find("child").attrib["link"]
        o = j.find("origin")
        xyz = np.array([float(x) for x in o.attrib.get("xyz", "0 0 0").split()]) if o is not None else np.zeros(3)
        rpy = [float(x) for x in o.attrib.get("rpy", "0 0 0").split()] if o is not None else [0.0, 0.0, 0.0]
        T = np.eye(4)
        T[:3, :3] = rpy_to_mat(*rpy)
        T[:3, 3] = xyz
        children.setdefault(par, []).append((ch, T))
        parent_of[ch] = par

    root_link = [l for l in links if l not in parent_of][0]
    poses = {root_link: np.eye(4)}
    stack = [root_link]
    while stack:
        u = stack.pop()
        for v, T in children.get(u, []):
            poses[v] = poses[u] @ T
            stack.append(v)

    tris_list = []
    boxes = []
    for l in root.findall("link"):
        name = l.attrib["name"]
        T = poses[name]
        vis = l.find("visual/geometry/mesh")
        if vis is not None:
            uri = vis.attrib["filename"]
            prefix = f"package://{PKG_NAME}/"
            stl_path = pkg_root / uri[len(prefix):] if uri.startswith(prefix) else urdf_path.parent / uri
            tris = read_binary_stl(stl_path)
            flat = tris.reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]
            tris_list.append(flat.reshape(-1, 3, 3))
        col = l.find("collision")
        if col is not None and col.find("geometry/box") is not None:
            sz = np.array([float(x) for x in col.find("geometry/box").attrib["size"].split()])
            co = col.find("origin")
            cxyz = np.array([float(x) for x in co.attrib.get("xyz", "0 0 0").split()]) if co is not None else np.zeros(3)
            boxes.append((T[:3, 3] + T[:3, :3] @ cxyz, T[:3, :3], sz))

    all_tris = np.concatenate(tris_list, axis=0)
    return root_link, poses, all_tris, boxes


def make_camera_view(azim_deg: float, elev_deg: float) -> np.ndarray:
    """Return 3x3 world-to-camera matrix (cam +X right, +Y up, +Z toward viewer)."""
    az = math.radians(azim_deg)
    el = math.radians(elev_deg)
    # Viewer direction from origin
    fwd = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    up_ref = np.array([0.0, 0.0, 1.0])
    if abs(np.dot(fwd, up_ref)) > 0.999:
        up_ref = np.array([0.0, 1.0, 0.0])
    right = np.cross(up_ref, fwd)
    right /= np.linalg.norm(right)
    up = np.cross(fwd, right)
    return np.vstack([right, up, fwd])


def rasterize_view(
    tris: np.ndarray,
    boxes: list,
    frames: list[tuple[str, np.ndarray, float]],
    azim: float,
    elev: float,
    width: int = 560,
    height: int = 440,
    title: str = "",
    scale_override: float | None = None,
    center_override: np.ndarray | None = None,
    base_color: tuple[int, int, int] = (70, 78, 92),
) -> Image.Image:
    R_cam = make_camera_view(azim, elev)
    pts_all = tris.reshape(-1, 3)
    center = center_override if center_override is not None else 0.5 * (pts_all.min(axis=0) + pts_all.max(axis=0))

    # Transform triangles to camera coordinates
    t_rel = tris - center[None, None, :]
    t_cam = np.einsum("nij,kj->nik", t_rel, R_cam)

    # Fit orthographic projection
    if scale_override is None:
        all_xy = [t_cam[:, :, :2].reshape(-1, 2)]
        for _, T, axis_len in frames:
            p0 = (T[:3, 3] - center) @ R_cam.T
            all_xy.append(p0[:2].reshape(1, 2))
            for k in range(3):
                p1 = (T[:3, 3] + T[:3, k] * axis_len - center) @ R_cam.T
                all_xy.append(p1[:2].reshape(1, 2))
        xy_cat = np.vstack(all_xy)
        span_x = max(float(xy_cat[:, 0].max() - xy_cat[:, 0].min()), 1e-6)
        span_y = max(float(xy_cat[:, 1].max() - xy_cat[:, 1].min()), 1e-6)
        px_per_m = min((width - 90) / span_x, (height - 110) / span_y)
        cx_cam = 0.5 * (xy_cat[:, 0].max() + xy_cat[:, 0].min())
        cy_cam = 0.5 * (xy_cat[:, 1].max() + xy_cat[:, 1].min())
    else:
        px_per_m = scale_override
        cx_cam, cy_cam = 0.0, 0.0

    def project(p_world: np.ndarray) -> tuple[float, float]:
        p = (p_world - center) @ R_cam.T
        u = width * 0.5 + (p[0] - cx_cam) * px_per_m
        v = height * 0.52 - (p[1] - cy_cam) * px_per_m
        return (float(u), float(v))

    # Compute face normals and lighting
    e1 = t_cam[:, 1] - t_cam[:, 0]
    e2 = t_cam[:, 2] - t_cam[:, 0]
    normals = np.cross(e1, e2)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, norms, out=np.zeros_like(normals), where=norms > 1e-15)
    # Two-sided Lambert shading + rim
    light1 = np.array([0.35, 0.55, 0.75]); light1 /= np.linalg.norm(light1)
    light2 = np.array([-0.5, -0.2, 0.8]); light2 /= np.linalg.norm(light2)
    diff1 = np.abs(normals @ light1)
    diff2 = np.abs(normals @ light2)
    intensity = np.clip(0.28 + 0.62 * diff1 + 0.25 * diff2, 0.18, 1.15)

    # Painter's algorithm (sort by centroid depth z_cam ascending -> back to front)
    z_order = np.argsort(t_cam[:, :, 2].mean(axis=1))
    u_all = width * 0.5 + (t_cam[:, :, 0] - cx_cam) * px_per_m
    v_all = height * 0.52 - (t_cam[:, :, 1] - cy_cam) * px_per_m

    img = Image.new("RGB", (width, height), (248, 250, 252))
    draw = ImageDraw.Draw(img)

    # Light background grid
    for gx in range(40, width, 40):
        draw.line([(gx, 36), (gx, height - 24)], fill=(235, 240, 245), width=1)
    for gy in range(40, height - 24, 40):
        draw.line([(10, gy), (width - 10, gy)], fill=(235, 240, 245), width=1)

    br, bg, bb = base_color
    for idx in z_order:
        u0, u1, u2 = u_all[idx]
        v0, v1, v2 = v_all[idx]
        # Skip sub-pixel degenerate faces
        area2 = abs((u1 - u0) * (v2 - v0) - (u2 - u0) * (v1 - v0))
        if area2 < 0.08:
            continue
        k = float(intensity[idx])
        c = (min(255, int(br * k)), min(255, int(bg * k)), min(255, int(bb * k)))
        draw.polygon([(u0, v0), (u1, v1), (u2, v2)], fill=c)

    # Draw collision box wireframes (cyan)
    box_edges = [
        (0, 1), (1, 3), (3, 2), (2, 0),
        (4, 5), (5, 7), (7, 6), (6, 4),
        (0, 4), (1, 5), (2, 6), (3, 7),
    ]
    for bc, bR, bsz in boxes:
        corners = []
        for dx in (-0.5, 0.5):
            for dy in (-0.5, 0.5):
                for dz in (-0.5, 0.5):
                    pt = bc + bR @ np.array([dx * bsz[0], dy * bsz[1], dz * bsz[2]])
                    corners.append(project(pt))
        for a, b in box_edges:
            draw.line([corners[a], corners[b]], fill=(0, 168, 204), width=2)

    # Draw coordinate frames (X=Red, Y=Green, Z=Blue)
    font_sm = load_font(12)
    font_title = load_font(15)
    axis_colors = [(220, 38, 38), (22, 163, 74), (37, 99, 235)]
    axis_names = ["X", "Y", "Z"]
    for label, T, axis_len in frames:
        p0 = project(T[:3, 3])
        draw.ellipse([p0[0] - 3, p0[1] - 3, p0[0] + 3, p0[1] + 3], fill=(15, 23, 42))
        for k in range(3):
            p1 = project(T[:3, 3] + T[:3, k] * axis_len)
            draw.line([p0, p1], fill=axis_colors[k], width=3)
            draw.text((p1[0] + 2, p1[1] - 6), axis_names[k], fill=axis_colors[k], font=font_sm)
        draw.text((p0[0] + 5, p0[1] + 4), label, fill=(15, 23, 42), font=font_sm)

    # Title banner & scale bar
    draw.rectangle([(0, 0), (width, 32)], fill=(30, 41, 59))
    draw.text((12, 7), title, fill=(248, 250, 252), font=font_title)

    # Pick nice scale bar length (10 mm, 20 mm, 50 mm, 100 mm, 200 mm)
    target_m = 80.0 / px_per_m
    bar_m = 0.01
    for cand in (0.005, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5):
        if cand >= target_m * 0.5:
            bar_m = cand
            break
    bar_px = bar_m * px_per_m
    bx0, by = 18, height - 18
    draw.line([(bx0, by), (bx0 + bar_px, by)], fill=(15, 23, 42), width=3)
    draw.line([(bx0, by - 4), (bx0, by + 4)], fill=(15, 23, 42), width=2)
    draw.line([(bx0 + bar_px, by - 4), (bx0 + bar_px, by + 4)], fill=(15, 23, 42), width=2)
    bar_lbl = f"{bar_m*1000:.0f} mm" if bar_m < 0.2 else f"{bar_m*100:.0f} cm"
    draw.text((bx0 + bar_px + 8, by - 8), bar_lbl, fill=(15, 23, 42), font=font_sm)
    draw.rectangle([(0, 0), (width - 1, height - 1)], outline=(203, 213, 225), width=1)
    return img


def render_model_sheet(pkg_root: Path, slug: str, model_id: str, out_path: Path):
    urdf_path = pkg_root / "urdf" / f"{slug}.urdf"
    root_link, poses, tris, boxes = load_urdf_scene(urdf_path, pkg_root)

    frames = []
    # Body frame
    frames.append(("body_link", poses[root_link], 0.018))
    # Optical frames
    for name, T in poses.items():
        if name.endswith("_optical_frame"):
            short = "opt"
            if "left" in name:
                short = "left_opt"
            elif "right" in name:
                short = "right_opt"
            frames.append((short, T, 0.016))

    views = [
        ("Isometric (REP-103: +X fwd, +Y left, +Z up)", 40, 25),
        ("Top View (X right / Y up -> check symmetry & baseline)", 0, 89),
        ("Side View (X fwd / Z up -> check lens & optical Z)", -90, 0),
        ("Front View (looking into lens: +X_opt right, +Y_opt down)", 0, 0),
    ]
    panels = [
        rasterize_view(tris, boxes, frames, az, el, title=t)
        for t, az, el in views
    ]

    W, H = panels[0].size
    header_h = 54
    canvas = Image.new("RGB", (W * 2 + 12, H * 2 + header_h + 12), (226, 232, 240))
    draw = ImageDraw.Draw(canvas)
    draw.rectangle([(0, 0), (canvas.width, header_h)], fill=(15, 23, 42))
    ext = tris.reshape(-1, 3).max(axis=0) - tris.reshape(-1, 3).min(axis=0)
    hdr = (
        f"{model_id}  |  "
        f"{ext[0]*1000:.1f} x {ext[1]*1000:.1f} x {ext[2]*1000:.1f} mm  |  "
        f"Cyan: Collision Box  |  RGB: X/Y/Z Axes"
    )
    draw.text((16, 17), hdr, fill=(255, 255, 255), font=load_font(15))

    canvas.paste(panels[0], (4, header_h + 4))
    canvas.paste(panels[1], (W + 8, header_h + 4))
    canvas.paste(panels[2], (4, header_h + H + 8))
    canvas.paste(panels[3], (W + 8, header_h + H + 8))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_path)
    print(f"[OK] Saved {out_path}")


def render_scale_comparison(repo_root: Path, pkg_root: Path, out_path: Path):
    """Side-by-side 1:1 scale comparison: legacy 10x URDF vs new standard URDF."""
    panels = []
    for model_id, spec in PILOT_MODELS.items():
        # Load legacy URDF meshes
        src_urdf = repo_root / spec.source_dir / spec.source_urdf
        poses_old, _, mesh_links_old = parse_source_urdf_fk(src_urdf)
        old_tris_list = []
        for lname, _, stl_p in mesh_links_old:
            T = poses_old[lname]
            t = read_binary_stl(stl_p)
            flat = t.reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]
            old_tris_list.append(flat.reshape(-1, 3, 3))
        old_tris = np.concatenate(old_tris_list, axis=0)
        old_center = 0.5 * (old_tris.reshape(-1, 3).min(axis=0) + old_tris.reshape(-1, 3).max(axis=0))
        old_ext = old_tris.reshape(-1, 3).max(axis=0) - old_tris.reshape(-1, 3).min(axis=0)

        # Load new URDF mesh
        _, poses_new, new_tris, new_boxes = load_urdf_scene(pkg_root / "urdf" / f"{spec.slug}.urdf", pkg_root)
        new_ext = new_tris.reshape(-1, 3).max(axis=0) - new_tris.reshape(-1, 3).min(axis=0)

        # Place BOTH side by side in the exact same meter coordinate frame!
        gap = max(float(old_ext.max()) * 0.72, 0.28)
        old_shifted = old_tris - old_center[None, None, :] + np.array([0.0, -gap * 0.42, 0.0])
        new_shifted = new_tris + np.array([0.0, +gap * 0.48, 0.0])
        both_tris = np.concatenate([old_shifted, new_shifted], axis=0)

        p = rasterize_view(
            both_tris,
            [],
            [
                (f"OLD ({old_ext.max()*100:.0f} cm)", np.block([[np.eye(3), np.array([[0.0], [-gap * 0.42], [0.0]])], [np.zeros((1, 3)), np.ones((1, 1))]]), 0.08),
                (f"NEW ({new_ext.max()*1000:.1f} mm)", np.block([[np.eye(3), np.array([[0.0], [+gap * 0.48], [0.0]])], [np.zeros((1, 3)), np.ones((1, 1))]]), 0.08),
            ],
            azim=35,
            elev=22,
            width=640,
            height=420,
            title=f"{model_id}: Same-Scale (OLD 10x vs NEW True Scale)",
            base_color=(90, 100, 118),
        )
        panels.append(p)

    W, H = panels[0].size
    canvas = Image.new("RGB", (W * 2 + 12, H + 8), (226, 232, 240))
    canvas.paste(panels[0], (4, 4))
    canvas.paste(panels[1], (W + 8, 4))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_path)
    print(f"[OK] Saved {out_path}")


def main() -> int:
    pkg_root = Path(__file__).resolve().parents[1]
    repo_root = pkg_root.parent
    out_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else pkg_root / "docs"

    render_model_sheet(pkg_root, "sg2_ox03cc_5200_g2f_h60fa", "SG2_OX03CC_5200_G2F_H60FA", out_dir / "verify_sg2_ox03cc.png")
    render_model_sheet(pkg_root, "s56c", "S56C", out_dir / "verify_s56c.png")
    render_scale_comparison(repo_root, pkg_root, out_dir / "verify_scale_before_after.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
