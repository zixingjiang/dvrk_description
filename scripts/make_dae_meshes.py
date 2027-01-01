"""Convert dVRK STL and upstream OBJ/STL meshes into multi-material Collada (.dae) assets.

Reads the baseline Classic/Si STL meshes (from ``meshes/`` while STLs are
present, from an explicit ``--src`` directory, or checked out from ``--git-ref``)
plus the MIT-licensed high-resolution EndoWrist instruments, Si instrument
housing, and Si straight endoscope from ``jhu-dvrk/dvrk_model`` (passed via
``--dvrk-model``). Merges rigid assemblies, normalizes scales/frames into
REP-103 conventions, cleanly decimates overly dense upstream meshes while
preserving material boundaries, assigns photo-calibrated da Vinci Classic & Si
zone materials using Collada ``<lambert>`` effects, exports ``meshes/**/*.dae``,
and verifies every written Collada file on round-trip re-import.

Runs under Blender 4.x (4.x is required because Blender 5.0 removed Collada
import/export):

    "/Applications/Blender 4.5 LTS.app/Contents/MacOS/Blender" \\
        -b --factory-startup -P scripts/make_dae_meshes.py -- \\
        --git-ref ebfb28c --dvrk-model /path/to/dvrk_model
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import pathlib
import re
import subprocess
import sys
import tempfile
from typing import Callable

import bmesh
import bpy
import numpy as np
from mathutils import Euler, Matrix

REPO = pathlib.Path(__file__).resolve().parents[1]
MESH_DIR = REPO / "meshes"

# ---------------------------------------------------------------------------
# Photo-calibrated da Vinci Classic & Si material palette (linear RGB)
#
# Reference photos: JHU dVRK hardware documentation (Classic & Si overviews,
# white-background isolated ECM/PSM/MTM, sterile adapters, instruments, scopes).
# Uses Collada <lambert> effects with clear diffuse separation between matte
# shrouds (Metallic = 0) and darker bare metals (Metallic > 0 -> <reflectivity>)
# so they stay distinct in both Cycles and non-PBR URDF viewers.
# ---------------------------------------------------------------------------
PALETTE: dict[str, tuple[tuple[float, float, float], float]] = {
    # Matte medical plastic & painted structural shrouds (Metallic = 0)
    "DVRK SiWhite":     ((0.740, 0.748, 0.760), 0.0),   # Bright matte medical off-white (Si SUJ arms, Si sterile adapter)
    "DVRK SiArmGray":   ((0.340, 0.356, 0.384), 0.0),   # Cool satin gray (Si USM/PSM/ECM arm shrouds & insertion spars)
    "DVRK ClassicGray": ((0.480, 0.494, 0.518), 0.0),   # Classic satin cool gray (Classic SUJ, PSM bowl, ECM caps)
    "DVRK ToolGray":    ((0.420, 0.440, 0.472), 0.0),   # Classic matte cool-gray instrument housing
    "DVRK ColumnGray":  ((0.220, 0.236, 0.262), 0.0),   # Medium matte cool gray (Si tower column, Si PSM inner rail)
    "DVRK SlateGray":   ((0.115, 0.128, 0.152), 0.0),   # Heavy patient-cart blue-slate base & tower top cap
    "DVRK Charcoal":    ((0.030, 0.032, 0.036), 0.0),   # Dark charcoal collars, MTM wrist gimbal, drive discs
    "DVRK Black":       ((0.011, 0.011, 0.012), 0.0),   # Jet-black anodized Classic arms, shafts, camera heads
    # Bare machined metals (Metallic > 0 -> Collada <reflectivity>; distinctly darker than matte shells)
    "DVRK Aluminum":    ((0.310, 0.306, 0.292), 0.44),  # Warm bead-blasted machined aluminum (MTM structure)
    "DVRK Silver":      ((0.240, 0.254, 0.276), 0.52),  # Cool brushed stainless steel (cannulas, wrists, jaws, scopes, rails)
    "DVRK SteelDark":   ((0.095, 0.102, 0.114), 0.46),  # Machined dark steel (recessed linear tracks, wrist pins)
    # Polymer accents & color-coded clinical housings (Metallic = 0)
    "DVRK Cream":       ((0.620, 0.575, 0.455), 0.0),   # Ivory/cream focus ring (Classic scope) & MTM grip collar
    "DVRK Ultem":       ((0.360, 0.285, 0.145), 0.0),   # Warm beige-yellow Ultem (Classic PSM sterile adapter & cannula mount)
    "DVRK SiBlue":      ((0.004, 0.165, 0.440), 0.0),   # Intuitive Si cyan-blue clinical instrument housing
    "DVRK StripYellow": ((0.640, 0.400, 0.003), 0.0),   # Classic PSM1 yellow arm identification strip
    "DVRK StripGreen":  ((0.005, 0.240, 0.055), 0.0),   # Classic PSM2 green arm identification strip
    "DVRK StripRed":    ((0.360, 0.008, 0.008), 0.0),   # Classic PSM3 red arm identification strip
}


def make_materials() -> dict[str, bpy.types.Material]:
    mats: dict[str, bpy.types.Material] = {}
    for name, (rgb, metallic) in PALETTE.items():
        mat = bpy.data.materials.new(name)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes["Principled BSDF"]
        bsdf.inputs["Base Color"].default_value = (*rgb, 1.0)
        bsdf.inputs["Metallic"].default_value = metallic
        bsdf.inputs["Roughness"].default_value = 0.5
        bsdf.inputs["Specular IOR Level"].default_value = 0.0
        bsdf.inputs["Coat Weight"].default_value = 0.0
        mats[name] = mat
    return mats


# ---------------------------------------------------------------------------
# Mesh helpers: clean plane bisection, loose-part labeling, face painters
# ---------------------------------------------------------------------------

def tf(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0), scale: float = 1.0) -> Matrix:
    mat = Matrix.Translation(xyz) @ Euler(rpy, "XYZ").to_matrix().to_4x4()
    if scale != 1.0:
        mat = mat @ Matrix.Scale(scale, 4)
    return mat


def align_si_straight_shaft(mesh: bpy.types.Mesh) -> None:
    """Adjust upstream Si_straight's 600 mm parametric shaft to 309.9 mm so the ribbed sleeve
    seats in ECM_main_insertion (matching the real 386 mm working / ~554 mm total Si scope)
    while keeping the lens tip at the exact ECM_Si.json ee_link (+0.3829 m from adaptor)."""
    for v in mesh.vertices:
        if v.co.z > 0.50:
            v.co.z -= 0.2901
    mesh.update()


def keep_obj_materials(keep: set[str]) -> Callable[[bpy.types.Mesh], None]:
    """Delete faces whose imported OBJ material name is not in `keep` (preserves exact vertices)."""
    def _filter(mesh: bpy.types.Mesh) -> None:
        slot_names = [m.name if m is not None else "" for m in mesh.materials]
        bm = bmesh.new()
        bm.from_mesh(mesh)
        bm.faces.ensure_lookup_table()
        del_faces = []
        for f in bm.faces:
            raw = slot_names[f.material_index] if f.material_index < len(slot_names) else ""
            if raw not in keep and re.sub(r"\.\d{3}$", "", raw) not in keep:
                del_faces.append(f)
        if del_faces:
            bmesh.ops.delete(bm, geom=del_faces, context="FACES")
            loose_verts = [v for v in bm.verts if not v.link_faces]
            if loose_verts:
                bmesh.ops.delete(bm, geom=loose_verts, context="VERTS")
        bm.to_mesh(mesh)
        bm.free()
        mesh.update()
    return _filter


def paint_by_obj_mtl(
    mtl_map: dict[str, str],
    default: str = "DVRK Silver",
) -> Callable[[bpy.types.Mesh], list[str]]:
    """Map imported OBJ material slot names directly to PALETTE material names."""
    def _paint(mesh: bpy.types.Mesh) -> list[str]:
        slot_names = [m.name if m is not None else "" for m in mesh.materials]
        out: list[str] = []
        for p in mesh.polygons:
            raw = slot_names[p.material_index] if p.material_index < len(slot_names) else ""
            # Match exact name first, then strip any Blender ".001" dedup suffix if not in map
            if raw in mtl_map:
                out.append(mtl_map[raw])
            else:
                base = re.sub(r"\.\d{3}$", "", raw)
                out.append(mtl_map.get(base, default))
        return out
    return _paint


def bisect_mesh_planes(
    mesh: bpy.types.Mesh,
    planes: list[tuple[tuple[float, float, float], tuple[float, float, float], Callable[[bmesh.types.BMFace], bool] | None]],
) -> None:
    """Slice selected faces cleanly along exact planes so material seams have zero jaggedness."""
    bm = bmesh.new()
    bm.from_mesh(mesh)
    for plane_co, plane_no, face_pred in planes:
        bm.faces.ensure_lookup_table()
        if face_pred is None:
            geom = list(bm.verts) + list(bm.edges) + list(bm.faces)
        else:
            sel_faces = [f for f in bm.faces if face_pred(f)]
            if not sel_faces:
                continue
            sel_edges = list({e for f in sel_faces for e in f.edges})
            sel_verts = list({v for f in sel_faces for v in f.verts})
            geom = sel_verts + sel_edges + sel_faces
        bmesh.ops.bisect_plane(
            bm,
            geom=geom,
            plane_co=plane_co,
            plane_no=plane_no,
            clear_inner=False,
            clear_outer=False,
        )
    bmesh.ops.triangulate(bm, faces=bm.faces)
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()


def loose_labels_by_size(mesh: bpy.types.Mesh) -> np.ndarray:
    """Return per-vertex component index sorted by face count descending (0 = largest)."""
    n = len(mesh.vertices)
    parent = np.arange(n, dtype=np.int64)

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = int(parent[x])
        return x

    edges = np.empty(len(mesh.edges) * 2, dtype=np.int64)
    mesh.edges.foreach_get("vertices", edges)
    for a, b in edges.reshape(-1, 2):
        ra, rb = find(int(a)), find(int(b))
        if ra != rb:
            parent[rb] = ra

    raw = np.fromiter((find(i) for i in range(n)), dtype=np.int64, count=n)
    counts: dict[int, int] = {}
    for p in mesh.polygons:
        lbl = int(raw[p.vertices[0]])
        counts[lbl] = counts.get(lbl, 0) + 1
    order = [k for k, _ in sorted(counts.items(), key=lambda kv: kv[1], reverse=True)]
    remap = {old: idx for idx, old in enumerate(order)}
    return np.array([remap.get(int(lbl), 0) for lbl in raw], dtype=np.int64)


def poly_verts_array(mesh: bpy.types.Mesh) -> list[np.ndarray]:
    co = np.empty(len(mesh.vertices) * 3, dtype=np.float64)
    mesh.vertices.foreach_get("co", co)
    co = co.reshape(-1, 3)
    return [co[list(p.vertices)] for p in mesh.polygons]


# -- Painter functions (all operate in the mesh's ORIGINAL STL local frame) --

def paint_solid(mat_name: str) -> Callable[[bpy.types.Mesh], list[str]]:
    def _paint(mesh: bpy.types.Mesh) -> list[str]:
        return [mat_name] * len(mesh.polygons)
    return _paint


def paint_parts(
    part_map: dict[int, str],
    default: str,
    expected_parts: int | None = None,
) -> Callable[[bpy.types.Mesh], list[str]]:
    def _paint(mesh: bpy.types.Mesh) -> list[str]:
        lbls = loose_labels_by_size(mesh)
        n_parts = int(lbls.max()) + 1 if len(lbls) else 0
        if expected_parts is not None:
            assert n_parts == expected_parts, f"expected {expected_parts} parts, got {n_parts}"
        return [part_map.get(int(lbls[p.vertices[0]]), default) for p in mesh.polygons]
    return _paint


def paint_classic_ecm_endoscope(mesh: bpy.types.Mesh) -> list[str]:
    """Paint Classic stereo endoscope matching Panasonic/Intuitive hardware photos."""
    out: list[str] = []
    for p in mesh.polygons:
        zc = p.center.z
        if zc > 0.0090:
            out.append("DVRK Silver")     # 12mm stainless optical shaft
        elif zc > -0.0340:
            out.append("DVRK Black")      # Black scope clamp collar
        elif zc > -0.1080:
            out.append("DVRK Silver")     # Brushed aluminum "Autoclave" coupler barrel
        elif zc > -0.1260:
            out.append("DVRK Black")      # Black knurled grip ring
        elif zc > -0.1460:
            out.append("DVRK Cream")      # Ivory/cream focus ring
        else:
            out.append("DVRK Black")      # Black rectangular Panasonic stereo camera head
    return out


def paint_si_ecm_endoscope(mesh: bpy.types.Mesh) -> list[str]:
    """Paint Si HD stereo endoscope matching real da Vinci Si camera photos."""
    out: list[str] = []
    for p in mesh.polygons:
        zc = p.center.z
        if zc > 0.0290:
            out.append("DVRK Silver")     # 12mm stainless optical tube
        elif zc > 0.0000:
            out.append("DVRK Black")      # Black slotted focus barrel
        elif zc > -0.0125:
            out.append("DVRK SiArmGray")  # Light-gray sterile-adapter coupling ring
        else:
            out.append("DVRK Black")      # Graphite-black HD stereo camera head
    return out


def paint_classic_psm_base(mesh: bpy.types.Mesh) -> list[str]:
    """Paint Classic PSM base: cool-gray rear motor block & pedestal + black sheet-metal U-cradle."""
    bisect_mesh_planes(mesh, [((0.0, -0.1335, 0.0), (0.0, 1.0, 0.0), None)])
    return [
        "DVRK ClassicGray" if p.center.y < -0.1335 else "DVRK Black"
        for p in mesh.polygons
    ]


def paint_classic_psm_insertion(mesh: bpy.types.Mesh) -> list[str]:
    """Paint Classic PSM sterile adapter: beige-yellow Ultem housing + charcoal 4-disc rim."""
    return [
        "DVRK Charcoal" if p.center.x > 0.0198 else "DVRK Ultem"
        for p in mesh.polygons
    ]


def paint_classic_tool_base(mesh: bpy.types.Mesh) -> list[str]:
    """Paint Classic tool housing: medium cool gray cover, charcoal drive discs, black collar."""
    polys_v = poly_verts_array(mesh)
    out: list[str] = []
    for p, pts in zip(mesh.polygons, polys_v):
        if p.center.z > 0.0360:
            out.append("DVRK Black")      # Distal shaft collar (TRUE_CROSS=0)
        elif np.all(np.abs(pts[:, 0] - 0.0143) < 2.5e-4):
            out.append("DVRK Charcoal")   # Four recessed mechanical drive discs
        else:
            out.append("DVRK ToolGray")   # Classic matte cool-gray EndoWrist housing
    return out


def paint_classic_psm_end(strip_mat: str) -> Callable[[bpy.types.Mesh], list[str]]:
    """Paint Classic PSM insertion spar: white top button, color-coded strips, Ultem clamp, stainless cannula."""
    def _paint(mesh: bpy.types.Mesh) -> list[str]:
        def is_outer_side(f: bmesh.types.BMFace) -> bool:
            return (
                all(abs(abs(v.co.z) - 0.0358) < 0.0004 for v in f.verts)
                and min(v.co.y for v in f.verts) < -0.050
            )

        def is_outer_side_yspan(f: bmesh.types.BMFace) -> bool:
            cy = f.calc_center_median().y
            return (
                all(abs(abs(v.co.z) - 0.0358) < 0.0004 for v in f.verts)
                and -0.3785 < cy < -0.0500
            )

        def is_front_top(f: bmesh.types.BMFace) -> bool:
            return (
                all(abs(v.co.x - 0.0140) < 0.0004 for v in f.verts)
                and min(v.co.y for v in f.verts) < -0.350
            )

        def is_front_bar_yband(f: bmesh.types.BMFace) -> bool:
            cy = f.calc_center_median().y
            return (
                all(abs(v.co.x - 0.0140) < 0.0004 for v in f.verts)
                and -0.3785 < cy < -0.3625
            )

        bisect_mesh_planes(
            mesh,
            [
                # Carve crisp rectangular identification strips on both |z| = 0.0358 flat side walls
                ((0.0, -0.3785, 0.0), (0.0, 1.0, 0.0), is_outer_side),
                ((0.0, -0.0500, 0.0), (0.0, 1.0, 0.0), is_outer_side),
                ((-0.0055, 0.0, 0.0), (1.0, 0.0, 0.0), is_outer_side_yspan),
                # Carve crisp horizontal color bar at top of front face (above guide slots)
                ((0.0, -0.3785, 0.0), (0.0, 1.0, 0.0), is_front_top),
                ((0.0, -0.3625, 0.0), (0.0, 1.0, 0.0), is_front_top),
                ((0.0, 0.0, -0.0235), (0.0, 0.0, 1.0), is_front_bar_yband),
                ((0.0, 0.0, 0.0235), (0.0, 0.0, 1.0), is_front_bar_yband),
            ],
        )

        cx, cz = 0.0430, 0.0
        polys_v = poly_verts_array(mesh)
        out: list[str] = []
        for p, pts in zip(mesh.polygons, polys_v):
            rs = np.hypot(pts[:, 0] - cx, pts[:, 2] - cz)
            ymin, ymax = float(pts[:, 1].min()), float(pts[:, 1].max())
            rmax = float(rs.max())
            is_cannula = (
                (ymin >= 0.0165 and ymax <= 0.0592 and rmax <= 0.0117)    # Upper cup & tapered funnel
                or (ymin >= 0.0520 and ymax <= 0.0670 and rmax <= 0.0086) # Inner funnel bore
                or (ymin >= 0.0588 and rmax <= 0.0075)                    # Lower neck & straight cannula tube
            )
            if p.center.y < -0.3912:
                out.append("DVRK SiWhite")    # Protruding round white clutch button on top cap (TRUE_CROSS=0)
            elif is_cannula:
                out.append("DVRK Silver")     # Entire stainless-steel cannula (funnel + neck + tube)
            elif p.center.x > 0.0260 and p.center.y > 0.010:
                out.append("DVRK Ultem")      # Warm tan Ultem U-clamp cannula mount (TRUE_CROSS=0 at x=0.026)
            elif (
                np.all(np.abs(np.abs(pts[:, 2]) - 0.0358) < 4e-4)
                and -0.3785 < p.center.y < -0.0500
                and p.center.x > -0.0055
            ):
                out.append(strip_mat)         # Color-coded vertical side identification strip (both sides)
            elif (
                np.all(np.abs(pts[:, 0] - 0.0140) < 4e-4)
                and -0.3785 < p.center.y < -0.3625
                and abs(p.center.z) < 0.0235
            ):
                out.append(strip_mat)         # Color-coded horizontal front header bar
            elif np.all(np.abs(pts[:, 0] - 0.0050) < 2.5e-4) and p.center.y < 0.0285:
                out.append("DVRK SteelDark")  # Recessed linear guide track
            else:
                out.append("DVRK Black")      # Jet-black anodized insertion spar
        return out
    return _paint


def paint_classic_ecm_end(mesh: bpy.types.Mesh) -> list[str]:
    """Paint Classic ECM insertion spar: white top button, jet-black spar & clamp, dark-steel track, stainless cannula."""
    bisect_mesh_planes(
        mesh,
        [((0.0, 0.2351, 0.0), (0.0, 1.0, 0.0), None)],
    )
    polys_v = poly_verts_array(mesh)
    out: list[str] = []
    for p, pts in zip(mesh.polygons, polys_v):
        on_track = (
            np.all(np.abs(pts[:, 0] - 0.0144) < 2.5e-4)
            or np.all(np.abs(pts[:, 0] - 0.0170) < 2.5e-4)
        )
        if p.center.y < -0.2802:
            out.append("DVRK SiWhite")    # Protruding round white clutch button on top cap (TRUE_CROSS=0)
        elif p.center.y > 0.2351:
            out.append("DVRK Silver")     # Protruding stainless cannula sleeve below black clamp
        elif on_track:
            out.append("DVRK SteelDark")  # Recessed linear guide track
        else:
            out.append("DVRK Black")      # Jet-black anodized ECM spar & cannula clamp
    return out


def paint_classic_mtm_wrist_roll(mesh: bpy.types.Mesh) -> list[str]:
    """Paint MTM pinch gimbal: cream base wheel, brushed silver spindle, dark-charcoal pads."""
    polys_v = poly_verts_array(mesh)
    out: list[str] = []
    for p, pts in zip(mesh.polygons, polys_v):
        if p.center.z < 0.0055:
            out.append("DVRK Cream")      # Cream collar ring (matches MTM photo)
        elif bool(np.any((np.abs(pts[:, 1]) > 0.0065) & (pts[:, 2] > 0.0080))):
            out.append("DVRK Charcoal")   # Dark pinch-grip finger pads
        else:
            out.append("DVRK Silver")     # Brushed metallic gimbal shaft & cap
    return out


def paint_si_suj_tower_column(mesh: bpy.types.Mesh) -> list[str]:
    """Paint Si SUJ column: medium cool gray shaft + dark slate top cap & rail end-stops."""
    polys_v = poly_verts_array(mesh)
    out: list[str] = []
    for p, pts in zip(mesh.polygons, polys_v):
        if p.center.z > 1.4150:
            out.append("DVRK SlateGray")  # Column top cap (TRUE_CROSS=0)
        elif p.center.z < 0.0205 and np.any(np.maximum(np.abs(pts[:, 0]), np.abs(pts[:, 1])) > 0.106):
            out.append("DVRK SlateGray")  # Lower rail end-stop blocks
        else:
            out.append("DVRK ColumnGray")  # Main vertical tower column
    return out


def paint_si_usm_yaw(mesh: bpy.types.Mesh) -> list[str]:
    """Paint upstream Si USM_yaw: dark charcoal rear rotary collar + cool satin gray arm shroud."""
    bisect_mesh_planes(
        mesh,
        [((0.0, 0.0, -0.014), (0.0, 0.0, 1.0), lambda f: f.calc_center_median().y < 0.055)],
    )
    return [
        "DVRK Charcoal" if (p.center.z > -0.014 and p.center.y < 0.055) else "DVRK SiArmGray"
        for p in mesh.polygons
    ]


def paint_si_psm_pitch3(mesh: bpy.types.Mesh) -> list[str]:
    """Paint upstream Si USM_pitch_4: cool satin gray insertion spar, jet-black cannula clamp, stainless cannula."""
    bisect_mesh_planes(
        mesh,
        [
            ((0.0435, 0.0, 0.0), (1.0, 0.0, 0.0), lambda f: f.calc_center_median().y > 0.067),
            ((0.0, 0.0935, 0.0), (0.0, 1.0, 0.0), lambda f: f.calc_center_median().x > 0.075),
        ],
    )
    out: list[str] = []
    for p in mesh.polygons:
        if p.center.y > 0.0935 and p.center.x > 0.075:
            out.append("DVRK Silver")     # Cylindrical stainless cannula sleeve
        elif p.center.y > 0.067 and p.center.x > 0.0435:
            out.append("DVRK Black")      # Jet-black protruding cannula mount bracket
        else:
            out.append("DVRK SiArmGray")  # Cool satin gray insertion rail spar
    return out


def paint_si_ecm_pitch3(mesh: bpy.types.Mesh) -> list[str]:
    """Paint upstream Si ECM_pitch_3: cool satin gray guide rail, jet-black scope clamp, stainless cannula."""
    bisect_mesh_planes(
        mesh,
        [
            ((0.0365, 0.0, 0.0), (1.0, 0.0, 0.0), lambda f: f.calc_center_median().y > 0.072),
            ((0.0, 0.132, 0.0), (0.0, 1.0, 0.0), lambda f: math.hypot(f.calc_center_median().x - 0.0922, f.calc_center_median().z) < 0.010),
        ],
    )
    out: list[str] = []
    for p in mesh.polygons:
        r = math.hypot(p.center.x - 0.0922, p.center.z)
        if p.center.y > 0.132 and r < 0.0095:
            out.append("DVRK Silver")     # Lower stainless cannula sleeve
        elif p.center.y > 0.072 and p.center.x > 0.0365:
            out.append("DVRK Black")      # Jet-black protruding scope clamp
        else:
            out.append("DVRK SiArmGray")  # Cool satin gray ECM vertical guide rail
    return out


# ---------------------------------------------------------------------------
# Asset build specification
# ---------------------------------------------------------------------------
PI = math.pi
I4 = Matrix.Identity(4)
R_YAW_MAP = tf(rpy=(0.0, 0.0, -PI / 2))  # upstream wrist_yaw (+Y distal) -> REP-103 (+X distal)
# Upstream Si housing_Si & roll_4670 mapped into REP-103 tool_mount_link (= dm adaptor_link @ Rz(-pi/2))
M_HOUSING_SI = tf(rpy=(0.0, 0.0, PI / 2)) @ tf(rpy=(0.0, -PI / 2, PI / 2))
M_ROLL_4670 = tf(rpy=(0.0, 0.0, PI / 2)) @ tf((0.0, 0.0, 0.4670 + 0.02975), (-PI / 2, 0.0, PI / 2), 0.1)
# Upstream Si_straight endoscope offset in REP-103 endoscope_link (= dm carriage_link @ Rz(+pi/2)):
# seats the ribbed clamp sleeve (z_scad in [0.050, 0.120]) centered in ECM_main_insertion.
M_SI_ENDO = tf((0.0, 0.0, -0.0850))


@dataclass(frozen=True)
class PartSpec:
    src_rel: str
    xform: Matrix
    painter: Callable[[bpy.types.Mesh], list[str]]
    source: str = "repo"  # "repo" (baseline STLs) or "dvrk_model" (upstream jhu-dvrk/dvrk_model)
    target_tris: int | None = None
    mesh_filter: Callable[[bpy.types.Mesh], None] | None = None
    smooth_angle: float | None = None


def repo_part(
    src_rel: str,
    xform: Matrix,
    painter: Callable[[bpy.types.Mesh], list[str]],
    mesh_filter: Callable[[bpy.types.Mesh], None] | None = None,
) -> PartSpec:
    return PartSpec(src_rel, xform, painter, source="repo", mesh_filter=mesh_filter)


def dvrk_part(
    src_rel: str,
    xform: Matrix,
    painter: Callable[[bpy.types.Mesh], list[str]],
    target_tris: int | None = None,
    mesh_filter: Callable[[bpy.types.Mesh], None] | None = None,
    smooth_angle: float | None = None,
) -> PartSpec:
    return PartSpec(
        src_rel,
        xform,
        painter,
        source="dvrk_model",
        target_tris=target_tris,
        mesh_filter=mesh_filter,
        smooth_angle=smooth_angle,
    )


MTL_WRIST_STD = paint_by_obj_mtl(
    {
        "tool_wrist": "DVRK Silver",
        "tool_base.002": "DVRK Silver",
        "tool_rope": "DVRK SteelDark",
        "tool__rope": "DVRK SteelDark",
        "tool_rope.002": "DVRK SteelDark",
    },
    default="DVRK Silver",
)

MTL_WRIST_CAUTERY = paint_by_obj_mtl(
    {
        "tool_wrist_transparent": "DVRK SiWhite",       # White ceramic insulator sleeve
        "tool_wrist_non_transparent": "DVRK Silver",    # Internal stainless hinge pins/pulleys
        "tool_rope": "DVRK SteelDark",                  # Braided drive cables
    },
    default="DVRK Silver",
)

MTL_CAUTERY_HOOK = paint_by_obj_mtl(
    {
        "tool_jaw1": "DVRK SiWhite",     # Ceramic insulator collar around yaw hinge
        "tool_jaw2": "DVRK Silver",      # Distal L-shaped stainless cautery hook
    },
    default="DVRK Silver",
)

MTL_CAUTERY_SPATULA = paint_by_obj_mtl(
    {
        "tool_jaw_transparent": "DVRK SiWhite",      # Ceramic insulator collar
        "tool_jaw_non_transparent": "DVRK Silver",   # Distal stainless spatula blade
    },
    default="DVRK Silver",
)


def _si_housing_parts() -> list[PartSpec]:
    # Decimate each CAD solid body separately so the sculpted clinical cover and
    # side release latches stay smooth instead of losing budget to the 176k-face
    # lower chassis interior.
    src = "instruments/housing/Si/housing_Si.obj"
    return [
        dvrk_part(src, M_HOUSING_SI, paint_solid("DVRK SiBlue"),    target_tris=8000, mesh_filter=keep_obj_materials({"Shape.035"}), smooth_angle=38.0),
        dvrk_part(src, M_HOUSING_SI, paint_solid("DVRK SiWhite"),   target_tris=2000, mesh_filter=keep_obj_materials({"Shape.037"}), smooth_angle=38.0),
        dvrk_part(src, M_HOUSING_SI, paint_solid("DVRK SiArmGray"), target_tris=6000, mesh_filter=keep_obj_materials({"Shape.030"}), smooth_angle=38.0),
        dvrk_part(
            src,
            M_HOUSING_SI,
            paint_solid("DVRK Charcoal"),
            target_tris=1600,
            mesh_filter=keep_obj_materials({"Shape.031", "Shape.032", "Shape.033", "Shape.034"}),
            smooth_angle=38.0,
        ),
    ]


ASSETS: dict[str, list[PartSpec]] = {
    # ---- Classic SUJ ----
    # Merged base_link + tower_link (bakes tower_joint offset & visual Rz(-pi/2))
    "classic/suj/tower.dae": [
        repo_part(
            "classic/suj/tower.stl",
            tf((0.101313, 0.0, 0.16599999368190765), (0.0, 0.0, -PI / 2)),
            paint_parts(
                {
                    0: "DVRK ClassicGray",  # Central vertical column
                    1: "DVRK Silver",       # Front vertical stainless guide rail
                    2: "DVRK Silver",       # Side vertical stainless guide rail
                    3: "DVRK SlateGray",    # Heavy slate-gray wheeled H-base
                    4: "DVRK ClassicGray",  # Rear mast column
                    5: "DVRK SlateGray",    # Rear base crossbar
                    6: "DVRK SlateGray",    # Column top cap
                    7: "DVRK SlateGray",    # Rear lower strut
                    8: "DVRK SlateGray",    # Rear spine strut
                },
                default="DVRK ClassicGray",
                expected_parts=9,
            ),
        ),
    ],
    "classic/suj/lift_taller.dae":     [repo_part("classic/suj/lift_taller.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw1.dae":            [repo_part("classic/suj/yaw1.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw1_longer.dae":     [repo_part("classic/suj/yaw1_longer.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw2.dae":            [repo_part("classic/suj/yaw2.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw3_ecm.dae":        [repo_part("classic/suj/yaw3_ecm.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw3_psm.dae":        [repo_part("classic/suj/yaw3_psm.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw3_psm_taller.dae": [repo_part("classic/suj/yaw3_psm_taller.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/roll.dae": [
        repo_part(
            "classic/suj/roll.stl",
            I4,
            paint_parts({0: "DVRK ClassicGray", 1: "DVRK Silver"}, default="DVRK ClassicGray", expected_parts=2),
        ),
    ],

    # ---- Classic ECM ----
    "classic/ecm/base.dae":                  [repo_part("classic/ecm/base.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/ecm/roll.dae":                  [repo_part("classic/ecm/roll.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/ecm/pitch_parallel_front.dae":  [repo_part("classic/ecm/pitch_parallel_front.stl", I4, paint_solid("DVRK Black"))],
    "classic/ecm/pitch_parallel_bottom.dae": [repo_part("classic/ecm/pitch_parallel_bottom.stl", I4, paint_solid("DVRK Black"))],
    "classic/ecm/pitch_parallel_top.dae":    [repo_part("classic/ecm/pitch_parallel_top.stl", I4, paint_solid("DVRK Black"))],
    "classic/ecm/pitch_parallel_back.dae":   [repo_part("classic/ecm/pitch_parallel_back.stl", I4, paint_solid("DVRK Black"))],
    "classic/ecm/pitch_parallel_end.dae":    [repo_part("classic/ecm/pitch_parallel_end.stl", I4, paint_classic_ecm_end)],
    "classic/ecm/insertion.dae":             [repo_part("classic/ecm/insertion.stl", I4, paint_solid("DVRK Black"))],
    "classic/ecm/endoscope.dae":             [repo_part("classic/ecm/endoscope.stl", I4, paint_classic_ecm_endoscope)],

    # ---- Classic PSM ----
    "classic/psm/base.dae":                      [repo_part("classic/psm/base.stl", I4, paint_classic_psm_base)],
    "classic/psm/roll.dae":                      [repo_part("classic/psm/roll.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/psm/pitch_parallel_back.dae":       [repo_part("classic/psm/pitch_parallel_back.stl", I4, paint_solid("DVRK Black"))],
    "classic/psm/pitch_parallel_front.dae":      [repo_part("classic/psm/pitch_parallel_front.stl", I4, paint_solid("DVRK Black"))],
    "classic/psm/pitch_parallel_bottom.dae":     [repo_part("classic/psm/pitch_parallel_bottom.stl", I4, paint_solid("DVRK Black"))],
    "classic/psm/pitch_parallel_top.dae":        [repo_part("classic/psm/pitch_parallel_top.stl", I4, paint_solid("DVRK Black"))],
    "classic/psm/pitch_parallel_end_yellow.dae": [repo_part("classic/psm/pitch_parallel_end.stl", I4, paint_classic_psm_end("DVRK StripYellow"))],
    "classic/psm/pitch_parallel_end_green.dae":  [repo_part("classic/psm/pitch_parallel_end.stl", I4, paint_classic_psm_end("DVRK StripGreen"))],
    "classic/psm/pitch_parallel_end_red.dae":    [repo_part("classic/psm/pitch_parallel_end.stl", I4, paint_classic_psm_end("DVRK StripRed"))],
    "classic/psm/insertion.dae":                 [repo_part("classic/psm/insertion.stl", I4, paint_classic_psm_insertion)],

    # ---- Classic MTM (bead-blasted machined aluminum + dark actuator housings) ----
    "classic/mtm/top_panel.dae": [repo_part("classic/mtm/top_panel.stl", I4, paint_solid("DVRK Aluminum"))],
    "classic/mtm/yaw.dae": [
        repo_part(
            "classic/mtm/yaw.stl",
            I4,
            paint_parts({0: "DVRK Aluminum", 1: "DVRK Aluminum"}, default="DVRK Aluminum", expected_parts=2),
        ),
    ],
    "classic/mtm/pitch_shoulder.dae":             [repo_part("classic/mtm/pitch_shoulder.stl", I4, paint_solid("DVRK Aluminum"))],
    "classic/mtm/pitch_elbow.dae":                [repo_part("classic/mtm/pitch_elbow.stl", I4, paint_solid("DVRK Aluminum"))],
    "classic/mtm/pitch_elbow_parallel_top.dae":   [repo_part("classic/mtm/pitch_elbow_parallel_top.stl", I4, paint_solid("DVRK Aluminum"))],
    "classic/mtm/pitch_elbow_parallel_front.dae": [repo_part("classic/mtm/pitch_elbow_parallel_front.stl", I4, paint_solid("DVRK Silver"))],
    "classic/mtm/wrist_yaw1.dae":                 [repo_part("classic/mtm/wrist_yaw1.stl", I4, paint_solid("DVRK Aluminum"))],
    "classic/mtm/wrist_pitch.dae":                [repo_part("classic/mtm/wrist_pitch.stl", I4, paint_solid("DVRK Charcoal"))],
    "classic/mtm/wrist_yaw2.dae": [
        repo_part(
            "classic/mtm/wrist_yaw2.stl",
            I4,
            paint_parts({0: "DVRK Aluminum", 1: "DVRK Silver"}, default="DVRK Aluminum", expected_parts=2),
        ),
    ],
    "classic/mtm/wrist_roll.dae": [repo_part("classic/mtm/wrist_roll.stl", I4, paint_classic_mtm_wrist_roll)],

    # ---- Si SUJ ----
    "si/suj/tower.dae": [
        repo_part("si/suj/base.stl", I4, paint_solid("DVRK SlateGray")),
        repo_part("si/suj/tower.stl", tf((0.0, 0.0, 0.153)), paint_si_suj_tower_column),
    ],
    "si/suj/lift_ecm.dae":   [repo_part("si/suj/lift_ecm.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/lift_psm12.dae": [repo_part("si/suj/lift_psm12.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/lift_psm3.dae":  [repo_part("si/suj/lift_psm3.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw0_psm3.dae":  [repo_part("si/suj/yaw0_psm3.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw1_ecm.dae":   [repo_part("si/suj/yaw1_ecm.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw1_psm12.dae": [repo_part("si/suj/yaw1_psm12.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw1_psm3.dae":  [repo_part("si/suj/yaw1_psm3.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw2_ecm.dae":   [repo_part("si/suj/yaw2_ecm.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw2_psm.dae":   [repo_part("si/suj/yaw2_psm.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw3_ecm.dae":   [repo_part("si/suj/yaw3_ecm.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw3_psm12.dae": [repo_part("si/suj/yaw3_psm12.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw3_psm3.dae":  [repo_part("si/suj/yaw3_psm3.stl", I4, paint_solid("DVRK SiWhite"))],

    # ---- Si USM (shared arm structure from jhu-dvrk/dvrk_model, unmodified local frames) ----
    "si/usm/base.dae":   [dvrk_part("arms/Si/USM/USM_base.stl",    I4, paint_solid("DVRK SiWhite"))],
    "si/usm/yaw.dae":    [dvrk_part("arms/Si/USM/USM_yaw.stl",     I4, paint_si_usm_yaw)],
    "si/usm/pitch.dae":  [dvrk_part("arms/Si/USM/USM_pitch.stl",   I4, paint_solid("DVRK SiArmGray"))],
    "si/usm/pitch2.dae": [dvrk_part("arms/Si/USM/USM_pitch_3.stl", I4, paint_solid("DVRK SiArmGray"))],

    # ---- Si PSM distal links (dual-stage telescopic insertion from jhu-dvrk/dvrk_model) ----
    "si/psm/pitch3.dae":     [dvrk_part("arms/Si/USM/USM_pitch_4.stl",     I4, paint_si_psm_pitch3)],
    "si/psm/insertion1.dae": [dvrk_part("arms/Si/PSM/PSM_insertion_1.stl", I4, paint_solid("DVRK ColumnGray"))],
    "si/psm/insertion2.dae": [dvrk_part("arms/Si/PSM/PSM_insertion_2.stl", I4, paint_solid("DVRK SiWhite"))],

    # ---- Si ECM distal links & full-length unmodified Si_straight endoscope ----
    "si/ecm/pitch3.dae":    [dvrk_part("arms/Si/ECM/ECM_pitch_3.stl",        I4, paint_si_ecm_pitch3)],
    "si/ecm/insertion.dae": [dvrk_part("arms/Si/ECM/ECM_main_insertion.stl", I4, paint_solid("DVRK Charcoal"))],
    "si/ecm/endoscope.dae": [
        dvrk_part("endoscopes/Si_straight/Si_straight_body.stl",  M_SI_ENDO, paint_solid("DVRK Charcoal")),
        dvrk_part("endoscopes/Si_straight/Si_straight_black.stl", M_SI_ENDO, paint_solid("DVRK Black")),
        dvrk_part("endoscopes/Si_straight/Si_straight_green.stl", M_SI_ENDO, paint_solid("DVRK StripGreen")),
        dvrk_part("endoscopes/Si_straight/Si_straight_metal.stl", M_SI_ENDO, paint_solid("DVRK Silver"), mesh_filter=align_si_straight_shaft),
        dvrk_part("endoscopes/Si_straight/Si_straight_lens.stl",  M_SI_ENDO, paint_solid("DVRK Black"),  mesh_filter=align_si_straight_shaft),
    ],

    # ---- Shared Tool Housings + Shafts (Classic 400xxx short 416.2 mm vs Si 420xxx long 467.0 mm) ----
    "tool/classic/shaft_8mm.dae": [
        repo_part("classic/tool/base.stl", tf((0.0, 0.0, 0.0), (0.0, 0.0, PI / 2)), paint_classic_tool_base),
        repo_part("classic/tool/shaft_8mm.stl", tf((0.0, 0.0, 0.0396), (0.0, 0.0, PI / 2)), paint_solid("DVRK Black")),
    ],
    "tool/classic/shaft_5mm.dae": [
        repo_part("classic/tool/base.stl", tf((0.0, 0.0, 0.0), (0.0, 0.0, PI / 2)), paint_classic_tool_base),
        repo_part("classic/tool/shaft_5mm.stl", tf((0.0, 0.0, 0.0396), (0.0, 0.0, PI / 2)), paint_solid("DVRK Black")),
    ],
    "tool/si/shaft_8mm.dae": [
        *_si_housing_parts(),
        dvrk_part(
            "instruments/roll/4670/roll_4670.obj",
            M_ROLL_4670,
            paint_solid("DVRK Black"),
            mesh_filter=keep_obj_materials({"tool_shaft"}),
        ),
    ],
    "tool/si/shaft_5mm.dae": [
        *_si_housing_parts(),
        PartSpec("@cylinder:0.0025:0.05143:0.45050", I4, paint_solid("DVRK Black"), source="cylinder"),
    ],
    # ---- Shared 5mm EndoWrist Snake Wrist & Tip ----
    "tool/wrist_5mm/roll.dae":   [repo_part("classic/tool/wrist_5mm/roll.stl",   I4, paint_solid("DVRK Silver"))],
    "tool/wrist_5mm/pitch1.dae": [repo_part("classic/tool/wrist_5mm/pitch1.stl", I4, paint_solid("DVRK Silver"))],
    "tool/wrist_5mm/yaw1.dae":   [repo_part("classic/tool/wrist_5mm/yaw1.stl",   I4, paint_solid("DVRK Silver"))],
    "tool/wrist_5mm/yaw2.dae":   [repo_part("classic/tool/wrist_5mm/yaw2.stl",   I4, paint_solid("DVRK Silver"))],
    "tool/wrist_5mm/pitch2.dae": [repo_part("classic/tool/wrist_5mm/pitch2.stl", I4, paint_solid("DVRK Silver"))],
    "tool/tips/rts_5mm_jaw.dae": [repo_part("classic/tool/gripper_rts_5mm.stl",  I4, paint_solid("DVRK Silver"))],

    # ---- Shared 8mm EndoWrist Assemblies (jhu-dvrk/dvrk_model, lossless geometry baked into REP-103) ----
    "tool/wrist_8mm/roll.dae": [
        dvrk_part(
            "instruments/roll/4162/roll_4162_base.obj",
            tf((0.0, 0.0, 0.00882), (0.0, 0.0, PI / 2)),
            MTL_WRIST_STD,
            smooth_angle=38.0,
        ),
    ],
    # Wrist family 0091 (9.1 mm): sca_8mm, lnd_8mm, rts_8mm, cadiere_8mm, mcs_8mm
    "tool/wrist_0091/pitch.dae": [
        dvrk_part("instruments/wrist_pitch/0091/wrist_pitch_0091.obj", tf((0.0295, 0.0, 0.0), (0.0, PI / 2, PI / 2), 0.1), MTL_WRIST_STD, smooth_angle=38.0),
    ],
    "tool/wrist_0091/yaw.dae": [
        dvrk_part("instruments/wrist_yaw/0091/wrist_yaw_0091.obj", R_YAW_MAP @ tf((0.0, 0.0, -0.000236)), paint_solid("DVRK Silver"), smooth_angle=38.0),
    ],
    # Wrist family 0093 (9.3 mm, ceramic-insulated): pch_8mm, pcs_8mm
    "tool/wrist_0093/pitch.dae": [
        dvrk_part("instruments/wrist_pitch/0093/wrist_pitch_0093.obj", tf((0.026801, 0.0, 0.0), (0.0, PI / 2, PI / 2), 0.1), MTL_WRIST_CAUTERY, smooth_angle=38.0),
    ],
    "tool/wrist_0093/yaw.dae": [
        dvrk_part("instruments/wrist_yaw/0093/wrist_yaw_0093.obj", R_YAW_MAP @ tf((0.0, 0.0175, 0.0), (0.0, PI, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0),
    ],
    # Wrist family 0100 (10.0 mm): msnd_8mm
    "tool/wrist_0100/pitch.dae": [
        dvrk_part("instruments/wrist_pitch/0100/wrist_pitch_0100.obj", tf((0.021, 0.0, 0.0), (0.0, PI / 2, PI / 2), 0.1), MTL_WRIST_STD, smooth_angle=38.0),
    ],
    "tool/wrist_0100/yaw.dae": [
        dvrk_part("instruments/wrist_yaw/0100/wrist_yaw_0100.obj", R_YAW_MAP @ tf((-0.000236, -0.010278, 0.0), (PI, 0.0, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0),
    ],
    # Wrist family 0107 (10.7 mm): prograsp_8mm, mbf_8mm, mlca_8mm
    "tool/wrist_0107/pitch.dae": [
        dvrk_part("instruments/wrist_pitch/0107/wrist_pitch_0107.obj", tf((0.039, 0.0, 0.0), (0.0, PI / 2, PI / 2), 0.1), MTL_WRIST_STD, smooth_angle=38.0),
    ],
    "tool/wrist_0107/yaw.dae": [
        dvrk_part("instruments/wrist_yaw/0107/wrist_yaw_0107.obj", R_YAW_MAP @ tf((0.0, -0.0206, -0.00005065), (PI, 0.0, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0),
    ],
    # Wrist family 0112 (11.2 mm): mnd_8mm
    "tool/wrist_0112/pitch.dae": [
        dvrk_part("instruments/wrist_pitch/0112/wrist_pitch_0112.obj", tf((0.02375, 0.0, 0.0), (0.0, PI / 2, PI / 2), 0.1), MTL_WRIST_STD, smooth_angle=38.0),
    ],
    "tool/wrist_0112/yaw.dae": [
        dvrk_part("instruments/wrist_yaw/0112/wrist_yaw_0112.obj", R_YAW_MAP @ tf((0.0, -0.0126, 0.0), (PI, 0.0, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0),
    ],

    # ---- Shared 8mm EndoWrist Tips (lossless geometry; jaw1 opens +Z, jaw2 opens -Z; zero URDF origin needed) ----
    # 003: Small Clip Applier (sca_8mm)
    "tool/tips/sca_8mm_jaw1.dae": [dvrk_part("instruments/tip/003/tip_003_1.obj", R_YAW_MAP, paint_solid("DVRK Silver"), smooth_angle=38.0)],
    "tool/tips/sca_8mm_jaw2.dae": [dvrk_part("instruments/tip/003/tip_003_2.obj", R_YAW_MAP, paint_solid("DVRK Silver"), smooth_angle=38.0)],
    # 006: Large Needle Driver (lnd_8mm)
    "tool/tips/lnd_8mm_jaw1.dae": [dvrk_part("instruments/tip/006/tip_006_1.obj", R_YAW_MAP, paint_solid("DVRK Silver"), smooth_angle=38.0)],
    "tool/tips/lnd_8mm_jaw2.dae": [dvrk_part("instruments/tip/006/tip_006_2.obj", R_YAW_MAP, paint_solid("DVRK Silver"), smooth_angle=38.0)],
    # 007: 8mm Round Tip Scissors (rts_8mm)
    "tool/tips/rts_8mm_jaw1.dae": [dvrk_part("instruments/tip/007/tip_007_1.obj", R_YAW_MAP, paint_solid("DVRK Silver"), smooth_angle=38.0)],
    "tool/tips/rts_8mm_jaw2.dae": [dvrk_part("instruments/tip/007/tip_007_2.obj", R_YAW_MAP, paint_solid("DVRK Silver"), smooth_angle=38.0)],
    # 049: Cadiere Forceps (cadiere_8mm)
    "tool/tips/cadiere_8mm_jaw1.dae": [dvrk_part("instruments/tip/049/tip_049_1.obj", R_YAW_MAP @ tf((0.0, 0.021, 0.0), (0.0, 0.0, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    "tool/tips/cadiere_8mm_jaw2.dae": [dvrk_part("instruments/tip/049/tip_049_2.obj", R_YAW_MAP @ tf((0.0, 0.021, 0.0), (0.0, 0.0, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    # 093: ProGrasp Forceps (prograsp_8mm — swapped so jaw1 opens +Z, jaw2 opens -Z)
    "tool/tips/prograsp_8mm_jaw1.dae": [dvrk_part("instruments/tip/093/tip_093_2.obj", R_YAW_MAP @ tf((0.0, 0.021, 0.0), (0.0, 0.0, PI), 0.001), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    "tool/tips/prograsp_8mm_jaw2.dae": [dvrk_part("instruments/tip/093/tip_093_1.obj", R_YAW_MAP @ tf((0.0, 0.021, 0.0), (0.0, 0.0, PI), 0.001), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    # 172: Maryland Bipolar Forceps (mbf_8mm)
    "tool/tips/mbf_8mm_jaw1.dae": [dvrk_part("instruments/tip/172/tip_172_1.obj", R_YAW_MAP @ tf((0.0, 0.021, 0.0), (0.0, PI, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    "tool/tips/mbf_8mm_jaw2.dae": [dvrk_part("instruments/tip/172/tip_172_2.obj", R_YAW_MAP @ tf((0.0, 0.021, 0.0), (0.0, PI, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    # 179: Monopolar Curved Scissors (mcs_8mm — swapped so jaw1 opens +Z, jaw2 opens -Z)
    "tool/tips/mcs_8mm_jaw1.dae": [dvrk_part("instruments/tip/179/tip_179_2.obj", R_YAW_MAP @ tf((0.0, 0.01305, 0.0), (0.0, 0.0, PI), 0.001), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    "tool/tips/mcs_8mm_jaw2.dae": [dvrk_part("instruments/tip/179/tip_179_1.obj", R_YAW_MAP @ tf((0.0, 0.01305, 0.0), (0.0, 0.0, PI), 0.001), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    # 183: Permanent Cautery Hook (pch_8mm — fixed single tip)
    "tool/tips/pch_8mm.dae": [dvrk_part("instruments/tip/183/tip_183.obj", R_YAW_MAP @ tf((0.0, 0.0160768, -0.00015), (0.0, 0.0, PI), 0.1), MTL_CAUTERY_HOOK, smooth_angle=38.0)],
    # 184: Permanent Cautery Spatula (pcs_8mm — fixed single tip)
    "tool/tips/pcs_8mm.dae": [dvrk_part("instruments/tip/184/tip_184.obj", R_YAW_MAP @ tf((0.0, 0.0160768, -0.00015), (0.0, 0.0, PI), 0.1), MTL_CAUTERY_SPATULA, smooth_angle=38.0)],
    # 194: Mega Needle Driver (mnd_8mm — swapped so jaw1 opens +Z, jaw2 opens -Z)
    "tool/tips/mnd_8mm_jaw1.dae": [dvrk_part("instruments/tip/194/tip_194_2.obj", R_YAW_MAP @ tf((0.0, 0.0127, 0.0), (0.0, 0.0, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    "tool/tips/mnd_8mm_jaw2.dae": [dvrk_part("instruments/tip/194/tip_194_1.obj", R_YAW_MAP @ tf((0.0, 0.0127, 0.0), (0.0, 0.0, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    # 309: Mega SutureCut Needle Driver (msnd_8mm — swapped so jaw1 opens +Z, jaw2 opens -Z)
    "tool/tips/msnd_8mm_jaw1.dae": [dvrk_part("instruments/tip/309/tip_309_2.obj", R_YAW_MAP @ tf((0.0, 0.0108, 0.0), (0.0, 0.0, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    "tool/tips/msnd_8mm_jaw2.dae": [dvrk_part("instruments/tip/309/tip_309_1.obj", R_YAW_MAP @ tf((0.0, 0.0108, 0.0), (0.0, 0.0, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    # 327: Medium-Large Clip Applier (mlca_8mm)
    "tool/tips/mlca_8mm_jaw1.dae": [dvrk_part("instruments/tip/327/tip_327_1.obj", R_YAW_MAP @ tf((0.0, 0.0222, 0.0), (0.0, PI, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0)],
    "tool/tips/mlca_8mm_jaw2.dae": [dvrk_part("instruments/tip/327/tip_327_2.obj", R_YAW_MAP @ tf((0.0, 0.0222, 0.0), (0.0, PI, PI), 0.1), paint_solid("DVRK Silver"), smooth_angle=38.0)],
}


# ---------------------------------------------------------------------------
# Build & verification helpers
# ---------------------------------------------------------------------------

def clear_scene_objects() -> None:
    for ob in list(bpy.data.objects):
        bpy.data.objects.remove(ob, do_unlink=True)
    for m in [m for m in bpy.data.meshes if m.users == 0]:
        bpy.data.meshes.remove(m)


def world_bounds_and_tris(obj: bpy.types.Object) -> tuple[np.ndarray, np.ndarray, int]:
    co = np.array([obj.matrix_world @ v.co for v in obj.data.vertices], dtype=np.float64)
    tris = sum(len(p.vertices) - 2 for p in obj.data.polygons)
    return co.min(0), co.max(0), tris


def import_part_object(src_path: pathlib.Path) -> bpy.types.Object:
    """Import an STL or OBJ file preserving raw file XYZ coordinates as a single mesh object."""
    before = set(bpy.data.objects)
    ext = src_path.suffix.lower()
    if ext == ".stl":
        bpy.ops.wm.stl_import(filepath=str(src_path))
    elif ext == ".obj":
        # forward_axis='Y', up_axis='Z' preserves raw OBJ (x, y, z) identically in Blender 4.x
        bpy.ops.wm.obj_import(filepath=str(src_path), forward_axis="Y", up_axis="Z")
    else:
        raise ValueError(f"unsupported mesh format: {src_path}")

    new_objs = [o for o in bpy.data.objects if o not in before and o.type == "MESH"]
    assert new_objs, f"no mesh imported from {src_path}"
    for o in list(bpy.data.objects):
        o.select_set(False)
    if len(new_objs) > 1:
        bpy.context.view_layer.objects.active = new_objs[0]
        for o in new_objs:
            o.select_set(True)
        bpy.ops.object.join()
        ob = bpy.context.view_layer.objects.active
    else:
        ob = new_objs[0]
        bpy.context.view_layer.objects.active = ob
        ob.select_set(True)

    # Bake any object transform into mesh data so vertex coords are strictly local
    if ob.matrix_world != I4:
        ob.data.transform(ob.matrix_world)
        ob.matrix_world = I4
    return ob


def decimate_preserving_materials(
    ob: bpy.types.Object,
    face_names: list[str],
    target_tris: int,
    mats: dict[str, bpy.types.Material],
) -> list[str]:
    """Weld duplicate vertices, assign palette materials, collapse-decimate, and return updated face labels."""
    mesh = ob.data
    cur_tris = sum(len(p.vertices) - 2 for p in mesh.polygons)
    if cur_tris <= target_tris:
        return face_names

    # Assign our palette materials onto the mesh before decimation so delimit={'MATERIAL'} protects every seam
    uniq_mats: list[str] = []
    idx_map: dict[str, int] = {}
    for mn in face_names:
        if mn not in idx_map:
            idx_map[mn] = len(uniq_mats)
            uniq_mats.append(mn)

    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.faces.ensure_lookup_table()
    for f, mn in zip(bm.faces, face_names):
        f.material_index = idx_map[mn]
    # Weld OBJ split seams cleanly without touching geometry silhouette
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-7)
    bmesh.ops.triangulate(bm, faces=bm.faces)

    # IMPORTANT: populate mesh.materials BEFORE bm.to_mesh(mesh); calling
    # mesh.materials.clear() AFTER to_mesh() zeroes every polygon's material_index!
    mesh.materials.clear()
    for mn in uniq_mats:
        mesh.materials.append(mats[mn])
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()

    # Apply COLLAPSE decimation respecting material seams
    ratio = max(0.01, min(1.0, target_tris / float(max(1, len(mesh.polygons)))))
    for o in bpy.data.objects:
        o.select_set(o == ob)
    bpy.context.view_layer.objects.active = ob
    mod = ob.modifiers.new("Decimate", "DECIMATE")
    mod.decimate_type = "COLLAPSE"
    mod.ratio = ratio
    mod.delimit = {"MATERIAL"}
    mod.use_collapse_triangulate = True
    bpy.ops.object.modifier_apply(modifier=mod.name)

    mesh = ob.data
    out_names = [uniq_mats[p.material_index] for p in mesh.polygons]
    assert set(out_names) == set(uniq_mats), f"decimation dropped materials: {set(uniq_mats) - set(out_names)}"
    return out_names


def build_asset(
    src_root: pathlib.Path,
    dvrk_model_root: pathlib.Path | None,
    dst_rel: str,
    parts: list[PartSpec],
    mats: dict[str, bpy.types.Material],
) -> tuple[np.ndarray, np.ndarray, int, list[str]]:
    clear_scene_objects()
    name = pathlib.Path(dst_rel).stem
    assert not name[0].isdigit(), f"Collada NCName cannot start with a digit: {name}"

    used_mats: list[str] = []
    mat_to_idx: dict[str, int] = {}
    merged_face_mat_idx: list[int] = []
    bm_merged = bmesh.new()

    for part in parts:
        if part.source == "cylinder":
            _, r_s, z0_s, z1_s = part.src_rel.split(":")
            r, z0, z1 = float(r_s), float(z0_s), float(z1_s)
            bm_c = bmesh.new()
            bmesh.ops.create_cone(
                bm_c,
                cap_ends=True,
                cap_tris=True,
                segments=32,
                radius1=r,
                radius2=r,
                depth=z1 - z0,
                matrix=Matrix.Translation((0.0, 0.0, 0.5 * (z0 + z1))),
            )
            c_mesh = bpy.data.meshes.new("_cyl")
            bm_c.to_mesh(c_mesh)
            bm_c.free()
            ob = bpy.data.objects.new("_cyl", c_mesh)
            bpy.context.scene.collection.objects.link(ob)
        else:
            if part.source == "dvrk_model":
                assert dvrk_model_root is not None, (
                    f"{dst_rel} requires --dvrk-model pointing to a jhu-dvrk/dvrk_model checkout"
                )
                src_path = dvrk_model_root / "meshes" / part.src_rel
            else:
                src_path = src_root / part.src_rel
            assert src_path.is_file(), f"missing source mesh: {src_path}"
            ob = import_part_object(src_path)
        mesh = ob.data
        if part.mesh_filter is not None:
            part.mesh_filter(mesh)

        face_names = part.painter(mesh)
        assert len(face_names) == len(mesh.polygons)

        if part.target_tris is not None:
            face_names = decimate_preserving_materials(ob, face_names, part.target_tris, mats)
            mesh = ob.data

        # Ensure every polygon is a triangle before appending to bm_merged so face counts stay 1:1
        bm_part = bmesh.new()
        bm_part.from_mesh(mesh)
        bm_part.faces.ensure_lookup_table()
        # Store target material index on each face before triangulate (triangulate propagates material_index!)
        for f, mn in zip(bm_part.faces, face_names):
            if mn not in mat_to_idx:
                mat_to_idx[mn] = len(used_mats)
                used_mats.append(mn)
            f.material_index = mat_to_idx[mn]
        bmesh.ops.triangulate(bm_part, faces=bm_part.faces)
        if part.xform != I4:
            bmesh.ops.transform(bm_part, matrix=part.xform, verts=bm_part.verts)
        if part.smooth_angle is not None:
            # Weld OBJ UV/normal seam splits in meter coordinates before splitting true geometric creases
            bmesh.ops.remove_doubles(bm_part, verts=bm_part.verts, dist=1e-7)
            for f in bm_part.faces:
                f.smooth = True
            thresh = math.radians(part.smooth_angle)
            sharp_edges = [
                e for e in bm_part.edges
                if len(e.link_faces) == 2
                and (
                    e.link_faces[0].material_index != e.link_faces[1].material_index
                    or e.calc_face_angle(0.0) >= thresh
                )
            ]
            if sharp_edges:
                bmesh.ops.split_edges(bm_part, edges=sharp_edges)
        bm_part.faces.ensure_lookup_table()
        merged_face_mat_idx.extend(f.material_index for f in bm_part.faces)

        tmp_mesh = bpy.data.meshes.new("_tmp_part")
        bm_part.to_mesh(tmp_mesh)
        bm_part.free()
        bm_merged.from_mesh(tmp_mesh)
        bpy.data.meshes.remove(tmp_mesh)

        bpy.data.objects.remove(ob, do_unlink=True)
        bpy.data.meshes.remove(mesh)
        # Drop any temporary imported OBJ materials
        for m in [m for m in bpy.data.materials if m.users == 0 and m.name not in PALETTE]:
            bpy.data.materials.remove(m)

    bm_merged.faces.ensure_lookup_table()
    assert len(bm_merged.faces) == len(merged_face_mat_idx)
    out_mesh = bpy.data.meshes.new(name)
    for mn in used_mats:
        out_mesh.materials.append(mats[mn])
    for f, gi in zip(bm_merged.faces, merged_face_mat_idx):
        f.material_index = gi
    bm_merged.to_mesh(out_mesh)
    bm_merged.free()
    # Strip unused UV layers (all exported DAE materials are solid <lambert>)
    while out_mesh.uv_layers:
        out_mesh.uv_layers.remove(out_mesh.uv_layers[0])
    out_mesh.update()

    out_obj = bpy.data.objects.new(name, out_mesh)
    bpy.context.scene.collection.objects.link(out_obj)
    bpy.context.view_layer.objects.active = out_obj
    out_obj.select_set(True)

    lo, hi, tris = world_bounds_and_tris(out_obj)
    out_path = MESH_DIR / dst_rel
    out_path.parent.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.collada_export(filepath=str(out_path))
    return lo, hi, tris, used_mats


def verify_asset(
    dst_rel: str,
    lo: np.ndarray,
    hi: np.ndarray,
    tris: int,
    used_mats: list[str],
) -> None:
    path = MESH_DIR / dst_rel
    text = path.read_text(encoding="utf-8")
    name = pathlib.Path(dst_rel).stem

    assert f'<geometry id="{name}-mesh" name="{name}"' in text, f"{dst_rel}: geometry id/name mismatch"
    assert f'<node id="{name}" name="{name}"' in text, f"{dst_rel}: node id/name mismatch"
    for mn in used_mats:
        mat_id = mn.replace(" ", "_") + "-material"
        eff_id = mn.replace(" ", "_") + "-effect"
        assert f'<effect id="{eff_id}">' in text, f"{dst_rel}: missing effect {eff_id}"
        assert f'material="{mat_id}"' in text, f"{dst_rel}: material {mat_id} has zero assigned triangles"
        m = re.search(rf'<effect id="{re.escape(eff_id)}">(.*?)</effect>', text, re.S)
        assert m and "<lambert>" in m.group(1), f"{dst_rel}: {eff_id} is not <lambert>"

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.wm.collada_import(filepath=str(path))
    objs = [o for o in bpy.context.selected_objects if o.type == "MESH"]
    assert len(objs) == 1, f"{dst_rel}: expected 1 mesh on re-import, got {len(objs)}"
    lo2, hi2, tris2 = world_bounds_and_tris(objs[0])
    assert np.allclose(lo, lo2, atol=1e-5) and np.allclose(hi, hi2, atol=1e-5), (
        f"{dst_rel}: bounds drifted {lo}..{hi} -> {lo2}..{hi2}"
    )
    assert tris2 == tris, f"{dst_rel}: tri count changed {tris} -> {tris2}"


def resolve_src_dir(src_arg: pathlib.Path | None, git_ref: str | None) -> tuple[pathlib.Path, tempfile.TemporaryDirectory | None]:
    if src_arg is not None:
        assert src_arg.is_dir(), f"--src directory not found: {src_arg}"
        return src_arg, None
    if git_ref is None and (MESH_DIR / "classic/suj/tower.stl").is_file():
        return MESH_DIR, None
    ref = git_ref or "ebfb28c"
    td = tempfile.TemporaryDirectory(prefix="dvrk_stl_src_")
    tmp = pathlib.Path(td.name)
    proc = subprocess.run(
        ["git", "-C", str(REPO), "archive", ref, "meshes"],
        stdout=subprocess.PIPE,
        check=True,
    )
    subprocess.run(["tar", "-x", "-C", str(tmp)], input=proc.stdout, check=True)
    return tmp / "meshes", td


def parse_args() -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else []
    parser = argparse.ArgumentParser(description="Build multi-material Collada (.dae) meshes for dvrk_description.")
    parser.add_argument("--src", type=pathlib.Path, default=None, help="Directory mirroring meshes/ with source .stl files.")
    parser.add_argument("--git-ref", default=None, help="Git ref containing original meshes/**/*.stl (fallback: ebfb28c).")
    parser.add_argument(
        "--dvrk-model",
        type=pathlib.Path,
        default=None,
        help="Path to a checkout of jhu-dvrk/dvrk_model (with Git LFS meshes) for Si endoscope/housing & 8mm EndoWrist tools.",
    )
    parser.add_argument("--only", nargs="+", default=None, help="Optional subset of relative .dae paths to build.")
    return parser.parse_args(argv)


def main() -> None:
    if not hasattr(bpy.ops.wm, "collada_export"):
        raise RuntimeError(
            f"Blender {bpy.app.version_string} has no Collada exporter (removed in 5.0); "
            "run with Blender 4.x (e.g. Blender 4.5 LTS)."
        )
    args = parse_args()
    if args.dvrk_model is not None:
        assert (args.dvrk_model / "meshes").is_dir(), f"--dvrk-model missing meshes/: {args.dvrk_model}"
    src_root, td = resolve_src_dir(args.src, args.git_ref)
    try:
        targets = args.only or list(ASSETS)
        for t in targets:
            assert t in ASSETS, f"unknown asset: {t}"

        bpy.ops.wm.read_factory_settings(use_empty=True)
        mats = make_materials()

        built: dict[str, tuple[np.ndarray, np.ndarray, int, list[str]]] = {}
        for dst_rel in targets:
            lo, hi, tris, used_mats = build_asset(src_root, args.dvrk_model, dst_rel, ASSETS[dst_rel], mats)
            built[dst_rel] = (lo, hi, tris, used_mats)
            kb = (MESH_DIR / dst_rel).stat().st_size / 1024.0
            print(f"wrote meshes/{dst_rel:<38s} {tris:6d} tris  {kb:7.1f} KB  [{', '.join(used_mats)}]")

        print(f"\nVerifying {len(built)} Collada meshes on round-trip import...")
        for dst_rel, (lo, hi, tris, used_mats) in built.items():
            verify_asset(dst_rel, lo, hi, tris, used_mats)
        print(f"OK: all {len(built)} Collada meshes verified.")
    finally:
        if td is not None:
            td.cleanup()


if __name__ == "__main__":
    main()
