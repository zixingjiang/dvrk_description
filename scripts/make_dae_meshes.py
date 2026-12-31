"""Convert dVRK STL meshes into multi-material Collada (.dae) assets.

Reads the source STL meshes (from ``meshes/`` while STLs are present, from an
explicit ``--src`` directory, or checked out from ``--git-ref``), merges rigid
assemblies that were previously split across fixed URDF links solely for
per-link coloring, assigns photo-calibrated da Vinci Classic & Si zone
materials using Collada ``<lambert>`` effects with distinct matte/metallic
conventions, exports ``meshes/**/*.dae``, and verifies every
written Collada file by re-importing it and checking bounding boxes and
``<effect>`` blocks.

Runs under Blender 4.x (4.x is required because Blender 5.0 removed Collada
import/export):

    "/Applications/Blender 4.5 LTS.app/Contents/MacOS/Blender" \\
        -b --factory-startup -P scripts/make_dae_meshes.py

    "/Applications/Blender 4.5 LTS.app/Contents/MacOS/Blender" \\
        -b --factory-startup -P scripts/make_dae_meshes.py -- \\
        --git-ref ebfb28c
"""

from __future__ import annotations

import argparse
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
    "DVRK SiWhite":     ((0.740, 0.748, 0.760), 0.0),   # Bright matte medical off-white (Si SUJ arms, Si base/carriage)
    "DVRK SiArmGray":   ((0.580, 0.592, 0.612), 0.0),   # Light cool satin gray (Si PSM/ECM arm shrouds)
    "DVRK ClassicGray": ((0.480, 0.494, 0.518), 0.0),   # Classic satin cool gray (Classic SUJ, PSM bowl, ECM caps)
    "DVRK ToolGray":    ((0.420, 0.440, 0.472), 0.0),   # Classic matte cool-gray instrument housing
    "DVRK ColumnGray":  ((0.360, 0.374, 0.396), 0.0),   # Medium matte cool gray (Si tower column, Si ECM carriage)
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

def tf(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)) -> Matrix:
    return Matrix.Translation(xyz) @ Euler(rpy, "XYZ").to_matrix().to_4x4()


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


def paint_si_roll(mesh: bpy.types.Mesh) -> list[str]:
    """Paint Si roll link: dark charcoal rotary collar + Intuitive Si cool-gray arm shroud."""
    return [
        "DVRK Charcoal" if p.center.x < 0.0135 else "DVRK SiArmGray"
        for p in mesh.polygons
    ]


def paint_si_pitch3(mesh: bpy.types.Mesh) -> list[str]:
    """Paint Si insertion spar: cool-gray spar, jet-black cannula clamp, stainless cannula."""
    bisect_mesh_planes(
        mesh,
        [((0.0506, 0.0, 0.0), (1.0, 0.0, 0.0), lambda f: f.calc_center_median().z < -0.0670)],
    )
    out: list[str] = []
    for p in mesh.polygons:
        if p.center.z < -0.0930:
            out.append("DVRK Silver")     # Tapered stainless cannula sleeve (TRUE_CROSS=0)
        elif p.center.z < -0.0670 and p.center.x > 0.0506:
            out.append("DVRK Black")      # Jet-black protruding cannula mount bracket
        else:
            out.append("DVRK SiArmGray")  # Cool-gray insertion rail spar
    return out


# ---------------------------------------------------------------------------
# Asset build specification:
#   dst_rel -> list of (src_rel, transform_matrix, painter_fn)
# ---------------------------------------------------------------------------
PI = math.pi
I4 = Matrix.Identity(4)

PartSpec = tuple[str, Matrix, Callable[[bpy.types.Mesh], list[str]]]

ASSETS: dict[str, list[PartSpec]] = {
    # ---- Classic SUJ ----
    # Merged base_link + tower_link (bakes tower_joint offset & visual Rz(-pi/2))
    "classic/suj/tower.dae": [
        (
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
    "classic/suj/lift_taller.dae":     [("classic/suj/lift_taller.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw1.dae":            [("classic/suj/yaw1.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw1_longer.dae":     [("classic/suj/yaw1_longer.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw2.dae":            [("classic/suj/yaw2.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw3_ecm.dae":        [("classic/suj/yaw3_ecm.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw3_psm.dae":        [("classic/suj/yaw3_psm.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/yaw3_psm_taller.dae": [("classic/suj/yaw3_psm_taller.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/suj/roll.dae": [
        (
            "classic/suj/roll.stl",
            I4,
            paint_parts({0: "DVRK ClassicGray", 1: "DVRK Silver"}, default="DVRK ClassicGray", expected_parts=2),
        ),
    ],

    # ---- Classic ECM ----
    "classic/ecm/base.dae": [("classic/ecm/base.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/ecm/roll.dae": [("classic/ecm/roll.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/ecm/pitch_parallel_front.dae":  [("classic/ecm/pitch_parallel_front.stl", I4, paint_solid("DVRK Black"))],
    "classic/ecm/pitch_parallel_bottom.dae": [("classic/ecm/pitch_parallel_bottom.stl", I4, paint_solid("DVRK Black"))],
    "classic/ecm/pitch_parallel_top.dae":    [("classic/ecm/pitch_parallel_top.stl", I4, paint_solid("DVRK Black"))],
    "classic/ecm/pitch_parallel_back.dae":   [("classic/ecm/pitch_parallel_back.stl", I4, paint_solid("DVRK Black"))],
    "classic/ecm/pitch_parallel_end.dae":    [("classic/ecm/pitch_parallel_end.stl", I4, paint_classic_ecm_end)],
    "classic/ecm/insertion.dae":             [("classic/ecm/insertion.stl", I4, paint_solid("DVRK Black"))],
    "classic/ecm/endoscope.dae":             [("classic/ecm/endoscope.stl", I4, paint_classic_ecm_endoscope)],

    # ---- Classic PSM ----
    "classic/psm/base.dae":                  [("classic/psm/base.stl", I4, paint_classic_psm_base)],
    "classic/psm/roll.dae":                  [("classic/psm/roll.stl", I4, paint_solid("DVRK ClassicGray"))],
    "classic/psm/pitch_parallel_back.dae":   [("classic/psm/pitch_parallel_back.stl", I4, paint_solid("DVRK Black"))],
    "classic/psm/pitch_parallel_front.dae":  [("classic/psm/pitch_parallel_front.stl", I4, paint_solid("DVRK Black"))],
    "classic/psm/pitch_parallel_bottom.dae": [("classic/psm/pitch_parallel_bottom.stl", I4, paint_solid("DVRK Black"))],
    "classic/psm/pitch_parallel_top.dae":        [("classic/psm/pitch_parallel_top.stl", I4, paint_solid("DVRK Black"))],
    "classic/psm/pitch_parallel_end_yellow.dae": [("classic/psm/pitch_parallel_end.stl", I4, paint_classic_psm_end("DVRK StripYellow"))],
    "classic/psm/pitch_parallel_end_green.dae":  [("classic/psm/pitch_parallel_end.stl", I4, paint_classic_psm_end("DVRK StripGreen"))],
    "classic/psm/pitch_parallel_end_red.dae":    [("classic/psm/pitch_parallel_end.stl", I4, paint_classic_psm_end("DVRK StripRed"))],
    "classic/psm/insertion.dae":                 [("classic/psm/insertion.stl", I4, paint_classic_psm_insertion)],

    # ---- Classic Tools (merged base + shaft into single multi-material body) ----
    "classic/tool/shaft_8mm.dae": [
        ("classic/tool/base.stl", tf((0.0, 0.0, 0.0), (0.0, 0.0, PI / 2)), paint_classic_tool_base),
        ("classic/tool/shaft_8mm.stl", tf((0.0, 0.0, 0.0396), (0.0, 0.0, PI / 2)), paint_solid("DVRK Black")),
    ],
    "classic/tool/shaft_5mm.dae": [
        ("classic/tool/base.stl", tf((0.0, 0.0, 0.0), (0.0, 0.0, PI / 2)), paint_classic_tool_base),
        ("classic/tool/shaft_5mm.stl", tf((0.0, 0.0, 0.0396), (0.0, 0.0, PI / 2)), paint_solid("DVRK Black")),
    ],
    "classic/tool/wrist_8mm/roll.dae": [
        (
            "classic/tool/wrist_8mm/roll.stl",
            I4,
            paint_parts({0: "DVRK Silver", 1: "DVRK SteelDark"}, default="DVRK Silver", expected_parts=2),
        ),
    ],
    "classic/tool/wrist_8mm/pitch.dae":     [("classic/tool/wrist_8mm/pitch.stl", I4, paint_solid("DVRK Silver"))],
    "classic/tool/wrist_8mm/yaw.dae":       [("classic/tool/wrist_8mm/yaw.stl", I4, paint_solid("DVRK Silver"))],
    "classic/tool/wrist_5mm/roll.dae":      [("classic/tool/wrist_5mm/roll.stl", I4, paint_solid("DVRK Silver"))],
    "classic/tool/wrist_5mm/pitch1.dae":    [("classic/tool/wrist_5mm/pitch1.stl", I4, paint_solid("DVRK Silver"))],
    "classic/tool/wrist_5mm/yaw1.dae":      [("classic/tool/wrist_5mm/yaw1.stl", I4, paint_solid("DVRK Silver"))],
    "classic/tool/wrist_5mm/yaw2.dae":      [("classic/tool/wrist_5mm/yaw2.stl", I4, paint_solid("DVRK Silver"))],
    "classic/tool/wrist_5mm/pitch2.dae":    [("classic/tool/wrist_5mm/pitch2.stl", I4, paint_solid("DVRK Silver"))],
    "classic/tool/gripper_sca_8mm.dae":     [("classic/tool/gripper_sca_8mm.stl", I4, paint_solid("DVRK Silver"))],
    "classic/tool/gripper_cadiere_8mm.dae": [("classic/tool/gripper_cadiere_8mm.stl", I4, paint_solid("DVRK Silver"))],
    "classic/tool/gripper_rts_5mm.dae":     [("classic/tool/gripper_rts_5mm.stl", I4, paint_solid("DVRK Silver"))],

    # ---- Classic MTM (bead-blasted machined aluminum + dark actuator housings) ----
    "classic/mtm/top_panel.dae": [("classic/mtm/top_panel.stl", I4, paint_solid("DVRK Aluminum"))],
    "classic/mtm/yaw.dae": [
        (
            "classic/mtm/yaw.stl",
            I4,
            paint_parts({0: "DVRK Aluminum", 1: "DVRK Aluminum"}, default="DVRK Aluminum", expected_parts=2),
        ),
    ],
    "classic/mtm/pitch_shoulder.dae":             [("classic/mtm/pitch_shoulder.stl", I4, paint_solid("DVRK Aluminum"))],
    "classic/mtm/pitch_elbow.dae":                [("classic/mtm/pitch_elbow.stl", I4, paint_solid("DVRK Aluminum"))],
    "classic/mtm/pitch_elbow_parallel_top.dae":   [("classic/mtm/pitch_elbow_parallel_top.stl", I4, paint_solid("DVRK Aluminum"))],
    "classic/mtm/pitch_elbow_parallel_front.dae": [("classic/mtm/pitch_elbow_parallel_front.stl", I4, paint_solid("DVRK Silver"))],
    "classic/mtm/wrist_yaw1.dae":                 [("classic/mtm/wrist_yaw1.stl", I4, paint_solid("DVRK Aluminum"))],
    "classic/mtm/wrist_pitch.dae":                [("classic/mtm/wrist_pitch.stl", I4, paint_solid("DVRK Charcoal"))],
    "classic/mtm/wrist_yaw2.dae": [
        (
            "classic/mtm/wrist_yaw2.stl",
            I4,
            paint_parts({0: "DVRK Aluminum", 1: "DVRK Silver"}, default="DVRK Aluminum", expected_parts=2),
        ),
    ],
    "classic/mtm/wrist_roll.dae": [("classic/mtm/wrist_roll.stl", I4, paint_classic_mtm_wrist_roll)],

    # ---- Si SUJ ----
    # Merged base_link (base.stl) + tower_link (tower.stl at z=+0.153)
    "si/suj/tower.dae": [
        ("si/suj/base.stl", I4, paint_solid("DVRK SlateGray")),
        ("si/suj/tower.stl", tf((0.0, 0.0, 0.153)), paint_si_suj_tower_column),
    ],
    "si/suj/lift_ecm.dae":   [("si/suj/lift_ecm.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/lift_psm12.dae": [("si/suj/lift_psm12.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/lift_psm3.dae":  [("si/suj/lift_psm3.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw0_psm3.dae":  [("si/suj/yaw0_psm3.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw1_ecm.dae":   [("si/suj/yaw1_ecm.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw1_psm12.dae": [("si/suj/yaw1_psm12.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw1_psm3.dae":  [("si/suj/yaw1_psm3.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw2_ecm.dae":   [("si/suj/yaw2_ecm.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw2_psm.dae":   [("si/suj/yaw2_psm.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw3_ecm.dae":   [("si/suj/yaw3_ecm.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw3_psm12.dae": [("si/suj/yaw3_psm12.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/suj/yaw3_psm3.dae":  [("si/suj/yaw3_psm3.stl", I4, paint_solid("DVRK SiWhite"))],

    # ---- Si PSM / ECM ----
    "si/psm_ecm/base.dae":          [("si/psm_ecm/base.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/psm_ecm/roll.dae":          [("si/psm_ecm/roll.stl", I4, paint_si_roll)],
    "si/psm_ecm/pitch1.dae":        [("si/psm_ecm/pitch1.stl", I4, paint_solid("DVRK SiArmGray"))],
    "si/psm_ecm/pitch2.dae":        [("si/psm_ecm/pitch2.stl", I4, paint_solid("DVRK SiArmGray"))],
    "si/psm_ecm/pitch3.dae":        [("si/psm_ecm/pitch3.stl", I4, paint_si_pitch3)],
    "si/psm_ecm/insertion.dae":     [("si/psm_ecm/insertion.stl", I4, paint_solid("DVRK SiWhite"))],
    "si/psm_ecm/insertion_ecm.dae": [("si/psm_ecm/insertion_ecm.stl", I4, paint_solid("DVRK ColumnGray"))],
    "si/psm_ecm/endoscope.dae":     [("si/psm_ecm/endoscope.stl", I4, paint_si_ecm_endoscope)],

    # ---- Si Tools ----
    # Merged base + shaft into single multi-material body
    "si/tool/shaft_8mm.dae": [
        (
            "si/tool/base.stl",
            tf((0.0, 0.0, 0.0), (0.0, 0.0, -PI / 2)),
            paint_parts({0: "DVRK SiBlue", 1: "DVRK SiWhite"}, default="DVRK SiBlue", expected_parts=2),
        ),
        (
            "si/tool/shaft_8mm.stl",
            tf((0.0, -0.02921, 0.04388)),
            paint_solid("DVRK Black"),
        ),
    ],
    # Merged wrist roll clevis + pitch_shaft pin
    "si/tool/wrist_8mm/roll.dae": [
        ("si/tool/wrist_8mm/roll.stl", tf((0.0, 0.0, 0.0), (0.0, 0.0, -PI / 2)), paint_solid("DVRK Silver")),
        ("si/tool/wrist_8mm/pitch_shaft.stl", tf((0.0, 0.0, 0.009), (0.0, 0.0, -PI / 2)), paint_solid("DVRK SteelDark")),
    ],
    "si/tool/wrist_8mm/pitch.dae":  [("si/tool/wrist_8mm/pitch.stl", I4, paint_solid("DVRK Silver"))],
    "si/tool/wrist_8mm/yaw.dae":    [("si/tool/wrist_8mm/yaw.stl", I4, paint_solid("DVRK Silver"))],
    "si/tool/gripper_lnd_8mm.dae":  [("si/tool/gripper_lnd_8mm.stl", I4, paint_solid("DVRK Silver"))],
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


def build_asset(
    src_root: pathlib.Path,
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

    for src_rel, xform, painter in parts:
        src_path = src_root / src_rel
        assert src_path.is_file(), f"missing source STL: {src_path}"
        bpy.ops.wm.stl_import(filepath=str(src_path))
        ob = bpy.context.selected_objects[0]
        mesh = ob.data
        face_names = painter(mesh)
        assert len(face_names) == len(mesh.polygons)

        for mn in face_names:
            if mn not in mat_to_idx:
                mat_to_idx[mn] = len(used_mats)
                used_mats.append(mn)
            merged_face_mat_idx.append(mat_to_idx[mn])

        bm_part = bmesh.new()
        bm_part.from_mesh(mesh)
        if xform != I4:
            bmesh.ops.transform(bm_part, matrix=xform, verts=bm_part.verts)

        tmp_mesh = bpy.data.meshes.new("_tmp_part")
        bm_part.to_mesh(tmp_mesh)
        bm_part.free()
        bm_merged.from_mesh(tmp_mesh)
        bpy.data.meshes.remove(tmp_mesh)

        bpy.data.objects.remove(ob, do_unlink=True)
        bpy.data.meshes.remove(mesh)

    bm_merged.faces.ensure_lookup_table()
    assert len(bm_merged.faces) == len(merged_face_mat_idx)
    out_mesh = bpy.data.meshes.new(name)
    for mn in used_mats:
        out_mesh.materials.append(mats[mn])
    for f, gi in zip(bm_merged.faces, merged_face_mat_idx):
        f.material_index = gi
    bm_merged.to_mesh(out_mesh)
    bm_merged.free()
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
    parser.add_argument("--only", nargs="+", default=None, help="Optional subset of relative .dae paths to build.")
    return parser.parse_args(argv)


def main() -> None:
    if not hasattr(bpy.ops.wm, "collada_export"):
        raise RuntimeError(
            f"Blender {bpy.app.version_string} has no Collada exporter (removed in 5.0); "
            "run with Blender 4.x (e.g. Blender 4.5 LTS)."
        )
    args = parse_args()
    src_root, td = resolve_src_dir(args.src, args.git_ref)
    try:
        targets = args.only or list(ASSETS)
        for t in targets:
            assert t in ASSETS, f"unknown asset: {t}"

        bpy.ops.wm.read_factory_settings(use_empty=True)
        mats = make_materials()

        built: dict[str, tuple[np.ndarray, np.ndarray, int, list[str]]] = {}
        for dst_rel in targets:
            lo, hi, tris, used_mats = build_asset(src_root, dst_rel, ASSETS[dst_rel], mats)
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
