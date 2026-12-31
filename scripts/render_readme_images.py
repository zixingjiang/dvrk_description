#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = [
#     "numpy",
#     "pillow",
#     "scipy",
#     "xacrodoc",
# ]
# ///
"""Render transparent-background Cycles studio images for README.md.

Compiles the example xacros with xacrodoc, poses each robot from its companion
SRDF (or target-specific joint map), path-traces a bright neutral studio shot
plus a robot-only alpha pass in Blender 4.x Cycles (4.x is required for Collada
.dae import), and composites a soft ground shadow onto a transparent RGBA PNG
so every image blends cleanly in both light and dark themes.

Usage:
    uv run scripts/render_readme_images.py
    python scripts/render_readme_images.py --group hero --samples 32
    python scripts/render_readme_images.py --only classic --samples 128
    python scripts/render_readme_images.py --blender /path/to/blender
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

REPO = pathlib.Path(__file__).resolve().parents[1]

# ---------------------------------------------------------------------------
# Target specifications
# ---------------------------------------------------------------------------

SUJ_CLASSIC_XACRO = """<?xml version="1.0"?>
<robot name="suj-classic" xmlns:xacro="http://www.ros.org/wiki/xacro">
    <xacro:include filename="$(find dvrk_description)/urdf/classic/suj.macro.xacro"/>
    <link name="world"/>
    <xacro:suj_classic
        prefix="SUJ_"
        parent_link="world"
        include_ecm="true"
        include_psm1="true"
        include_psm2="true"
        include_psm3="true"/>
</robot>
"""

SUJ_SI_XACRO = """<?xml version="1.0"?>
<robot name="suj-si" xmlns:xacro="http://www.ros.org/wiki/xacro">
    <xacro:include filename="$(find dvrk_description)/urdf/si/suj.macro.xacro"/>
    <link name="world"/>
    <xacro:suj_si
        prefix="SUJ_"
        parent_link="world"
        include_ecm="true"
        include_psm1="true"
        include_psm2="true"
        include_psm3="true"/>
</robot>
"""

# Nice fanned pose for standalone SUJ displays (so arms spread cleanly without overlap)
SUJ_CLASSIC_POSE = {
    "SUJ_ecm_lift_joint": 0.46,
    "SUJ_ecm_yaw1_joint": -0.95,
    "SUJ_ecm_yaw2_joint": 1.95,
    "SUJ_ecm_yaw3_joint": -1.00,
    "SUJ_psm1_lift_joint": 0.08,
    "SUJ_psm1_yaw1_joint": -0.35,
    "SUJ_psm1_yaw2_joint": -0.65,
    "SUJ_psm1_yaw3_joint": -0.85,
    "SUJ_psm1_roll_joint": 0.25,
    "SUJ_psm2_lift_joint": 0.02,
    "SUJ_psm2_yaw1_joint": 0.35,
    "SUJ_psm2_yaw2_joint": 0.65,
    "SUJ_psm2_yaw3_joint": 0.85,
    "SUJ_psm2_roll_joint": -0.25,
    "SUJ_psm3_lift_joint": -0.12,
    "SUJ_psm3_yaw1_joint": 0.95,
    "SUJ_psm3_yaw2_joint": -0.60,
    "SUJ_psm3_yaw3_joint": -0.55,
    "SUJ_psm3_roll_joint": 0.25,
}

SUJ_SI_POSE = {
    "SUJ_ecm_lift_joint": 0.36,
    "SUJ_ecm_yaw1_joint": 0.68,
    "SUJ_ecm_yaw2_joint": -1.36,
    "SUJ_ecm_yaw3_joint": 0.68,
    "SUJ_psm1_lift_joint": 0.20,
    "SUJ_psm1_yaw1_joint": -0.52,
    "SUJ_psm1_yaw2_joint": -0.72,
    "SUJ_psm1_yaw3_joint": -0.85,
    "SUJ_psm2_lift_joint": 0.20,
    "SUJ_psm2_yaw1_joint": 0.52,
    "SUJ_psm2_yaw2_joint": 0.72,
    "SUJ_psm2_yaw3_joint": 0.85,
    "SUJ_psm3_lift_joint": 0.10,
    "SUJ_psm3_yaw0_joint": 1.45,
    "SUJ_psm3_yaw1_joint": 0.65,
    "SUJ_psm3_yaw2_joint": 0.48,
    "SUJ_psm3_yaw3_joint": 0.85,
}

TARGETS: dict[str, dict] = {
    # ---------------- Hero showcase (10:9, 800x720 — elevated 3/4 studio telephoto) ----------------
    "classic": {
        "group": "hero",
        "xacro": "urdf/examples/08_patient_cart_classic.urdf.xacro",
        "srdf": "urdf/examples/08_patient_cart_classic.srdf",
        "out": "images/classic.png",
        "render_res": (1000, 900),
        "output_res": (800, 720),
        "camera": {
            "azimuth_deg": 28.0,
            "elevation_deg": 18.0,
            "lens": 58.0,
            "fill": 0.88,
            "target_offset": (0.0, 0.0, -0.02),
            "floor_pad": 0.0,
            "key_size": 3.0,
        },
        "shadow": {"bias": 0.055, "blur_r": 3.5, "strength": 0.42, "max_alpha": 0.38, "fade_px": 45},
    },
    "si": {
        "group": "hero",
        "xacro": "urdf/examples/09_patient_cart_si.urdf.xacro",
        "srdf": "urdf/examples/09_patient_cart_si.srdf",
        "out": "images/si.png",
        "render_res": (1000, 900),
        "output_res": (800, 720),
        "camera": {
            "azimuth_deg": 28.0,
            "elevation_deg": 18.0,
            "lens": 58.0,
            "fill": 0.88,
            "target_offset": (0.0, 0.0, -0.02),
            "floor_pad": 0.0,
            "key_size": 3.0,
        },
        "shadow": {"bias": 0.055, "blur_r": 3.5, "strength": 0.42, "max_alpha": 0.38, "fade_px": 45},
    },
    "console": {
        "group": "hero",
        "xacro": "urdf/examples/10_surgeon_console.urdf.xacro",
        "srdf": "urdf/examples/10_surgeon_console.srdf",
        "out": "images/console.png",
        "render_res": (1000, 900),
        "output_res": (800, 720),
        "camera": {
            "azimuth_deg": 28.0,
            "elevation_deg": 18.0,
            "lens": 58.0,
            "fill": 0.86,
            "target_offset": (0.0, 0.0, -0.01),
            "floor_pad": 0.12,
            "key_size": 1.8,
        },
        "shadow": {"bias": 0.055, "blur_r": 5.0, "strength": 0.36, "max_alpha": 0.34, "fade_px": 50},
    },

    # ---------------- Arms gallery (square 640x640, uniform 52 deg / 20 deg / 62mm telephoto) ----------------
    "ecm_classic": {
        "group": "arms",
        "xacro": "urdf/examples/01_ecm_classic.urdf.xacro",
        "subargs": {"show_RCM": "false"},
        "joints": {"pitch_joint": -0.15, "insertion_joint": 0.08},
        "out": "images/ecm_classic.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "camera": {
            "azimuth_deg": 52.0,
            "elevation_deg": 20.0,
            "lens": 62.0,
            "fill": 0.84,
            "floor_pad": 0.06,
            "key_size": 1.6,
        },
        "shadow": {"bias": 0.055, "blur_r": 4.0, "strength": 0.38, "max_alpha": 0.36, "fade_px": 50},
    },
    "psm_classic": {
        "group": "arms",
        "xacro": "urdf/examples/02_psm_classic.urdf.xacro",
        "subargs": {"show_RCM": "false", "tool": "sca_8mm"},
        "joints": {"pitch_joint": -0.12, "insertion_joint": 0.08, "tool_jaw_joint": 0.40},
        "out": "images/psm_classic.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "camera": {
            "azimuth_deg": 52.0,
            "elevation_deg": 20.0,
            "lens": 62.0,
            "fill": 0.84,
            "floor_pad": 0.06,
            "key_size": 1.6,
        },
        "shadow": {"bias": 0.055, "blur_r": 4.0, "strength": 0.38, "max_alpha": 0.36, "fade_px": 50},
    },
    "suj_classic": {
        "group": "arms",
        "inline_xacro": SUJ_CLASSIC_XACRO,
        "joints": SUJ_CLASSIC_POSE,
        "out": "images/suj_classic.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "camera": {
            "azimuth_deg": 52.0,
            "elevation_deg": 20.0,
            "lens": 62.0,
            "fill": 0.84,
            "floor_pad": 0.0,
            "key_size": 2.6,
        },
        "shadow": {"bias": 0.055, "blur_r": 3.5, "strength": 0.40, "max_alpha": 0.36, "fade_px": 50},
    },
    "mtm_classic": {
        "group": "arms",
        "xacro": "urdf/examples/03_mtm_classic.urdf.xacro",
        "subargs": {"side": "left"},
        "joints": {
            "yaw_joint": 0.15,
            "pitch_shoulder_joint": 0.18,
            "pitch_elbow_joint": -0.18,
            "wrist_yaw1_joint": 0.0,
            "wrist_pitch_joint": 0.25,
            "wrist_yaw2_joint": 0.22,
            "wrist_roll_joint": 0.0,
        },
        "out": "images/mtm_classic.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "camera": {
            "azimuth_deg": 52.0,
            "elevation_deg": 20.0,
            "lens": 62.0,
            "fill": 0.84,
            "floor_pad": 0.08,
            "key_size": 1.4,
        },
        "shadow": {"bias": 0.055, "blur_r": 4.0, "strength": 0.36, "max_alpha": 0.34, "fade_px": 50},
    },
    "ecm_si": {
        "group": "arms",
        "xacro": "urdf/examples/05_ecm_si.urdf.xacro",
        "subargs": {"show_RCM": "false"},
        "joints": {"pitch_joint": -0.25, "insertion_joint": 0.10},
        "out": "images/ecm_si.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "camera": {
            "azimuth_deg": 52.0,
            "elevation_deg": 20.0,
            "lens": 62.0,
            "fill": 0.84,
            "floor_pad": 0.06,
            "key_size": 1.6,
        },
        "shadow": {"bias": 0.055, "blur_r": 4.0, "strength": 0.38, "max_alpha": 0.36, "fade_px": 50},
    },
    "psm_si": {
        "group": "arms",
        "xacro": "urdf/examples/06_psm_si.urdf.xacro",
        "subargs": {"show_RCM": "false", "tool": "lnd_8mm"},
        "joints": {"pitch_joint": -0.25, "insertion_joint": 0.10, "tool_jaw_joint": 0.40},
        "out": "images/psm_si.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "camera": {
            "azimuth_deg": 52.0,
            "elevation_deg": 20.0,
            "lens": 62.0,
            "fill": 0.84,
            "floor_pad": 0.06,
            "key_size": 1.6,
        },
        "shadow": {"bias": 0.055, "blur_r": 4.0, "strength": 0.38, "max_alpha": 0.36, "fade_px": 50},
    },
    "suj_si": {
        "group": "arms",
        "inline_xacro": SUJ_SI_XACRO,
        "joints": SUJ_SI_POSE,
        "out": "images/suj_si.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "camera": {
            "azimuth_deg": 52.0,
            "elevation_deg": 20.0,
            "lens": 62.0,
            "fill": 0.84,
            "floor_pad": 0.0,
            "key_size": 2.6,
        },
        "shadow": {"bias": 0.055, "blur_r": 3.5, "strength": 0.40, "max_alpha": 0.36, "fade_px": 50},
    },

    # ---------------- Tools gallery (uniform 45 deg diagonal 85mm macro, 640x640) ----------------
    "tool_sca_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "sca_8mm"},
        "joints": {"tool_roll_joint": -0.65, "tool_pitch_joint": 0.08, "tool_yaw_joint": 0.0, "tool_jaw_joint": 0.36},
        "out": "images/tool_sca_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.372, 0.445),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_lnd_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "lnd_8mm"},
        "joints": {"tool_roll_joint": -0.65, "tool_pitch_joint": 0.08, "tool_yaw_joint": 0.0, "tool_jaw_joint": 0.44},
        "out": "images/tool_lnd_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.372, 0.445),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_rts_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "rts_8mm"},
        "joints": {"tool_roll_joint": -0.65, "tool_pitch_joint": 0.08, "tool_yaw_joint": 0.0, "tool_jaw_joint": 0.42},
        "out": "images/tool_rts_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.372, 0.445),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_cadiere_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "cadiere_8mm"},
        "joints": {"tool_roll_joint": -0.65, "tool_pitch_joint": 0.08, "tool_yaw_joint": 0.0, "tool_jaw_joint": 0.42},
        "out": "images/tool_cadiere_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.368, 0.456),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_prograsp_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "prograsp_8mm"},
        "joints": {"tool_roll_joint": -0.65, "tool_pitch_joint": 0.08, "tool_yaw_joint": 0.0, "tool_jaw_joint": 0.40},
        "out": "images/tool_prograsp_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.368, 0.462),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_rts_5mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "rts_5mm"},
        "joints": {
            "tool_roll_joint": 0.40,
            "tool_pitch1_joint": 0.03,
            "tool_yaw1_joint": 0.03,
            "tool_yaw2_joint": 0.03,
            "tool_pitch2_joint": 0.03,
            "tool_jaw_joint": 0.46,
        },
        "out": "images/tool_rts_5mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.365, 0.450),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_mbf_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "mbf_8mm"},
        "joints": {"tool_roll_joint": -0.65, "tool_pitch_joint": 0.08, "tool_yaw_joint": 0.0, "tool_jaw_joint": 0.40},
        "out": "images/tool_mbf_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.368, 0.456),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_mcs_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "mcs_8mm"},
        "joints": {"tool_roll_joint": -0.65, "tool_pitch_joint": 0.08, "tool_yaw_joint": 0.0, "tool_jaw_joint": 0.42},
        "out": "images/tool_mcs_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.372, 0.448),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_pch_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "pch_8mm"},
        "joints": {"tool_roll_joint": -0.65, "tool_pitch_joint": 0.10, "tool_yaw_joint": 0.08},
        "out": "images/tool_pch_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.372, 0.450),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_pcs_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "pcs_8mm"},
        "joints": {"tool_roll_joint": -0.55, "tool_pitch_joint": 0.10, "tool_yaw_joint": 0.08},
        "out": "images/tool_pcs_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.372, 0.450),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_mnd_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "mnd_8mm"},
        "joints": {"tool_roll_joint": -0.65, "tool_pitch_joint": 0.08, "tool_yaw_joint": 0.0, "tool_jaw_joint": 0.44},
        "out": "images/tool_mnd_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.372, 0.448),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_msnd_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "msnd_8mm"},
        "joints": {"tool_roll_joint": -0.65, "tool_pitch_joint": 0.08, "tool_yaw_joint": 0.0, "tool_jaw_joint": 0.44},
        "out": "images/tool_msnd_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.372, 0.446),
            "key_size": 0.45,
        },
        "shadow": None,
    },
    "tool_mlca_8mm": {
        "group": "tools",
        "xacro": "urdf/examples/04_tool_classic.urdf.xacro",
        "subargs": {"tool": "mlca_8mm"},
        "joints": {"tool_roll_joint": -0.65, "tool_pitch_joint": 0.08, "tool_yaw_joint": 0.0, "tool_jaw_joint": 0.34},
        "out": "images/tool_mlca_8mm.png",
        "render_res": (800, 800),
        "output_res": (640, 640),
        "macro_tool": True,
        "camera": {
            "azimuth_deg": 24.0,
            "elevation_deg": 14.0,
            "roll_deg": -44.0,
            "lens": 85.0,
            "fill": 0.80,
            "focus_z_window": (0.368, 0.458),
            "key_size": 0.45,
        },
        "shadow": None,
    },

    # ---------------- Coordinate frames diagram (1200x800) ----------------
    "frames": {
        "group": "frames",
        "xacro": "urdf/examples/02_psm_classic.urdf.xacro",
        "subargs": {"show_RCM": "false", "tool": "cadiere_8mm"},
        "joints": {"pitch_joint": -0.22, "insertion_joint": 0.14, "tool_jaw_joint": 0.38},
        "out": "images/frames.png",
        "render_res": (1500, 1000),
        "output_res": (1200, 800),
        "draw_frames": [
            {"link": "base_link", "label": "Base", "length": 0.38, "radius": 0.0068, "label_offset": (0.04, 0.17, -0.07)},
            {"link": "RCM_link", "label": "RCM", "length": 0.115, "radius": 0.0044, "label_offset": (0.02, -0.13, 0.05)},
            {"link": "tool_ee_link", "label": "End-effector", "length": 0.085, "radius": 0.0034, "label_offset": (0.10, -0.18, -0.025)},
        ],
        "camera": {
            "azimuth_deg": 52.0,
            "elevation_deg": 20.0,
            "lens": 62.0,
            "fill": 0.76,
            "floor_pad": 0.05,
            "key_size": 1.8,
        },
        "shadow": {"bias": 0.055, "blur_r": 4.0, "strength": 0.34, "max_alpha": 0.32, "fade_px": 70},
    },
}


def _srgb_to_linear(c: float) -> float:
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


# ---------------------------------------------------------------------------
# Blender worker (runs inside Blender's embedded Python)
# ---------------------------------------------------------------------------

def _blender_worker(argv: list[str]) -> None:
    import bpy
    from bpy_extras.object_utils import world_to_camera_view
    from mathutils import Euler, Matrix, Vector

    parser = argparse.ArgumentParser()
    parser.add_argument("--urdf", required=True)
    parser.add_argument("--srdf")
    parser.add_argument("--joints-json")
    parser.add_argument("--full-out", required=True)
    parser.add_argument("--robot-out", required=True)
    parser.add_argument("--meta-out")
    parser.add_argument("--target", choices=tuple(TARGETS), required=True)
    parser.add_argument("--samples", type=int, default=128)
    args = parser.parse_args(argv)

    spec = TARGETS[args.target]
    cam_cfg = spec["camera"]
    render_res = spec["render_res"]
    is_macro = bool(spec.get("macro_tool", False))

    # Load joint positions from companion SRDF and/or explicit JSON overrides
    q_map: dict[str, float] = {}
    if args.srdf:
        sroot = ET.parse(args.srdf).getroot()
        gs = sroot.find("group_state")
        if gs is not None:
            for j in gs.findall("joint"):
                q_map[j.attrib["name"]] = float(j.attrib["value"])
    if args.joints_json:
        q_map.update(json.loads(args.joints_json))

    def tf(xyz=(0.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0)) -> Matrix:
        return Matrix.Translation(xyz) @ Euler(rpy, "XYZ").to_matrix().to_4x4()

    # Forward kinematics over the URDF tree (including mimic joints)
    root = ET.parse(args.urdf).getroot()
    link_tf: dict[str, Matrix] = {"world": Matrix.Identity(4)}
    joints = list(root.findall("joint"))
    n_links = len(root.findall("link"))
    while len(link_tf) < n_links:
        progressed = False
        for j in joints:
            p = j.find("parent").attrib["link"]
            c = j.find("child").attrib["link"]
            if p not in link_tf or c in link_tf:
                continue
            orig = j.find("origin")
            xyz = [float(v) for v in orig.attrib.get("xyz", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
            rpy = [float(v) for v in orig.attrib.get("rpy", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
            mat = tf(xyz, rpy)

            q = q_map.get(j.attrib["name"], 0.0)
            mimic = j.find("mimic")
            if mimic is not None:
                mult = float(mimic.attrib.get("multiplier", "1"))
                off = float(mimic.attrib.get("offset", "0"))
                q = q_map.get(mimic.attrib["joint"], 0.0) * mult + off

            ax_el = j.find("axis")
            ax = Vector([float(v) for v in ax_el.attrib["xyz"].split()]) if ax_el is not None else Vector((0.0, 0.0, 1.0))
            jtype = j.attrib["type"]
            if jtype in ("revolute", "continuous"):
                mat = mat @ Matrix.Rotation(q, 4, ax)
            elif jtype == "prismatic":
                mat = mat @ Matrix.Translation(ax * q)

            link_tf[c] = link_tf[p] @ mat
            progressed = True
        if not progressed:
            break

    if not hasattr(bpy.ops.wm, "collada_import"):
        raise RuntimeError(
            f"Blender {bpy.app.version_string} has no Collada importer (removed in 5.0); "
            "pass --blender pointing to Blender 4.x (e.g. Blender 4.5 LTS)."
        )

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    try:
        prefs = bpy.context.preferences.addons["cycles"].preferences
        for backend in ("METAL", "OPTIX", "CUDA"):
            try:
                prefs.compute_device_type = backend
                prefs.get_devices()
            except Exception:
                continue
            if any(d.type == backend for d in prefs.devices):
                for d in prefs.devices:
                    d.use = d.type == backend
                scene.cycles.device = "GPU"
                break
    except Exception:
        pass

    scene.cycles.samples = args.samples
    scene.cycles.use_denoising = True
    scene.render.resolution_x, scene.render.resolution_y = render_res
    scene.render.film_transparent = True
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.image_settings.color_depth = "8"
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Base Contrast"
    scene.view_settings.exposure = 0.45 if not is_macro else 0.15

    # Bright neutral studio ambient; moderated for macro shots so tiny 8mm
    # stainless-steel wrists and charcoal shafts keep crisp directional shading
    scene.world = bpy.data.worlds.new("World")
    scene.world.use_nodes = True
    bg = scene.world.node_tree.nodes["Background"]
    if is_macro:
        bg.inputs["Color"].default_value = (0.50, 0.51, 0.53, 1.0)
        bg.inputs["Strength"].default_value = 0.38
    else:
        bg.inputs["Color"].default_value = (0.62, 0.63, 0.65, 1.0)
        bg.inputs["Strength"].default_value = 0.85

    # Import unique Collada (.dae) meshes once and instance them with their embedded materials
    mesh_cache: dict[str, list[tuple[object, Matrix]]] = {}
    placed_objects: list[object] = []

    for link in root.findall("link"):
        lname = link.attrib["name"]
        if lname not in link_tf:
            continue
        m_link = link_tf[lname]
        for idx, vis in enumerate(link.findall("visual")):
            mesh_el = vis.find("geometry/mesh")
            if mesh_el is None:
                continue
            orig = vis.find("origin")
            xyz = [float(v) for v in orig.attrib.get("xyz", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
            rpy = [float(v) for v in orig.attrib.get("rpy", "0 0 0").split()] if orig is not None else [0.0, 0.0, 0.0]
            m_vis = m_link @ tf(xyz, rpy)

            fn = mesh_el.attrib["filename"].replace("file://", "")
            scale = [float(v) for v in mesh_el.attrib.get("scale", "1 1 1").split()]
            s_mat = Matrix.Diagonal((*scale, 1.0))

            if fn not in mesh_cache:
                before = set(bpy.data.objects)
                bpy.ops.wm.collada_import(filepath=fn)
                entries = []
                for obj in [o for o in bpy.data.objects if o not in before]:
                    if obj.type == "MESH":
                        mesh = obj.data
                        if len(mesh.polygons) > 0:
                            mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
                        entries.append((mesh, obj.matrix_world.copy()))
                    bpy.data.objects.remove(obj)
                mesh_cache[fn] = entries

            for k, (mdata, mloc) in enumerate(mesh_cache[fn]):
                obj = bpy.data.objects.new(f"{lname}_{idx}_{k}", mdata)
                obj.matrix_world = m_vis @ s_mat @ mloc
                mod = obj.modifiers.new("EdgeSplit", "EDGE_SPLIT")
                mod.use_edge_angle = True
                mod.split_angle = math.radians(32.0)
                scene.collection.objects.link(obj)
                placed_objects.append(obj)

    # Optionally add crisp 3D RGB coordinate frames for the REP-103 reference diagram
    frame_label_world: list[tuple[str, Vector]] = []
    if spec.get("draw_frames"):
        def make_axis_mat(name: str, rgb: tuple[float, float, float]):
            mat = bpy.data.materials.new(name)
            mat.use_nodes = True
            bsdf = mat.node_tree.nodes["Principled BSDF"]
            lin = tuple(_srgb_to_linear(c) for c in rgb)
            bsdf.inputs["Base Color"].default_value = (*lin, 1.0)
            bsdf.inputs["Roughness"].default_value = 0.50
            bsdf.inputs["Metallic"].default_value = 0.0
            if "Specular IOR Level" in bsdf.inputs:
                bsdf.inputs["Specular IOR Level"].default_value = 0.0
            if "Coat Weight" in bsdf.inputs:
                bsdf.inputs["Coat Weight"].default_value = 0.0
            return mat

        axis_mats = [
            make_axis_mat("AxisX", (0.82, 0.16, 0.16)),
            make_axis_mat("AxisY", (0.14, 0.62, 0.22)),
            make_axis_mat("AxisZ", (0.14, 0.36, 0.84)),
        ]
        origin_mat = make_axis_mat("AxisOrigin", (0.88, 0.72, 0.18))

        axis_rotations = [
            Matrix.Rotation(math.pi / 2.0, 4, "Y"),   # +Z cylinder -> +X
            Matrix.Rotation(-math.pi / 2.0, 4, "X"),  # +Z cylinder -> +Y
            Matrix.Identity(4),                       # +Z cylinder -> +Z
        ]

        for fspec in spec["draw_frames"]:
            lname = fspec["link"]
            if lname not in link_tf:
                continue
            M = link_tf[lname]
            L = fspec["length"]
            r = fspec["radius"]
            cone_h = min(L * 0.22, r * 4.5)
            shaft_l = L - cone_h

            # Origin sphere
            bpy.ops.mesh.primitive_uv_sphere_add(segments=24, ring_count=16, radius=r * 1.45)
            sph = bpy.context.active_object
            sph.data.materials.append(origin_mat)
            sph.matrix_world = M
            placed_objects.append(sph)

            for ax_idx, (rot, amat) in enumerate(zip(axis_rotations, axis_mats)):
                # Shaft cylinder
                bpy.ops.mesh.primitive_cylinder_add(vertices=28, radius=r, depth=shaft_l)
                cyl = bpy.context.active_object
                cyl.data.materials.append(amat)
                cyl.matrix_world = M @ rot @ Matrix.Translation((0.0, 0.0, shaft_l * 0.5))
                placed_objects.append(cyl)

                # Arrowhead cone
                bpy.ops.mesh.primitive_cone_add(vertices=28, radius1=r * 2.1, radius2=0.0, depth=cone_h)
                cone = bpy.context.active_object
                cone.data.materials.append(amat)
                cone.matrix_world = M @ rot @ Matrix.Translation((0.0, 0.0, shaft_l + cone_h * 0.5))
                placed_objects.append(cone)

            off = Vector(fspec["label_offset"])
            frame_label_world.append((fspec["label"], M.translation + off))

    # Gather world-space vertices for tight auto-framing
    depsgraph = bpy.context.evaluated_depsgraph_get()
    all_pts: list[Vector] = []
    focus_pts: list[Vector] = []
    z_win = cam_cfg.get("focus_z_window")

    for obj in placed_objects:
        eval_obj = obj.evaluated_get(depsgraph)
        mesh = eval_obj.to_mesh()
        mat = obj.matrix_world
        step = max(1, len(mesh.vertices) // 600)
        for i in range(0, len(mesh.vertices), step):
            w = mat @ mesh.vertices[i].co
            all_pts.append(w)
            if z_win is None or (z_win[0] <= w.z <= z_win[1]):
                focus_pts.append(w)
        eval_obj.to_mesh_clear()

    if not focus_pts:
        focus_pts = all_pts

    # Setup camera
    cam_data = bpy.data.cameras.new("Cam")
    cam_data.lens = cam_cfg["lens"]
    cam_data.sensor_width = 36.0
    cam_data.clip_start = 0.002
    cam_data.clip_end = 100.0
    cam = bpy.data.objects.new("Cam", cam_data)
    scene.collection.objects.link(cam)
    scene.camera = cam

    aspect = render_res[0] / render_res[1]
    fov_x = 2.0 * math.atan((cam_data.sensor_width * 0.5) / cam_data.lens)
    fov_y = 2.0 * math.atan(math.tan(fov_x * 0.5) / aspect)
    tan_x = math.tan(fov_x * 0.5)
    tan_y = math.tan(fov_y * 0.5)

    if "eye" in cam_cfg and "target" in cam_cfg:
        eye = Vector(cam_cfg["eye"])
        tgt = Vector(cam_cfg["target"])
        forward = (tgt - eye).normalized()
        cam_rot = forward.to_track_quat("-Z", "Y").to_matrix().to_4x4()
    else:
        az = math.radians(cam_cfg["azimuth_deg"])
        el = math.radians(cam_cfg["elevation_deg"])
        # Direction from target to camera eye
        view_dir = Vector((math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))).normalized()
        forward = -view_dir
        cam_rot = forward.to_track_quat("-Z", "Y").to_matrix().to_4x4()
        if roll_deg := cam_cfg.get("roll_deg", 0.0):
            cam_rot = cam_rot @ Matrix.Rotation(math.radians(roll_deg), 4, "Z")

        right = Vector(cam_rot.col[0][:3]).normalized()
        up = Vector(cam_rot.col[1][:3]).normalized()
        back = Vector(cam_rot.col[2][:3]).normalized()  # points toward camera

        xs = [p.dot(right) for p in focus_pts]
        ys = [p.dot(up) for p in focus_pts]
        zs = [p.dot(back) for p in focus_pts]

        cx = 0.5 * (min(xs) + max(xs))
        cy = 0.5 * (min(ys) + max(ys))
        cz = 0.5 * (min(zs) + max(zs))
        tgt = right * cx + up * cy + back * cz

        # Iterative tight perspective distance fit so every focus point lies within `fill` of frame
        fill = cam_cfg.get("fill", 0.84)
        dist = max(max(xs) - min(xs), max(ys) - min(ys), 0.05) * 1.5
        for _ in range(10):
            eye_try = tgt + back * dist
            max_nx, max_ny = 0.0, 0.0
            for p in focus_pts:
                rel = p - eye_try
                depth = max(-rel.dot(back), 1e-4)
                nx = abs(rel.dot(right)) / (depth * tan_x)
                ny = abs(rel.dot(up)) / (depth * tan_y)
                if nx > max_nx:
                    max_nx = nx
                if ny > max_ny:
                    max_ny = ny
            scale_factor = max(max_nx, max_ny) / fill
            dist *= max(0.5, min(2.0, scale_factor))
            # Re-center target in NDC space so margins are symmetric on all four sides
            ndc_xs = [(p - (tgt + back * dist)).dot(right) / (max(-(p - (tgt + back * dist)).dot(back), 1e-4) * tan_x) for p in focus_pts]
            ndc_ys = [(p - (tgt + back * dist)).dot(up) / (max(-(p - (tgt + back * dist)).dot(back), 1e-4) * tan_y) for p in focus_pts]
            shift_x = 0.5 * (min(ndc_xs) + max(ndc_xs))
            shift_y = 0.5 * (min(ndc_ys) + max(ndc_ys))
            tgt = tgt + right * (shift_x * dist * tan_x * 0.5) + up * (shift_y * dist * tan_y * 0.5)

        if off := cam_cfg.get("target_offset"):
            tgt = tgt + Vector(off)
        eye = tgt + back * dist

    cam.location = eye
    cam.rotation_euler = cam_rot.to_euler()

    # Lighting rig oriented with camera horizontal heading
    min_z = min(p.z for p in all_pts)
    floor_z = cam_cfg.get("floor_z", min_z - cam_cfg.get("floor_pad", 0.0))

    rig = bpy.data.objects.new("Rig", None)
    scene.collection.objects.link(rig)
    rig.location = (tgt.x, tgt.y, tgt.z if is_macro else floor_z)
    rig.rotation_euler = (0.0, 0.0, math.atan2(forward.y, forward.x))

    # Scale studio lighting rig proportionally to subject distance so shadows & highlights stay consistent
    rig_scale = max(0.35, min(1.5, (eye - tgt).length / 3.2))
    floor = None
    if spec.get("shadow") is not None:
        bpy.ops.mesh.primitive_plane_add(size=6.0 * rig_scale, location=(tgt.x, tgt.y, floor_z))
        floor = bpy.context.active_object
        floor.is_shadow_catcher = True

    if is_macro:
        # Crisp directional studio lighting centered directly on the tool tip (`tgt`)
        s = 0.30
        e_scale = s * s
        lights = [
            ("Key", (-1.1 * s, -1.6 * s, 3.2 * s), (0.0, 0.0, 0.0), 680.0 * e_scale, 0.42, (1.0, 1.0, 1.0), True),
            ("Fill", (-2.4 * s, 2.2 * s, 0.8 * s), (0.0, 0.0, 0.0), 110.0 * e_scale, 0.65, (0.97, 0.98, 1.0), False),
            ("Rim", (1.8 * s, -1.2 * s, 2.0 * s), (0.0, 0.0, 0.0), 210.0 * e_scale, 0.35, (1.0, 1.0, 1.0), False),
        ]
    else:
        s = rig_scale
        e_scale = s * s
        lights = [
            ("Key", (-1.1 * s, -1.4 * s, 4.4 * s), (0.0, 0.0, 0.4 * s), 760.0 * e_scale, cam_cfg["key_size"], (1.0, 1.0, 1.0), True),
            ("Fill", (-2.6 * s, 2.4 * s, 1.8 * s), (0.0, 0.0, 0.5 * s), 180.0 * e_scale, 3.0 * s, (0.97, 0.98, 1.0), False),
            ("Rim", (1.9 * s, -1.5 * s, 2.5 * s), (0.0, 0.0, 0.5 * s), 170.0 * e_scale, 1.8 * s, (1.0, 1.0, 1.0), False),
        ]

    for name, loc, l_tgt, energy, size, color, cast_shadow in lights:
        ld = bpy.data.lights.new(name, "AREA")
        ld.energy = energy
        ld.size = size
        ld.color = color
        ld.use_shadow = cast_shadow
        lo = bpy.data.objects.new(name, ld)
        lo.parent = rig
        lo.location = loc
        lo.rotation_euler = (Vector(l_tgt) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
        lo.visible_camera = False
        scene.collection.objects.link(lo)

    # Save projected 2D coordinates for any frame labels
    if args.meta_out:
        bpy.context.view_layer.update()
        labels_2d = []
        for text, wpt in frame_label_world:
            co = world_to_camera_view(scene, cam, wpt)
            labels_2d.append({"label": text, "u": float(co.x), "v": float(1.0 - co.y)})
        pathlib.Path(args.meta_out).write_text(json.dumps({"labels": labels_2d}))

    # Pass 1: full scene (robot + shadow catcher if enabled)
    scene.render.filepath = args.full_out
    bpy.ops.render.render(write_still=True)

    # Pass 2: robot only (when shadow compositing is active)
    if floor is not None:
        floor.hide_render = True
        scene.render.filepath = args.robot_out
        bpy.ops.render.render(write_still=True)
    else:
        shutil.copy2(args.full_out, args.robot_out)


# ---------------------------------------------------------------------------
# Host driver (compiles xacro, calls Blender, composites transparent RGBA PNG)
# ---------------------------------------------------------------------------

def _find_blender(explicit: str | None) -> str:
    if explicit:
        return explicit
    if env := os.environ.get("BLENDER"):
        return env
    mac_v4 = sorted(glob.glob("/Applications/Blender 4*.app/Contents/MacOS/Blender"), reverse=True)
    if mac_v4:
        return mac_v4[0]
    if found := shutil.which("blender"):
        return found
    mac_any = sorted(glob.glob("/Applications/Blender*.app/Contents/MacOS/Blender"), reverse=True)
    if mac_any:
        return mac_any[0]
    raise FileNotFoundError("Blender not found; pass --blender /path/to/blender or set BLENDER.")


def _resize_float(arr, size: tuple[int, int]):
    import numpy as np
    from PIL import Image

    im = Image.fromarray(arr.astype(np.float32), mode="F")
    return np.asarray(im.resize(size, Image.Resampling.LANCZOS), dtype=np.float32)


def _composite_transparent(
    full_path: pathlib.Path,
    robot_path: pathlib.Path,
    out_path: pathlib.Path,
    output_res: tuple[int, int],
    shadow_cfg: dict | None,
) -> None:
    import numpy as np
    from PIL import Image, ImageFilter
    from scipy.ndimage import distance_transform_edt

    rob = np.asarray(Image.open(robot_path).convert("RGBA"), dtype=np.float32) / 255.0
    h, w = rob.shape[:2]
    rob_rgb = rob[..., :3]
    rob_a = rob[..., 3]

    if shadow_cfg is not None:
        full = np.asarray(Image.open(full_path).convert("RGBA"), dtype=np.float32) / 255.0
        bg_mask = rob_a < 0.02
        sh_raw = np.where(bg_mask, full[..., 3], 0.0)
        bias = shadow_cfg["bias"]
        sh_clean = np.clip((sh_raw - bias) / (1.0 - bias), 0.0, 1.0)

        _, nearest_idx = distance_transform_edt(~bg_mask, return_indices=True)
        sh_filled = sh_clean[nearest_idx[0], nearest_idx[1]]

        sh_im = Image.fromarray(np.clip(sh_filled * 255.0, 0, 255).astype(np.uint8), mode="L")
        sh_blur = np.asarray(sh_im.filter(ImageFilter.GaussianBlur(radius=shadow_cfg["blur_r"])), dtype=np.float32) / 255.0

        fp = shadow_cfg["fade_px"]
        y = np.arange(h, dtype=np.float32)
        x = np.arange(w, dtype=np.float32)
        fy = np.minimum(np.clip(y / fp, 0.0, 1.0), np.clip((h - 1 - y) / fp, 0.0, 1.0))
        fx = np.minimum(np.clip(x / fp, 0.0, 1.0), np.clip((w - 1 - x) / fp, 0.0, 1.0))
        fade = (fy * fy * (3.0 - 2.0 * fy))[:, None] * (fx * fx * (3.0 - 2.0 * fx))[None, :]

        sh_a = np.clip(sh_blur * shadow_cfg["strength"] * fade, 0.0, shadow_cfg["max_alpha"])
        sh_a = np.where(sh_a < 1.0 / 255.0, 0.0, sh_a)

        out_pm = rob_rgb * rob_a[..., None]
        out_a = rob_a + sh_a * (1.0 - rob_a)
    else:
        out_pm = rob_rgb * rob_a[..., None]
        out_a = rob_a

    # Downsample in premultiplied alpha space to avoid edge fringing
    a_rs = np.clip(_resize_float(out_a, output_res), 0.0, 1.0)
    pm_rs = np.stack([np.clip(_resize_float(out_pm[..., c], output_res), 0.0, 1.0) for c in range(3)], axis=-1)
    pm_rs = np.minimum(pm_rs, a_rs[..., None])

    valid = a_rs >= (0.5 / 255.0)
    rgb_rs = np.zeros_like(pm_rs)
    rgb_rs[valid] = np.clip(pm_rs[valid] / a_rs[valid, None], 0.0, 1.0)
    a_rs = np.where(valid, a_rs, 0.0)

    rgba = np.zeros((output_res[1], output_res[0], 4), dtype=np.uint8)
    rgba[..., :3] = np.round(rgb_rs * 255.0).astype(np.uint8)
    rgba[..., 3] = np.round(a_rs * 255.0).astype(np.uint8)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(rgba, mode="RGBA").save(out_path, optimize=True, compress_level=9)


def _overlay_frame_labels(img_path: pathlib.Path, meta_path: pathlib.Path) -> None:
    from PIL import Image, ImageDraw, ImageFont

    meta = json.loads(meta_path.read_text())
    labels = meta.get("labels", [])
    if not labels:
        return

    im = Image.open(img_path).convert("RGBA")
    w, h = im.size
    overlay = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)

    font_candidates = [
        "/System/Library/Fonts/HelveticaNeue.ttc",
        "/System/Library/Fonts/Helvetica.ttc",
        "/System/Library/Fonts/SFNS.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    ]
    font_path = next((p for p in font_candidates if os.path.exists(p)), None)
    font = ImageFont.truetype(font_path, 24) if font_path else ImageFont.load_default()
    legend_font = ImageFont.truetype(font_path, 17) if font_path else ImageFont.load_default()

    # Subtle translucent labels (clean minimal typography, legible in light and dark themes)
    for item in labels:
        text = item["label"]
        cx = int(round(item["u"] * w))
        cy = int(round(item["v"] * h))
        bbox = draw.textbbox((0, 0), text, font=font)
        tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
        pad_x, pad_y = 11, 6
        rx0 = max(12, min(w - tw - 2 * pad_x - 12, cx - tw // 2 - pad_x))
        ry0 = max(12, min(h - th - 2 * pad_y - 12, cy - th // 2 - pad_y))
        rx1 = rx0 + tw + 2 * pad_x
        ry1 = ry0 + th + 2 * pad_y
        draw.rounded_rectangle(
            [rx0, ry0, rx1, ry1],
            radius=6,
            fill=(255, 255, 255, 215),
        )
        draw.text((rx0 + pad_x - bbox[0], ry0 + pad_y - bbox[1]), text, font=font, fill=(36, 41, 47, 255))

    # Minimal axis color legend in the bottom-right corner
    legend_items = [("X", (206, 48, 48, 255)), ("Y", (40, 158, 58, 255)), ("Z", (42, 98, 212, 255))]
    pill_w, pill_h = 156, 32
    lx0, ly0 = w - pill_w - 24, h - pill_h - 20
    draw.rounded_rectangle(
        [lx0, ly0, lx0 + pill_w, ly0 + pill_h],
        radius=6,
        fill=(255, 255, 255, 215),
    )
    cursor_x = lx0 + 16
    for axis_name, col in legend_items:
        draw.ellipse([cursor_x, ly0 + 10, cursor_x + 11, ly0 + 21], fill=col)
        draw.text((cursor_x + 16, ly0 + 6), axis_name, font=legend_font, fill=(36, 41, 47, 255))
        cursor_x += 46

    composed = Image.alpha_composite(im, overlay)
    composed.save(img_path, optimize=True, compress_level=9)


def main(argv: list[str]) -> None:
    if "--blender-worker" in argv:
        idx = argv.index("--blender-worker")
        _blender_worker(argv[idx + 1 :])
        return

    import xacrodoc

    parser = argparse.ArgumentParser(description="Render transparent Cycles README images for dvrk_description.")
    parser.add_argument("--only", choices=tuple(TARGETS), nargs="+", help="Render specific target(s).")
    parser.add_argument("--group", choices=("hero", "arms", "tools", "frames", "all"), default="all", help="Target group to render.")
    parser.add_argument("--samples", type=int, default=128, help="Cycles samples per pass (default: 128).")
    parser.add_argument("--blender", help="Path to the Blender executable.")
    args = parser.parse_args(argv)

    blender = _find_blender(args.blender)
    if args.only:
        selected = args.only
    elif args.group == "all":
        selected = list(TARGETS)
    else:
        selected = [k for k, v in TARGETS.items() if v["group"] == args.group]

    with tempfile.TemporaryDirectory(prefix="dvrk_readme_render_") as tmp:
        tmp_dir = pathlib.Path(tmp)
        for key in selected:
            spec = TARGETS[key]
            urdf_path = tmp_dir / f"{key}.urdf"
            full_path = tmp_dir / f"{key}_full.png"
            robot_path = tmp_dir / f"{key}_robot.png"
            meta_path = tmp_dir / f"{key}_meta.json"
            out_path = REPO / spec["out"]

            if "inline_xacro" in spec:
                xacrodoc.packages.look_in([str(REPO)])
                doc = xacrodoc.XacroDoc.from_string(spec["inline_xacro"], subargs=spec.get("subargs", {}))
            else:
                doc = xacrodoc.XacroDoc.from_file(REPO / spec["xacro"], subargs=spec.get("subargs", {}))
            doc.to_urdf_file(urdf_path)

            cmd = [
                blender,
                "--background",
                "--python-exit-code",
                "1",
                "--python",
                str(pathlib.Path(__file__).resolve()),
                "--",
                "--blender-worker",
                "--urdf",
                str(urdf_path),
                "--full-out",
                str(full_path),
                "--robot-out",
                str(robot_path),
                "--target",
                key,
                "--samples",
                str(args.samples),
            ]
            if "srdf" in spec:
                cmd += ["--srdf", str(REPO / spec["srdf"])]
            if "joints" in spec:
                cmd += ["--joints-json", json.dumps(spec["joints"])]
            if spec.get("draw_frames"):
                cmd += ["--meta-out", str(meta_path)]

            for attempt in range(2):
                res = subprocess.run(cmd)
                if res.returncode == 0:
                    break
                if res.returncode < 0 and attempt == 0:
                    print(f"Blender terminated by signal {-res.returncode} on {key}; retrying once...", file=sys.stderr)
                    continue
                raise subprocess.CalledProcessError(res.returncode, cmd)

            _composite_transparent(full_path, robot_path, out_path, spec["output_res"], spec.get("shadow"))
            if spec.get("draw_frames") and meta_path.exists():
                _overlay_frame_labels(out_path, meta_path)
            print(f"Wrote {out_path.relative_to(REPO)} ({out_path.stat().st_size // 1024} KB)")


if __name__ == "__main__":
    main(sys.argv[1:])
