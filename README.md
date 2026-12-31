# dVRK Description

Unofficial URDF descriptions for the [da Vinci Research Kit (dVRK)](https://github.com/jhu-dvrk) surgical robots (Classic & Si).

<table width="100%">
  <thead>
    <tr>
      <th width="33%" align="center">Classic Patient Cart</th>
      <th width="33%" align="center">Si Patient Cart</th>
      <th width="33%" align="center">Surgeon Console</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td width="33%" align="center">
        <a href="images/classic.png"><img src="images/classic.png" alt="Classic Patient Cart" width="100%"></a>
      </td>
      <td width="33%" align="center">
        <a href="images/si.png"><img src="images/si.png" alt="Si Patient Cart" width="100%"></a>
      </td>
      <td width="33%" align="center">
        <a href="images/console.png"><img src="images/console.png" alt="Surgeon Console" width="100%"></a>
      </td>
    </tr>
  </tbody>
</table>

Compared with [dvrk_model](https://github.com/jhu-dvrk/dvrk_model):
- Standalone URDF/xacro (no ROS launch or RViz dependencies).
- High-poly Classic meshes from [dvrk_env](https://github.com/WPI-AIM/dvrk_env), multi-material `.dae` visuals, and mimic-joint parallel linkages.
- [REP-103](#coordinate-frames) frames with mesh alignment and tool naming fixes.

## Disclaimer
- Kinematics and dynamics parameters (especially inertials) are approximate.
- Only low-poly meshes are available for the Si generation.

## Contents

| Component | Description | Classic | Si |
|-|-|-|-|
| ECM | Endoscopic Camera Manipulator | [`urdf/classic/ecm.macro.xacro`](urdf/classic/ecm.macro.xacro) | [`urdf/si/ecm.macro.xacro`](urdf/si/ecm.macro.xacro) |
| PSM | Patient Side Manipulator | [`urdf/classic/psm.macro.xacro`](urdf/classic/psm.macro.xacro) | [`urdf/si/psm.macro.xacro`](urdf/si/psm.macro.xacro) |
| SUJ | Setup Joints | [`urdf/classic/suj.macro.xacro`](urdf/classic/suj.macro.xacro) | [`urdf/si/suj.macro.xacro`](urdf/si/suj.macro.xacro) |
| MTM | Master Tool Manipulator (shared) | [`urdf/classic/mtm.macro.xacro`](urdf/classic/mtm.macro.xacro) | — |
| Tools | `sca_8mm`, `cadiere_8mm`, `rts_5mm`, `lnd_8mm` | [`urdf/classic/tool.macro.xacro`](urdf/classic/tool.macro.xacro) | [`urdf/si/tool.macro.xacro`](urdf/si/tool.macro.xacro) |

### Arms

<table width="100%">
  <thead>
    <tr>
      <th width="12%" align="center"></th>
      <th width="22%" align="center">ECM</th>
      <th width="22%" align="center">PSM</th>
      <th width="22%" align="center">SUJ</th>
      <th width="22%" align="center">MTM</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td align="center">Classic</td>
      <td align="center"><a href="images/ecm_classic.png"><img src="images/ecm_classic.png" alt="ECM Classic" width="100%"></a></td>
      <td align="center"><a href="images/psm_classic.png"><img src="images/psm_classic.png" alt="PSM Classic" width="100%"></a></td>
      <td align="center"><a href="images/suj_classic.png"><img src="images/suj_classic.png" alt="SUJ Classic" width="100%"></a></td>
      <td align="center"><a href="images/mtm_classic.png"><img src="images/mtm_classic.png" alt="MTM Classic" width="100%"></a></td>
    </tr>
    <tr>
      <td align="center">Si</td>
      <td align="center"><a href="images/ecm_si.png"><img src="images/ecm_si.png" alt="ECM Si" width="100%"></a></td>
      <td align="center"><a href="images/psm_si.png"><img src="images/psm_si.png" alt="PSM Si" width="100%"></a></td>
      <td align="center"><a href="images/suj_si.png"><img src="images/suj_si.png" alt="SUJ Si" width="100%"></a></td>
      <td align="center"></td>
    </tr>
  </tbody>
</table>

### Tools

<table width="100%">
  <thead>
    <tr>
      <th width="25%" align="center">8mm Small Clip Applier (Classic)</th>
      <th width="25%" align="center">8mm Cadiere Forceps (Classic)</th>
      <th width="25%" align="center">5mm Round Tip Scissors (Classic)</th>
      <th width="25%" align="center">8mm Large Needle Driver (Si)</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td align="center"><a href="images/tool_sca_classic.png"><img src="images/tool_sca_classic.png" alt="8mm Small Clip Applier" width="100%"></a></td>
      <td align="center"><a href="images/tool_cadiere_classic.png"><img src="images/tool_cadiere_classic.png" alt="8mm Cadiere Forceps" width="100%"></a></td>
      <td align="center"><a href="images/tool_rts_classic.png"><img src="images/tool_rts_classic.png" alt="5mm Round Tip Scissors" width="100%"></a></td>
      <td align="center"><a href="images/tool_lnd_si.png"><img src="images/tool_lnd_si.png" alt="8mm Large Needle Driver" width="100%"></a></td>
    </tr>
  </tbody>
</table>

## Coordinate Frames

Follows [REP-103](https://www.ros.org/reps/rep-0103.html) (right-handed, joint axes along `+Z`):
- **Base & RCM**: `+X` forward, `+Y` left, `+Z` up
- **End-effector**: `+Z` forward, `+X` right, `+Y` down

<p align="center">
  <a href="images/frames.png"><img src="images/frames.png" alt="REP-103 Coordinate Frames" width="75%"></a>
</p>

## Usage

Compile with [xacrodoc](https://github.com/adamheins/xacrodoc) (see [`urdf/examples`](urdf/examples) for all compositions):

```shell
xacrodoc urdf/examples/02_psm_classic.urdf.xacro -o psm.urdf tool:=cadiere_8mm color:=green
xacrodoc urdf/examples/08_patient_cart_classic.urdf.xacro -o classic.urdf
```

Preview with [rv](https://github.com/zixingjiang/robot-viewer):

```shell
rv urdf/examples/08_patient_cart_classic.urdf.xacro
rv urdf/examples/09_patient_cart_si.urdf.xacro
rv urdf/examples/10_surgeon_console.urdf.xacro
```

> [!IMPORTANT]
> Disable [`merge_fixed_joints`](https://isaac-sim.github.io/IsaacLab/main/source/how-to/import_new_asset.html#using-urdf-importer) when converting URDF to USD for Isaac Lab so virtual frames (`RCM_link`, `ee_link`) are preserved.

## Acknowledgements

Built on [dvrk_model](https://github.com/jhu-dvrk/dvrk_model) (JHU) and [dvrk_env](https://github.com/WPI-AIM/dvrk_env) (WPI-AIM).

## License

[MIT](LICENSE)
