# dVRK Description

Unofficial URDF descriptions and meshes for the [da Vinci Research Kit (dVRK)](https://github.com/jhu-dvrk) surgical robots (Classic and Si generations).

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

Compared with the [official dVRK description](https://github.com/jhu-dvrk/dvrk_model):
- URDF/xacro only, without ROS launch files or RViz configs.
- High-poly Classic meshes from [dvrk_env](https://github.com/WPI-AIM/dvrk_env), improved colors, and simulated parallel linkages via mimic joints.
- [REP-103 compliant](#coordinate-frames), with fixes for misaligned meshes and misnamed tools.

## Disclaimer
- Kinematics and dynamics parameters (especially inertials) are approximate.
- For the Si generation, only low-poly meshes are available so far.

## Contents

| Component | Description | Classic | Si |
|-|-|-|-|
| ECM | Endoscopic Camera Manipulator | [`urdf/classic/ecm.macro.xacro`](urdf/classic/ecm.macro.xacro) | [`urdf/si/ecm.macro.xacro`](urdf/si/ecm.macro.xacro) |
| PSM | Patient Side Manipulator | [`urdf/classic/psm.macro.xacro`](urdf/classic/psm.macro.xacro) | [`urdf/si/psm.macro.xacro`](urdf/si/psm.macro.xacro) |
| SUJ | Setup Joints | [`urdf/classic/suj.macro.xacro`](urdf/classic/suj.macro.xacro) | [`urdf/si/suj.macro.xacro`](urdf/si/suj.macro.xacro) |
| MTM | Master Tool Manipulator (shared by Classic and Si) | [`urdf/classic/mtm.macro.xacro`](urdf/classic/mtm.macro.xacro) | — |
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

Coordinate frames follow [REP-103](https://www.ros.org/reps/rep-0103.html) (right-handed, all joint axes aligned with +Z):
- Base frame: X forward, Y left, Z up
- RCM frame: same orientation as base frame
- End-effector frame: Z forward, X right, Y down

<p align="center">
  <a href="images/frames.png"><img src="images/frames.png" alt="REP-103 Coordinate Frames" width="75%"></a>
</p>

## Usage

See [`urdf/examples`](urdf/examples) for single-arm, cross-generation, and full-system compositions.

Compile a xacro to URDF with [xacrodoc](https://github.com/adamheins/xacrodoc) (or ROS `xacro`):

```shell
xacrodoc urdf/examples/02_psm_classic.urdf.xacro -o psm.urdf tool:=cadiere_8mm color:=DaVinciLightBlue
xacrodoc urdf/examples/08_patient_cart_classic.urdf.xacro -o classic.urdf
```

Preview directly with [rv](https://github.com/zixingjiang/robot-viewer):

```shell
rv urdf/examples/08_patient_cart_classic.urdf.xacro
rv urdf/examples/09_patient_cart_si.urdf.xacro
rv urdf/examples/10_surgeon_console.urdf.xacro
```

> [!IMPORTANT]
> When converting URDF to USD for Isaac Lab, turn off [`merge_fixed_joints`](https://isaac-sim.github.io/IsaacLab/main/source/how-to/import_new_asset.html#using-urdf-importer); otherwise virtual frames (`RCM_link`, `ee_link`) will be stripped from the generated USD.

## Acknowledgements

- [dvrk_model](https://github.com/jhu-dvrk/dvrk_model) by the Johns Hopkins University dVRK team.
- [dvrk_env](https://github.com/WPI-AIM/dvrk_env) by the WPI-AIM lab.

## License

Released under the [MIT License](LICENSE).
