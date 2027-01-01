# Third-Party Notices

This repository incorporates derived meshes and kinematic definitions from the following upstream open-source projects.

## `jhu-dvrk/dvrk_model`

- **Source:** https://github.com/jhu-dvrk/dvrk_model (commit `8554378`)
- **Derived assets:**
  - Si USM/PSM/ECM arm meshes (`meshes/arms/Si/`) converted to multi-material `.dae` under `meshes/si/{usm,psm,ecm}/`
  - 8mm EndoWrist wrists (`roll`, `wrist_0091`, `wrist_0093`, `wrist_0100`, `wrist_0107`, `wrist_0112`) and 12 instrument tips under `meshes/tool/`
  - Si instrument housing (`housing_Si`) and shaft (`roll_4670`) merged into `meshes/tool/si/shaft_{8mm,5mm}.dae`
  - Si straight endoscope (`Si_straight`) converted to `meshes/si/ecm/endoscope.dae`
  - Baseline URDF/kinematic parameters for Classic & Si arms, SUJ, and MTM

### Upstream License

```text
MIT License

Copyright (c) 2024-2026 Johns Hopkins University

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

### Upstream CAD Disclaimer (Intuitive Surgical, Inc.)

Reproduced from `jhu-dvrk/dvrk_model`:

> Some of the instrument models were created using models provided by Intuitive Surgical, Inc. They are provided "as is", without warranty of any kind, express or implied, including but not limited to the warranties of merchantability, fitness for a particular purpose and noninfringement. In no event shall the authors or copyright holders be liable for any claim, damages or other liability, whether in an action of contract, tort or otherwise, arising from, out of or in connection with the design or the use or other dealings in these instrument models.

## `WPI-AIM/dvrk_env`

- **Source:** https://github.com/WPI-AIM/dvrk_env
- **Derived assets:** High-poly Classic arm, SUJ, MTM, and 5mm instrument meshes converted to multi-material `.dae` under `meshes/classic/`.
- **License:** No standalone license file is provided in the upstream repository.
