# TFCL-Gripper sources and licensing

This notice covers original contributions in the TFCL-Gripper directory.

| Material | Origin | Licence for original contributions |
|---|---|---|
| Mechanical design, CAD generator, section data, STEP and STL files | TF-Gripper base from [force_gripper.step](../cad/force_gripper.step) at 16331e4. Finger profile and mount geometry adapted from the lab’s V9 assembly. The TPU extrusion and fork slot were revised together. | [CERN-OHL-S-2.0](LICENSES/CERN-OHL-S-2.0.txt) |
| Host software and firmware in code/, plus cad/verify.py | Lab gripper firmware and drivers with a new explicit-port reader and tests | [MIT](LICENSES/MIT.txt) |
| Guides and CAD renders | TFCL-Gripper build documentation | [CC BY 4.0](LICENSES/CC-BY-4.0.txt) |

## Hardware source

The selected hardware licence is CERN-OHL-S-2.0. The preferred editable source includes [build.py](cad/build.py), the [rib profile](cad/finray_profile.json) and the original STEP linked above. See the [rebuild instructions](README.md) and [assembly guide](BUILD.md). Keep these materials together with this notice and the licence text.

When conveying a product, give each recipient the complete source or notify them of its source location. Convey modified covered source under the same licence, retaining applicable notices and documenting the changes and date. Sections 3 and 4 govern these obligations. Section 7 addresses patent rights. The hardware source is available in the [TFCL-Gripper directory](https://github.com/Shua-Kang/force_gripper_hardware/tree/main/TFCL-Gripper).

## Third-party material

These licences do not grant rights to third-party designs, drawings, branding, dependencies or files outside this directory. The [original project](https://force-gripper.github.io/) and the [FlexiTac project](https://flexitac.github.io/) provide background. The FlexiTac firmware is fetched separately from [upstream](https://github.com/FlexiTac/FlexiTac_Hardware_Repo) and remains subject to its own terms.
