# Third-party notices

In the upstream training repository, portions of `src/blinkmimic/` and `tools/` come from [supermimic_vibed](https://github.com/zita-ch/supermimic_vibed)
(Chong Zhang) and [InstantTrack](https://github.com/Huy-Quang-Dao/instantTrack) (Huy-Quang-Dao), used under their MIT
Licenses, reproduced below.

## Dex adaptation

The training core is based on BlinkMimic commit `d264658`. The Dex robot and deployment integration
comes from the existing Dex-SuperMimic worktree. The bundled robot assets derive from
`Tienkung_Dex_Model_All` at revision `451ff84b0e62ffce7d3156ef2eddfa1a2f7a8236`.
The upstream training manifest `assets/dex_evt/model.json` records the source URDF path and hash.
The deployment package includes the [asset modifications and URDF provenance](../bundle/robot_assets/CHANGES.md),
the [OpenAtom Open Hardware License, Version 1.0](../bundle/robot_assets/LICENSE) and
the [100K release provenance](../release/provenance.json).

[Dex-Retarget](https://github.com/luckylhf/Dex-Retarget) provides the upstream human-motion conversion and kinematic quality assessment.

## InstantTrack

```
MIT License

Copyright (c) 2026 Huy-Quang-Dao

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

## supermimic_vibed

```
MIT License

Copyright (c) 2026 ETH Zurich, Chong Zhang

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

## Dependencies and data

The upstream training project installs mjlab, MuJoCo, MuJoCo Warp, NVIDIA Warp, PyTorch, matplotlib and Pillow
from their respective distributions under their own licenses. This deployment package includes offline simulation
wheels in `packages/`. Its pinned runtime dependencies are listed in [requirements.txt](../requirements.txt).
LAFAN1 motions are obtained separately from Ubisoft La Forge under CC BY-NC-ND 4.0. Files derived from LAFAN1
retain their source-specific terms.

Local processing and publication of LAFAN-derived material follow the original dataset license and any separately
obtained authorization. Sharing adapted material requires separate authorization under the license's NoDerivatives
condition. [LAFAN1 official license](https://github.com/ubisoft/ubisoft-laforge-animation-dataset/blob/master/license.txt)

The bundled GBTC replay fixture is derived from video converted to Dex robot motion. Human inputs, converted motions, videos and model weights retain the terms applicable to their sources.

## BONES-SEED attribution

Training data includes Motion Data by Bones Studio. Use of the underlying dataset is subject to the BONES Motion
Capture Dataset License Agreement. [Bones Studio](https://bones.studio/) · [BONES-SEED license](https://bones.studio/info/seed-license)

Obtain BONES-SEED directly from the publisher and accept its dataset license. Eligibility, attribution, data extractability
and distribution conditions apply to dataset use and resulting models, software and experiment reports. The upstream training repository describes
aggregate training results and supplies training code. Raw BONES-SEED motions, dataset metadata and local training
exports remain in the user's data workspace. [Official dataset](https://huggingface.co/datasets/bones-studio/seed)
