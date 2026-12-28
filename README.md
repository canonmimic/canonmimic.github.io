# CanonMimic project page

Project page of "CanonMimic: A Canonical Interface for Zero-Shot Motion Tracking on Unseen Humanoids".

CanonMimic is a cross-embodiment policy for humanoid whole-body motion tracking that works zero-shot on robots it never trained on.

Page: https://canonmimic.github.io/ . Paper: https://arxiv.org/abs/2612.17317 .

Gaoxiang Zhao*, Geng Chen*, Lingjie Liu. University of Pennsylvania. *Equal contribution.

- `index.html`: the page.
- `static/`: its videos, pictures and font.
- `build-your-own-robot/`: the interactive demo. Physics, retargeting and the policy run in the visitor's browser.
- `MANIFEST.json`: sha256 and size of every file.

To run it locally: `python3 -m http.server 8000` in this folder, then open http://localhost:8000/ . The demo does not load from `file://`.

## Credits

Motion Data by Bones Studio (https://bones.studio/). Training data includes Motion Data by Bones Studio. Use of the underlying dataset is subject to the BONES Motion Capture Dataset License Agreement.

The robot models belong to their makers and are under their makers' licences.

All robots are shown in simulation, except the Unitree G1 in the real-robot film.
