# Third-party components

| Component | Used for | Licence |
|---|---|---|
| MuJoCo (`mujoco-js` WebAssembly build), Google DeepMind | Physics simulation (`mujoco_wasm.js`, unmodified) | Apache-2.0, see `licenses/MuJoCo-Apache-2.0.txt` |
| three.js | 3D rendering (bundled in `app.js`) | MIT, see `licenses/three-MIT.txt` |
| Unitree Z1 model, MuJoCo Menagerie | Robot model (`assets/z1/`), modified | BSD-3-Clause, see `assets/z1/LICENSE.txt` and `assets/z1/NOTICE.txt` |
| Franka Panda model, MuJoCo Menagerie | Robot model (`assets/panda/`), modified | Apache-2.0, see `assets/panda/LICENSE.txt` and `assets/panda/NOTICE.txt` |

Changes to the robot models, made by `demo-src/tools/build_assets.py` and at load time by `demo-src/core.js`: visual meshes simplified and converted to binary STL, mesh files renamed, all meshes packed into one JSON file per robot, a tool-centre site added, the keyframe removed, `impratio` set to 10, the Z1 gripper torque capped and the Panda gripper servo stiffened. Collision meshes are not simplified.

The SDK stand-ins in `demo-src/core.js` are original code. They borrow selected call names from Unitree `z1_sdk` (BSD-3-Clause) and from `panda-py` (Apache-2.0, a community project) and `libfranka` (Apache-2.0); no code from those projects is included.
Unitree and Franka are named to identify the robot models. This project is not affiliated with or endorsed by either company.
