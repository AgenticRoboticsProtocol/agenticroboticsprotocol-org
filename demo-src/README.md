# Demo source

The live demo on the site sends one ARP goal to two simulated arms from different vendors.

| File | What it is |
|---|---|
| `core.js` | The station layout, the simulation wrapper, the two SDK stand-ins, the shared ARP adapter base and the two vendor adapters |
| `main.js` | The page: loading, 3D view, controls and logs |
| `tools/build_assets.py` | Builds `assets/` from MuJoCo Menagerie (simplifies visual meshes, packs them into one JSON per robot) |

## Build

```sh
npm install
npm run build                      # writes ../app.js and ../mujoco_wasm.js

git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie
pip install trimesh fast-simplification
python3 tools/build_assets.py mujoco_menagerie ..   # writes ../assets/
```

Serve the repository root with any static file server.

## What is real and what is a stand-in

- Physics is MuJoCo, the official WebAssembly build (`mujoco-js`).
- The robot models are Unitree Z1 and Franka Panda from MuJoCo Menagerie. Visual meshes are simplified; collision meshes are not simplified. The demo also changes some simulation settings at load time (listed below).
- `Z1Sdk` and `PandaSdk` are our own stand-ins. They borrow selected call names and argument order from Unitree `z1_sdk` and from `panda-py` (a community Python binding for Franka's `libfranka`), and they plan joint motion inside the simulator. They are not vendor code. Nothing here has run on a real arm.
- Each demo adapter scripts the pick-and-place steps for the demo crate. The shared `ArpAdapter` base holds the ARP side and the checks every adapter makes for `transfer_object`.
- Reachable locations are declared by hand in each adapter. `unitree/wave` is a skill made up for this demo.
- `completed` is reported only after the adapter observes the object released, inside the destination's footprint, in contact with its floor and at rest on four looks over 0.3 s, using the simulator's ground truth (pose, speed and contacts) as its perception. Returning the arm to its start pose is cleanup: if it is interrupted, the outcome stays `completed` and the detail says so.
- A cancel stops the arm in place. If the object had already been released and is observed at the destination, the outcome is `completed`; otherwise it is `cancelled`.
- Changes made so both grippers hold the demo object in simulation: the crate has a thin handle and its own contact and friction settings; the Z1 gripper torque is capped at 3 N·m; the Panda gripper servo is stiffened; `impratio` is 10.
- The object's position comes from the simulator, not from a camera.
