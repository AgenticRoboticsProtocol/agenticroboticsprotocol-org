# Agentic Robotics Protocol (ARP)

A draft open contract for giving robots goals. The aim: one goal format that any robot can accept through its own adapter, which translates the goal into calls to that robot's SDK or middleware and reports the outcome. Draft 0.1 is demonstrated on two simulated arms from different vendors.

**Status: Draft 0.1.** Two demo adapters run in a browser simulation (Unitree Z1, Franka Panda) against our own stand-ins for the vendor SDKs. Nothing has run on real hardware or on vendor code yet. Not a safety certification. Not affiliated with or endorsed by Unitree or Franka Robotics.

- Site and live demo: https://agenticroboticsprotocol.org/ (English and 中文; use the language button, or open https://agenticroboticsprotocol.org/?lang=zh)
- Demo source: [`demo-src/`](demo-src/)
- Third-party components: [`THIRD_PARTY.md`](THIRD_PARTY.md)

## The idea in one screen

```
program or AI agent
        │   one goal format
        ▼
   ARP contract        discover · invoke · enforce · verify (optional)
        │
  ┌─────┴─────┐
adapter A   adapter B   one per robot; translates goals into SDK or middleware calls
  │           │
robot A     robot B
```

- **Discover**: the robot declares its skills, limits and reachable places.
- **Invoke**: the program sends a goal, not motion commands. The adapter and robot carry it out and report the outcome.
- **Enforce**: limits are declared up front, and an adapter declines a goal outside them before issuing motion. The demo checks skill version, object class, payload, destination and reach.
- **Verify** (optional): an independent check of the physical result.

Skills come in two kinds, declared in one format: **standard skills** that mean the same on every robot (`transfer_object` is the first), and **vendor skills**, which are adapter-defined extras.

ARP is designed to sit on what exists: messages over MCP, adapters on ROS 2 or vendor SDKs. The demo calls its adapters directly in the page.

## Repository layout

| Path | Contents |
|---|---|
| `index.html`, `app.js`, `mujoco_wasm.js`, `assets/` | The site, served by GitHub Pages |
| `demo-src/` | Source of the demo and how to rebuild it |
| `licenses/`, `assets/*/LICENSE.txt`, `assets/*/NOTICE.txt` | Licence texts and change notices for third-party components |
