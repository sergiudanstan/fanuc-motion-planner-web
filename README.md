# FANUC LR Mate 200iD — Standalone Motion-Planning Playground

An original **Vite + TypeScript + Three.js** browser motion-planning playground for the **FANUC LR Mate 200iD** (6-DOF industrial manipulator), inspired by [VAMP Web](https://zkingston.com/vamp-web/). All kinematics, sphere-based collision checking, RRT-Connect planning, and path simplification run natively in TypeScript inside a Web Worker.

## Features

- **Exact URDF Forward Kinematics**: Link origins, joint axes, limits, and `tool0`/`base` frames transcribed directly from the ROS-Industrial `fanuc_lrmate200id_support` URDF macro.
- **3D Visualisation (Three.js)**: STL meshes for all 7 links (`base_link`–`link_6`), Z-up orbit camera, ground grid, shadow lighting, start/goal ghost overlays, all-states trajectory ghosts, `tool0` path curve, and toggleable collision-sphere overlay with adjustable opacities.
- **Sphere-Approximated Collision Checking**: Robot link spheres checked against **sphere**, **cuboid** (with arbitrary RPY orientation), and **capsule** obstacles, plus non-adjacent self-collision, floor plane (`z = 0`), and URDF joint limits.
- **RRT-Connect + Path Simplification (Web Worker)**:
  - Bidirectional RRT-Connect with configurable max iterations, step size, motion-validation resolution, and goal bias.
  - Randomized shortcutting and cubic B-spline smoothing passes.
  - Runs off the main thread in a dedicated Web Worker with live state-check and timing metrics, deterministic RNG reset, and optional **Rapid Replan** on obstacle or joint edits.
- **Interactive Scenes & Obstacle Editing**:
  - 5 preset scenes: **Table Pick**, **Shelf Reach**, **Safety Cage**, **Bin / Box Transfer**, and **Empty Workspace**.
  - **Random Valid Goal** sampler, Start/Goal joint sliders in degrees with live collision status, and interactive 3D `TransformControls` gizmo (move/rotate) + numeric fields to add, edit, or delete obstacles.
- **Trajectory Playback**: Play/pause, reset, loop, speed multiplier, frame scrubber, and linear joint interpolation toggle.

## Quick Start

```bash
npm install
npm run dev
```

### Build & Test

```bash
npm test          # Vitest unit tests (FK, collision primitives, planner on all preset scenes)
npm run typecheck # TypeScript strict check
npm run build     # Production build (Vite base: /fanuc-motion-planner-web/)
npm run preview   # Preview built bundle locally
```

## Project Structure

```
src/
  geometry/primitives.ts   # Sphere, cuboid (OBB), capsule collision primitives
  robot/                   # URDF model, FK, sphere approximation, CollisionChecker
  planner/                 # PRNG, RRT-Connect, shortcut + B-spline simplify, Web Worker
  scenes/presets.ts        # 5 preset benchmark scenes
  viewer/SceneViewer.ts    # Three.js Z-up 3D viewer, STL loader, TransformControls gizmo
  ui/AppController.ts      # vamp-web-style control panel & playback controller
  main.ts                  # Application entry point
public/meshes/lrmate200id/ # FANUC LR Mate 200iD STL meshes + ROS-Industrial BSD-3 license
tests/                     # Vitest test suites (kinematics, collision, planner)
```

## Credits & Licenses

- **App code**: MIT License (see [LICENSE](./LICENSE)).
- **Inspiration**: Inspired by **VAMP** (*Vector-Accelerated Motion Planning*, Kavraki Lab, Rice University — [github.com/KavrakiLab/vamp](https://github.com/KavrakiLab/vamp) & [zkingston.com/vamp-web](https://zkingston.com/vamp-web/)). All code in this repository is written from scratch in TypeScript.
- **Robot model & STL meshes**: Derived from **ROS-Industrial `fanuc`** (`fanuc_lrmate200id_support`), licensed under the BSD-3-Clause license (retained in `public/meshes/lrmate200id/LICENSE-fanuc_lrmate200id_support.txt`).
- **Trademarks**: FANUC and LR Mate are trademarks of FANUC Corporation. This is an independent educational project and is not affiliated with or endorsed by FANUC or the Kavraki Lab.
