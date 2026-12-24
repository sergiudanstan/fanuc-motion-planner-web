# FANUC LR Mate 200iD — Standalone Motion-Planning Playground

[![Build and deploy](https://github.com/sergiudanstan/fanuc-motion-planner-web/actions/workflows/deploy.yml/badge.svg)](https://github.com/sergiudanstan/fanuc-motion-planner-web/actions/workflows/deploy.yml) [![Release](https://img.shields.io/github/v/release/sergiudanstan/fanuc-motion-planner-web)](https://github.com/sergiudanstan/fanuc-motion-planner-web/releases) [![MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

**[Open the interactive simulator](https://sergiudanstan.github.io/fanuc-motion-planner-web/)** · [Quick start](#quick-start) · [Verification](#build--test) · [Releases](https://github.com/sergiudanstan/fanuc-motion-planner-web/releases)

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

## Architecture

```mermaid
flowchart LR
    A[Scene and joint controls] --> B[Web Worker]
    B --> C[Forward kinematics]
    C --> D[Sphere collision checks]
    D --> E[RRT-Connect and path simplification]
    E --> F[Trajectory and diagnostic metrics]
    F --> G[Three.js viewer]
```

This is an educational browser simulation only. It does not communicate with a physical controller, execute motion, or implement certified safety functions. Collision spheres approximate the robot geometry; the planner does not validate real-world speed, torque, tooling, payload, controller limits, or personnel protection. Do not use generated trajectories as production robot commands.

## Quick Start

Requirements: Node.js 24 and npm. The lockfile fixes dependencies. Select a preset, edit joint configurations or obstacles, run the planner, and play back the resulting trajectory in the browser.

```bash
npm ci
npm run dev
```

### Build & Test

```bash
npm test          # Vitest unit tests (FK, collision primitives, planner on all preset scenes)
npm run typecheck # TypeScript strict check
npm run build     # Production build (Vite base: /fanuc-motion-planner-web/)
npm run preview   # Preview built bundle locally
npm audit         # Check known dependency advisories
```

The tests compare kinematics with a shared reference dataset and exercise collision and planner logic on the preset scenes. GitHub Actions performs tests, type checking via the build, and dependency auditing before the Pages deployment. Release archives are tied to the tagged source tree and include build provenance.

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
