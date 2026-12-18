import type { Obstacle } from '../geometry/primitives';
import { degToRad } from '../robot/math';
import type { Cfg } from '../planner/types';

export interface ScenePreset {
  id: string;
  name: string;
  description: string;
  /** Default start configuration in radians. */
  start: Cfg;
  /** Default goal configuration in radians. */
  goal: Cfg;
  /** World Z of the ground plane (null disables floor collision). */
  floorZ: number | null;
  obstacles: Obstacle[];
}

function degCfg(d1: number, d2: number, d3: number, d4: number, d5: number, d6: number): Cfg {
  return [degToRad(d1), degToRad(d2), degToRad(d3), degToRad(d4), degToRad(d5), degToRad(d6)];
}

export const SCENE_PRESETS: readonly ScenePreset[] = [
  {
    id: 'table-pick',
    name: 'Table Pick',
    description: 'Reach across a worktable and clear a central partition wall between two pick stations.',
    start: degCfg(-42, 22, -12, 0, -68, 0),
    goal: degCfg(42, 22, -12, 0, -68, 0),
    floorZ: 0,
    obstacles: [
      {
        id: 'table-top',
        name: 'Worktable',
        type: 'cuboid',
        center: [0.46, 0.0, 0.14],
        halfExtents: [0.22, 0.42, 0.02],
        rotation: [0, 0, 0],
        color: '#5b6b7a',
      },
      {
        id: 'table-divider',
        name: 'Center Divider',
        type: 'cuboid',
        center: [0.46, 0.0, 0.34],
        halfExtents: [0.20, 0.02, 0.18],
        rotation: [0, 0, 0],
        color: '#d97757',
      },
      {
        id: 'table-pillar-l',
        name: 'Fixture Post L',
        type: 'capsule',
        a: [0.58, -0.34, 0.16],
        b: [0.58, -0.34, 0.46],
        radius: 0.03,
        color: '#64748b',
      },
      {
        id: 'table-pillar-r',
        name: 'Fixture Post R',
        type: 'capsule',
        a: [0.58, 0.34, 0.16],
        b: [0.58, 0.34, 0.46],
        radius: 0.03,
        color: '#64748b',
      },
    ],
  },
  {
    id: 'shelf',
    name: 'Shelf Reach',
    description: 'Extract the arm from the lower shelf bay and navigate into the upper shelf bay.',
    start: degCfg(-18, 28, -22, 0, -20, 0),
    goal: degCfg(18, -8, 28, 0, -30, 0),
    floorZ: 0,
    obstacles: [
      {
        id: 'shelf-bottom',
        name: 'Lower Shelf',
        type: 'cuboid',
        center: [0.56, 0.0, 0.20],
        halfExtents: [0.16, 0.34, 0.015],
        rotation: [0, 0, 0],
        color: '#64748b',
      },
      {
        id: 'shelf-middle',
        name: 'Middle Shelf',
        type: 'cuboid',
        center: [0.56, 0.0, 0.60],
        halfExtents: [0.16, 0.34, 0.015],
        rotation: [0, 0, 0],
        color: '#d97757',
      },
      {
        id: 'shelf-top',
        name: 'Top Shelf',
        type: 'cuboid',
        center: [0.56, 0.0, 0.96],
        halfExtents: [0.16, 0.34, 0.015],
        rotation: [0, 0, 0],
        color: '#64748b',
      },
      {
        id: 'shelf-left',
        name: 'Left Upright',
        type: 'cuboid',
        center: [0.56, -0.34, 0.58],
        halfExtents: [0.16, 0.015, 0.38],
        rotation: [0, 0, 0],
        color: '#475569',
      },
      {
        id: 'shelf-right',
        name: 'Right Upright',
        type: 'cuboid',
        center: [0.56, 0.34, 0.58],
        halfExtents: [0.16, 0.015, 0.38],
        rotation: [0, 0, 0],
        color: '#475569',
      },
      {
        id: 'shelf-back',
        name: 'Back Panel',
        type: 'cuboid',
        center: [0.72, 0.0, 0.58],
        halfExtents: [0.012, 0.35, 0.38],
        rotation: [0, 0, 0],
        color: '#334155',
      },
    ],
  },
  {
    id: 'cage',
    name: 'Safety Cage',
    description: 'Thread the manipulator through vertical guard bars and suspended sensor pods.',
    start: degCfg(-65, 18, 5, 0, -55, 0),
    goal: degCfg(65, 18, 5, 0, -55, 0),
    floorZ: 0,
    obstacles: [
      {
        id: 'cage-bar-1',
        name: 'Guard Bar Front-L',
        type: 'capsule',
        a: [0.38, -0.22, 0.04],
        b: [0.38, -0.22, 0.86],
        radius: 0.032,
        color: '#e07a5f',
      },
      {
        id: 'cage-bar-2',
        name: 'Guard Bar Front-R',
        type: 'capsule',
        a: [0.38, 0.22, 0.04],
        b: [0.38, 0.22, 0.86],
        radius: 0.032,
        color: '#e07a5f',
      },
      {
        id: 'cage-bar-top',
        name: 'Top Crossbar',
        type: 'capsule',
        a: [0.38, -0.26, 0.86],
        b: [0.38, 0.26, 0.86],
        radius: 0.03,
        color: '#94a3b8',
      },
      {
        id: 'cage-pod-center',
        name: 'Center Sensor Pod',
        type: 'sphere',
        center: [0.44, 0.0, 0.54],
        radius: 0.095,
        color: '#38bdf8',
      },
      {
        id: 'cage-pod-low',
        name: 'Lower Bollard',
        type: 'sphere',
        center: [0.46, 0.0, 0.22],
        radius: 0.085,
        color: '#f59e0b',
      },
    ],
  },
  {
    id: 'box',
    name: 'Bin / Box Transfer',
    description: 'Lift out of a walled tote bin and place into an adjacent drop zone.',
    start: degCfg(-24, 20, -6, 0, -78, 0),
    goal: degCfg(34, 24, -18, 0, -64, 0),
    floorZ: 0,
    obstacles: [
      {
        id: 'bin-floor',
        name: 'Bin Base',
        type: 'cuboid',
        center: [0.50, -0.22, 0.12],
        halfExtents: [0.15, 0.15, 0.015],
        rotation: [0, 0, 0],
        color: '#475569',
      },
      {
        id: 'bin-wall-front',
        name: 'Bin Wall Front',
        type: 'cuboid',
        center: [0.64, -0.22, 0.23],
        halfExtents: [0.015, 0.15, 0.10],
        rotation: [0, 0, 0],
        color: '#d97757',
      },
      {
        id: 'bin-wall-back',
        name: 'Bin Wall Back',
        type: 'cuboid',
        center: [0.36, -0.22, 0.23],
        halfExtents: [0.015, 0.15, 0.10],
        rotation: [0, 0, 0],
        color: '#d97757',
      },
      {
        id: 'bin-wall-left',
        name: 'Bin Wall Left',
        type: 'cuboid',
        center: [0.50, -0.36, 0.23],
        halfExtents: [0.15, 0.015, 0.10],
        rotation: [0, 0, 0],
        color: '#d97757',
      },
      {
        id: 'bin-wall-right',
        name: 'Bin Wall Right',
        type: 'cuboid',
        center: [0.50, -0.08, 0.23],
        halfExtents: [0.15, 0.015, 0.10],
        rotation: [0, 0, 0],
        color: '#d97757',
      },
      {
        id: 'drop-pedestal',
        name: 'Drop Pedestal',
        type: 'cuboid',
        center: [0.44, 0.28, 0.14],
        halfExtents: [0.12, 0.12, 0.02],
        rotation: [0, 0, 0.25],
        color: '#38bdf8',
      },
    ],
  },
  {
    id: 'empty',
    name: 'Empty Workspace',
    description: 'Obstacle-free workspace for testing joint limits or building custom scenes.',
    start: degCfg(-45, 10, 10, 0, -45, 0),
    goal: degCfg(60, 20, -10, 30, -35, -45),
    floorZ: 0,
    obstacles: [],
  },
];

export function cloneObstacles(obstacles: readonly Obstacle[]): Obstacle[] {
  return obstacles.map((o) => {
    if (o.type === 'sphere') return { ...o, center: [...o.center] };
    if (o.type === 'capsule') return { ...o, a: [...o.a], b: [...o.b] };
    return { ...o, center: [...o.center], halfExtents: [...o.halfExtents], rotation: [...o.rotation] };
  });
}

export function getPresetById(id: string): ScenePreset {
  return SCENE_PRESETS.find((p) => p.id === id) ?? SCENE_PRESETS[0];
}
