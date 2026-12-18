import type { Obstacle } from '../geometry/primitives';

export type Cfg = number[];

export interface PlannerSettings {
  /** Maximum number of RRT-Connect iterations before giving up. */
  maxIterations: number;
  /** Maximum joint-space step per tree extension in radians (Euclidean norm). */
  stepSize: number;
  /** Motion validation resolution: no joint moves more than this (rad) between checked states. */
  resolution: number;
  /** Probability of sampling the opposite tree's root instead of a random state. */
  goalBias: number;
  /** Discrete motion validation resolution used while simplifying/smoothing. */
  simplifyResolution?: number;
}

export interface SimplifySettings {
  /** Number of randomized shortcut attempts. */
  shortcutIterations: number;
  /** Number of cubic B-spline smoothing passes (0 disables smoothing). */
  splineIterations: number;
}

export const DEFAULT_PLANNER_SETTINGS: PlannerSettings = {
  maxIterations: 4000,
  stepSize: 0.25,
  resolution: 0.05,
  goalBias: 0.05,
};

export const DEFAULT_SIMPLIFY_SETTINGS: SimplifySettings = {
  shortcutIterations: 250,
  splineIterations: 6,
};

export interface RRTConnectResult {
  solved: boolean;
  failure?: 'startInvalid' | 'goalInvalid' | 'maxIterations';
  /** Raw tree path from start to goal, including both endpoints. */
  path: Cfg[];
  iterations: number;
  statesChecked: number;
  timeMs: number;
  treeSizes: [number, number];
  rawCost: number;
}

export interface SimplifyResult {
  /** Simplified / smoothed polyline from start to goal. */
  waypoints: Cfg[];
  shortcutsApplied: number;
  shortcutIterationsRun: number;
  splineIterationsRun: number;
  splineAccepted: number;
  statesChecked: number;
  timeMs: number;
  cost: number;
}

export interface PlanResult {
  solved: boolean;
  failure?: 'startInvalid' | 'goalInvalid' | 'maxIterations';
  /** Raw RRT-Connect path (start/goal + tree nodes), useful for visualisation. */
  rawPath: Cfg[];
  /** Shortcut / smoothed polyline (waypoints). */
  waypoints: Cfg[];
  /** Dense, motion-validated trajectory at joint resolution (includes endpoints). */
  trajectory: Cfg[];
  iterations: number;
  plannerStatesChecked: number;
  simplifyStatesChecked: number;
  statesChecked: number;
  planningTimeMs: number;
  simplifyTimeMs: number;
  totalTimeMs: number;
  rawCost: number;
  finalCost: number;
  rawWaypointCount: number;
  waypointCount: number;
  trajectoryStates: number;
  shortcutsApplied: number;
  splineIterationsRun: number;
  splineAccepted: number;
  treeSizes: [number, number];
  /** Set when the worker caught an unexpected exception. */
  error?: string;
}

export interface PlanProgress {
  iterations: number;
  statesChecked: number;
  elapsedMs: number;
}

/** Messages from the main thread to the planning Web Worker. */
export interface PlanRequest {
  type: 'plan';
  id: number;
  start: Cfg;
  goal: Cfg;
  obstacles: Obstacle[];
  planner: PlannerSettings;
  simplify: SimplifySettings;
  floorZ?: number | null;
  /** When set, the worker re-seeds its RNG stream to this base seed before planning. */
  seed?: number;
}

/** Messages from the Web Worker back to the main thread. */
export type WorkerResponse =
  | {
      type: 'progress';
      id: number;
      progress: PlanProgress;
    }
  | {
      type: 'result';
      id: number;
      result: PlanResult;
      /** Total number of RNG draws consumed by the worker so far (diagnostic). */
      rngDraws: number;
    };

/** Joint-space Euclidean distance. */
export function cfgDistance(a: ArrayLike<number>, b: ArrayLike<number>): number {
  let sum = 0;
  for (let i = 0; i < a.length; i++) {
    const d = a[i] - b[i];
    sum += d * d;
  }
  return Math.sqrt(sum);
}

/** Joint-space path length (sum of Euclidean segment lengths). */
export function pathCost(path: Cfg[]): number {
  let total = 0;
  for (let i = 1; i < path.length; i++) total += cfgDistance(path[i - 1], path[i]);
  return total;
}

export function cloneCfg(q: ArrayLike<number>): Cfg {
  return Array.from(q);
}
