import type { CollisionChecker } from '../robot/collision';
import type { Rng } from './rng';
import { planRRTConnect } from './rrtConnect';
import { simplifyPath } from './simplify';
import type {
  Cfg,
  PlanProgress,
  PlanResult,
  PlannerSettings,
  SimplifySettings,
} from './types';

const now = (): number => (typeof performance !== 'undefined' ? performance.now() : Date.now());

/**
 * Full planning pipeline: RRT-Connect followed by path shortcutting,
 * greedy cleanup, optional cubic B-spline smoothing and dense resampling.
 */
export function planMotion(
  checker: CollisionChecker,
  start: ArrayLike<number>,
  goal: ArrayLike<number>,
  planner: PlannerSettings,
  simplify: SimplifySettings,
  rng: Rng,
  onProgress?: (progress: PlanProgress) => void,
): PlanResult {
  const tStart = now();
  const rrt = planRRTConnect(checker, start, goal, planner, rng, onProgress);
  const rawPath = rrt.path;
  const rawCost = rrt.rawCost;

  if (!rrt.solved) {
    const totalTimeMs = now() - tStart;
    return {
      solved: false,
      failure: rrt.failure,
      rawPath: [],
      waypoints: [],
      trajectory: [],
      iterations: rrt.iterations,
      plannerStatesChecked: rrt.statesChecked,
      simplifyStatesChecked: 0,
      statesChecked: rrt.statesChecked,
      planningTimeMs: rrt.timeMs,
      simplifyTimeMs: 0,
      totalTimeMs,
      rawCost: 0,
      finalCost: 0,
      rawWaypointCount: 0,
      waypointCount: 0,
      trajectoryStates: 0,
      shortcutsApplied: 0,
      splineIterationsRun: 0,
      splineAccepted: 0,
      treeSizes: rrt.treeSizes,
    };
  }

  const simStats = { states: 0 };
  const sim = simplifyPath(checker, rawPath, simplify, rng, planner.resolution, simStats);
  const totalTimeMs = now() - tStart;

  const waypoints: Cfg[] = sim.waypoints;
  const trajectory: Cfg[] = sim.trajectory;

  return {
    solved: true,
    rawPath,
    waypoints,
    trajectory,
    iterations: rrt.iterations,
    plannerStatesChecked: rrt.statesChecked,
    simplifyStatesChecked: sim.statesChecked,
    statesChecked: rrt.statesChecked + sim.statesChecked,
    planningTimeMs: rrt.timeMs,
    simplifyTimeMs: sim.timeMs,
    totalTimeMs,
    rawCost,
    finalCost: sim.cost,
    rawWaypointCount: rawPath.length,
    waypointCount: waypoints.length,
    trajectoryStates: trajectory.length,
    shortcutsApplied: sim.shortcutsApplied,
    splineIterationsRun: sim.splineIterationsRun,
    splineAccepted: sim.splineAccepted,
    treeSizes: rrt.treeSizes,
  };
}
