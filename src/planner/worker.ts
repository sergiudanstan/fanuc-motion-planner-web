import { CollisionChecker } from '../robot/collision';
import { robotKinematics } from '../robot';
import { planMotion } from './plan';
import { Rng } from './rng';
import type { PlanRequest, PlanResult, WorkerResponse } from './types';

/**
 * Planning Web Worker: owns the RNG stream and runs RRT-Connect + path
 * simplification off the main thread so the viewer stays responsive.
 */
interface WorkerScope {
  onmessage: ((event: MessageEvent<PlanRequest>) => void) | null;
  postMessage(message: WorkerResponse): void;
}

const ctx = self as unknown as WorkerScope;

let rng: Rng | null = null;
let currentSeed = 1;

function errorResult(error: string): PlanResult {
  return {
    solved: false,
    failure: 'maxIterations',
    rawPath: [],
    waypoints: [],
    trajectory: [],
    iterations: 0,
    plannerStatesChecked: 0,
    simplifyStatesChecked: 0,
    statesChecked: 0,
    planningTimeMs: 0,
    simplifyTimeMs: 0,
    totalTimeMs: 0,
    rawCost: 0,
    finalCost: 0,
    rawWaypointCount: 0,
    waypointCount: 0,
    trajectoryStates: 0,
    shortcutsApplied: 0,
    splineIterationsRun: 0,
    splineAccepted: 0,
    treeSizes: [0, 0],
    error,
  };
}

ctx.onmessage = (event: MessageEvent<PlanRequest>) => {
  const req = event.data;
  if (!req || req.type !== 'plan') return;

  // A request carrying `seed` re-seeds the RNG stream; otherwise the stream
  // continues from where the previous plan left off (a fresh sequence of
  // random samples on every replan).
  if (req.seed !== undefined || !rng) {
    if (req.seed !== undefined) currentSeed = req.seed;
    rng = new Rng(currentSeed);
  }
  const activeRng = rng;

  try {
    const checker = new CollisionChecker(robotKinematics, req.obstacles, {
      floorZ: req.floorZ === undefined ? 0 : req.floorZ,
    });
    const result = planMotion(checker, req.start, req.goal, req.planner, req.simplify, activeRng, (progress) => {
      ctx.postMessage({ type: 'progress', id: req.id, progress });
    });
    ctx.postMessage({ type: 'result', id: req.id, result, rngDraws: activeRng.drawCount });
  } catch (err) {
    // Surface unexpected failures as a "not solved" result rather than leaving
    // the main thread waiting forever.
    const message = err instanceof Error ? err.message : String(err);
    ctx.postMessage({
      type: 'result',
      id: req.id,
      rngDraws: activeRng.drawCount,
      result: errorResult(message),
    });
  }
};
