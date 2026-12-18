import type { CollisionChecker } from '../robot/collision';
import type { Rng } from './rng';
import {
  cfgDistance,
  pathCost,
  type Cfg,
  type SimplifyResult,
  type SimplifySettings,
} from './types';

const now = (): number => (typeof performance !== 'undefined' ? performance.now() : Date.now());

/** Remove consecutive duplicate configurations. */
export function dedupePath(path: Cfg[], eps = 1e-9): Cfg[] {
  const out: Cfg[] = [];
  for (const q of path) {
    const cfg = Array.from(q);
    if (out.length === 0 || cfgDistance(out[out.length - 1], cfg) > eps) out.push(cfg);
  }
  if (out.length === 0 && path.length > 0) out.push(Array.from(path[0]));
  return out;
}

/**
 * Uniform clamped cubic B-spline through `control`.
 *
 * The curve uses the uniform cubic B-spline basis
 *   C_i(t) = [ (1-t)^3 Q_i + (3t^3 - 6t^2 + 4) Q_{i+1}
 *              + (-3t^3 + 3t^2 + 3t + 1) Q_{i+2} + t^3 Q_{i+3} ] / 6
 * with first and last control points repeated three times so the curve starts
 * exactly at control[0], ends exactly at control[n-1] and stays inside the
 * convex hull of the control polygon (hence inside the joint limits).
 * Returns a polyline of `samples` points along the curve.
 */
export function cubicBSplinePolyline(control: Cfg[], samples: number): Cfg[] {
  const n = control.length;
  if (n <= 1) return control.map((c) => c.slice());
  if (n === 2) return resamplePolyline([control[0], control[1]], 1, samples);

  const dof = control[0].length;
  const Q: Cfg[] = [
    control[0], control[0], control[0],
    ...control.slice(1, n - 1),
    control[n - 1], control[n - 1], control[n - 1],
  ];
  const segmentCount = Q.length - 3; // n + 1 segments
  const count = Math.max(2, Math.floor(samples));
  const out: Cfg[] = [];
  const perSegment = Math.max(1, Math.ceil((count - 1) / segmentCount));

  for (let i = 0; i < segmentCount; i++) {
    const q0 = Q[i], q1 = Q[i + 1], q2 = Q[i + 2], q3 = Q[i + 3];
    for (let s = 0; s < perSegment; s++) {
      // Include s = 0, exclude s = perSegment (that is the next segment's t=0).
      const t = s / perSegment;
      if (i === 0 && s === 0) {
        out.push(control[0].slice());
        continue;
      }
      const t2 = t * t;
      const t3 = t2 * t;
      const b0 = (1 - t) * (1 - t) * (1 - t) / 6;
      const b1 = (3 * t3 - 6 * t2 + 4) / 6;
      const b2 = (-3 * t3 + 3 * t2 + 3 * t + 1) / 6;
      const b3 = t3 / 6;
      const p: Cfg = new Array<number>(dof);
      for (let j = 0; j < dof; j++) p[j] = b0 * q0[j] + b1 * q1[j] + b2 * q2[j] + b3 * q3[j];
      out.push(p);
    }
  }
  // The exact endpoint of the clamped spline is the last control point; use it
  // directly so start/goal configurations are preserved bit-for-bit.
  out.push(control[n - 1].slice());
  return out;
}

/**
 * Resample a polyline so that no joint moves more than `maxJointStep` radians
 * between consecutive output states. `countOnly` is used by the spline helper
 * to obtain an approximate arc-length resampling (steps = countOnly - 1).
 */
export function resamplePolyline(path: Cfg[], maxJointStep: number, countOnly?: number): Cfg[] {
  if (path.length === 0) return [];
  const dof = path[0].length;
  const out: Cfg[] = [path[0].slice()];
  if (path.length === 1) return out;
  if (countOnly !== undefined && countOnly > 1) {
    // Uniform-in-parameter resampling by cumulative joint-space length.
    const cum: number[] = [0];
    for (let i = 1; i < path.length; i++) cum.push(cum[i - 1] + cfgDistance(path[i - 1], path[i]));
    const total = cum[cum.length - 1];
    const n = countOnly;
    let seg = 1;
    for (let k = 1; k < n; k++) {
      const target = (total * k) / (n - 1);
      while (seg < path.length - 1 && cum[seg] < target) seg++;
      const a = path[seg - 1], b = path[seg];
      const span = cum[seg] - cum[seg - 1];
      const t = span > 0 ? (target - cum[seg - 1]) / span : 0;
      const p: Cfg = new Array<number>(dof);
      for (let j = 0; j < dof; j++) p[j] = a[j] + (b[j] - a[j]) * t;
      out.push(p);
    }
    out[out.length - 1] = path[path.length - 1].slice();
    return out;
  }
  const step = Math.max(1e-6, maxJointStep);
  for (let i = 1; i < path.length; i++) {
    const a = path[i - 1], b = path[i];
    let maxDelta = 0;
    for (let j = 0; j < dof; j++) {
      const d = Math.abs(b[j] - a[j]);
      if (d > maxDelta) maxDelta = d;
    }
    if (maxDelta < 1e-12) continue;
    const steps = Math.max(1, Math.ceil(maxDelta / step));
    for (let s = 1; s <= steps; s++) {
      const t = s / steps;
      const p: Cfg = new Array<number>(dof);
      for (let j = 0; j < dof; j++) p[j] = a[j] + (b[j] - a[j]) * t;
      out.push(p);
    }
  }
  return out;
}

/** Validate every segment of a polyline at the given resolution. */
function validatePolyline(
  checker: CollisionChecker,
  pts: Cfg[],
  resolution: number,
  stats: { states: number },
): boolean {
  for (let i = 1; i < pts.length; i++) {
    if (!checker.isValidSegment(pts[i - 1], pts[i], resolution, stats)) return false;
  }
  return true;
}

/** Deterministic greedy shortcut pass over the existing waypoints. */
function greedyShortcut(
  checker: CollisionChecker,
  pts: Cfg[],
  resolution: number,
  stats: { states: number },
): Cfg[] {
  if (pts.length <= 2) return pts;
  const out: Cfg[] = [pts[0]];
  let i = 0;
  while (i < pts.length - 1) {
    let j = pts.length - 1;
    while (j > i + 1 && !checker.isValidSegment(pts[i], pts[j], resolution, stats)) j--;
    out.push(pts[j]);
    i = j;
  }
  return out;
}

/**
 * Path simplification:
 *  1. randomized shortcutting (pick two waypoints, replace the sub-path by a
 *     straight joint-space segment when it validates),
 *  2. a deterministic greedy shortcut pass,
 *  3. optional iterative cubic B-spline smoothing (each pass only accepted if
 *     the whole smooth polyline is collision-free),
 *  4. resampling into a dense, motion-validated trajectory.
 */
export function simplifyPath(
  checker: CollisionChecker,
  inputPath: Cfg[],
  options: SimplifySettings,
  rng: Rng,
  resolution: number,
  stats?: { states: number },
): SimplifyResult & { trajectory: Cfg[] } {
  const t0 = now();
  const localStats = stats ?? { states: 0 };
  const res = Math.max(1e-4, resolution);
  const dof = checker.kinematics.dof;

  let pts = dedupePath(inputPath);
  const startCfg = pts[0];
  const goalCfg = pts[pts.length - 1];
  let shortcutsApplied = 0;
  let shortcutRuns = 0;

  // 1. Randomized shortcutting.
  const shortcutBudget = Math.max(0, Math.floor(options.shortcutIterations));
  for (let it = 0; it < shortcutBudget; it++) {
    shortcutRuns++;
    if (pts.length <= 2) break;
    const n = pts.length;
    const i = rng.int(n - 1);
    const j = i + 1 + rng.int(n - 1 - i);
    if (j - i < 2) continue;
    if (checker.isValidSegment(pts[i], pts[j], res, localStats)) {
      pts = [...pts.slice(0, i + 1), ...pts.slice(j)];
      shortcutsApplied++;
    }
  }

  // 2. Greedy pass over the remaining waypoints.
  if (pts.length > 2) {
    const before = pts.length;
    pts = greedyShortcut(checker, pts, res, localStats);
    shortcutsApplied += before - pts.length;
  }

  // 3. Iterative cubic B-spline smoothing.
  const splineBudget = Math.max(0, Math.floor(options.splineIterations));
  let splineRuns = 0;
  let splineAccepted = 0;
  if (splineBudget > 0 && pts.length > 2) {
    for (let it = 0; it < splineBudget; it++) {
      splineRuns++;
      const length = pathCost(pts);
      const n = pts.length;
      const sampleCount = Math.min(400, Math.max(8, Math.max(2 * (n + 1), Math.ceil(length / 0.04))));
      const cand = cubicBSplinePolyline(pts, sampleCount);
      // Clamp for floating point safety and pin the endpoints.
      for (const c of cand) {
        for (let j = 0; j < dof; j++) {
          const lo = checker.kinematics.lower[j];
          const hi = checker.kinematics.upper[j];
          if (c[j] < lo) c[j] = lo;
          else if (c[j] > hi) c[j] = hi;
        }
      }
      cand[0] = startCfg.slice();
      cand[cand.length - 1] = goalCfg.slice();
      if (validatePolyline(checker, cand, res, localStats)) {
        pts = cand;
        splineAccepted++;
      } else {
        // More smoothing rounds the same corners further; stop on rejection.
        break;
      }
    }
  }

  // 4. Resample into a dense, motion-validated trajectory.
  let trajectory = resamplePolyline(pts, res);
  // Final safety net: explicitly validate the dense trajectory (each step is
  // at most `res`, so this is one collision check per state).
  const ok = validatePolyline(checker, trajectory, res, localStats);
  if (!ok) {
    // Should never happen because every accepted polyline was validated; fall
    // back to the original path resampled (which came from a valid plan).
    pts = dedupePath(inputPath);
    trajectory = resamplePolyline(pts, res);
    validatePolyline(checker, trajectory, res, localStats);
  }

  return {
    waypoints: pts,
    trajectory,
    shortcutsApplied,
    shortcutIterationsRun: shortcutRuns,
    splineIterationsRun: splineRuns,
    splineAccepted,
    statesChecked: localStats.states,
    timeMs: now() - t0,
    cost: pathCost(pts),
  };
}
