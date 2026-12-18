import type { CollisionChecker } from '../robot/collision';
import type { Rng } from './rng';
import {
  cfgDistance,
  pathCost,
  type Cfg,
  type PlanProgress,
  type PlannerSettings,
  type RRTConnectResult,
} from './types';

const now = (): number => (typeof performance !== 'undefined' ? performance.now() : Date.now());

interface Tree {
  configs: Cfg[];
  parents: number[];
}

type ExtendStatus = 'reached' | 'advanced' | 'trapped';

interface ExtendResult {
  status: ExtendStatus;
  nodeIdx: number;
}

function sampleConfig(lower: readonly number[], upper: readonly number[], rng: Rng): Cfg {
  const q: Cfg = new Array<number>(lower.length);
  for (let j = 0; j < lower.length; j++) q[j] = lower[j] + (upper[j] - lower[j]) * rng.next();
  return q;
}

/** Index of the tree node closest to `target` (linear scan, Euclidean metric). */
function nearestNode(tree: Tree, target: ArrayLike<number>): number {
  let best = 0;
  let bestD = Infinity;
  const configs = tree.configs;
  for (let i = 0; i < configs.length; i++) {
    const c = configs[i];
    let sum = 0;
    for (let j = 0; j < c.length; j++) {
      const d = c[j] - target[j];
      sum += d * d;
    }
    if (sum < bestD) {
      bestD = sum;
      best = i;
    }
  }
  return best;
}

/**
 * RRT-Connect (Kuffner & LaValle, 2000) with discrete motion validation.
 *
 * Each iteration samples a random configuration (or, with probability
 * `goalBias`, the root of the opposite tree), extends the active tree one step
 * toward it and then greedily connects the other tree toward the new node.
 * Trees alternate roles every iteration. All edges are validated at
 * `resolution` rad per checked state.
 */
export function planRRTConnect(
  checker: CollisionChecker,
  start: ArrayLike<number>,
  goal: ArrayLike<number>,
  options: PlannerSettings,
  rng: Rng,
  onProgress?: (progress: PlanProgress) => void,
): RRTConnectResult {
  const t0 = now();
  const stats = { states: 0 };
  const stepSize = Math.max(1e-4, options.stepSize);
  const resolution = Math.max(1e-4, options.resolution);
  const maxIterations = Math.max(1, Math.floor(options.maxIterations));
  const goalBias = Math.min(1, Math.max(0, options.goalBias));
  const lower = checker.kinematics.lower;
  const upper = checker.kinematics.upper;
  const dof = checker.kinematics.dof;

  const startCfg = Array.from(start, (v) => v);
  const goalCfg = Array.from(goal, (v) => v);
  const treeA: Tree = { configs: [startCfg], parents: [-1] };
  const treeB: Tree = { configs: [goalCfg], parents: [-1] };

  const fail = (failure: RRTConnectResult['failure']): RRTConnectResult => ({
    solved: false,
    failure,
    path: [],
    iterations: 0,
    statesChecked: stats.states,
    timeMs: now() - t0,
    treeSizes: [treeA.configs.length, treeB.configs.length],
    rawCost: 0,
  });

  // Validate start and goal first so invalid inputs fail fast with a reason.
  if (!checker.check(startCfg).valid) {
    stats.states++;
    return fail('startInvalid');
  }
  stats.states++;
  if (!checker.check(goalCfg).valid) {
    stats.states++;
    return fail('goalInvalid');
  }
  stats.states++;

  if (cfgDistance(startCfg, goalCfg) < 1e-9) {
    return {
      solved: true,
      path: [startCfg, goalCfg],
      iterations: 0,
      statesChecked: stats.states,
      timeMs: now() - t0,
      treeSizes: [1, 1],
      rawCost: 0,
    };
  }

  /** One RRT step from the nearest node toward `target`. */
  const extend = (tree: Tree, target: Cfg): ExtendResult => {
    const near = nearestNode(tree, target);
    const from = tree.configs[near];
    const dx: number[] = new Array<number>(dof);
    let distSq = 0;
    for (let j = 0; j < dof; j++) {
      const d = target[j] - from[j];
      dx[j] = d;
      distSq += d * d;
    }
    const dist = Math.sqrt(distSq);
    if (dist < 1e-9) return { status: 'reached', nodeIdx: near };

    const reached = dist <= stepSize;
    const scale = reached ? 1 : stepSize / dist;
    const qNew: Cfg = new Array<number>(dof);
    for (let j = 0; j < dof; j++) qNew[j] = from[j] + dx[j] * scale;

    if (!checker.isValidSegment(from, qNew, resolution, stats)) {
      return { status: 'trapped', nodeIdx: near };
    }
    tree.configs.push(qNew);
    tree.parents.push(near);
    return { status: reached ? 'reached' : 'advanced', nodeIdx: tree.configs.length - 1 };
  };

  /** Greedily extend `tree` toward `target` until it is reached or blocked. */
  const connect = (tree: Tree, target: Cfg): ExtendResult => {
    let last = -1;
    // Bound the loop for safety; the joint-space diameter / stepSize is tiny.
    for (let guard = 0; guard < 100000; guard++) {
      const r = extend(tree, target);
      if (r.status === 'trapped') return { status: 'trapped', nodeIdx: last };
      last = r.nodeIdx;
      if (r.status === 'reached') return { status: 'reached', nodeIdx: r.nodeIdx };
    }
    return { status: 'trapped', nodeIdx: last };
  };

  const trace = (tree: Tree, node: number): Cfg[] => {
    const out: Cfg[] = [];
    for (let n = node; n >= 0; n = tree.parents[n]) out.push(tree.configs[n]);
    return out;
  };

  let growA = true; // treeA starts as the tree being extended
  let iterations = 0;
  let lastReport = t0;
  let solvedPath: Cfg[] | null = null;

  for (let iter = 1; iter <= maxIterations; iter++) {
    iterations = iter;
    const active = growA ? treeA : treeB;
    const other = growA ? treeB : treeA;

    // Sample target: opposite tree root with probability goalBias, else uniform.
    const target = rng.next() < goalBias ? other.configs[0].slice() : sampleConfig(lower, upper, rng);

    const ext = extend(active, target);
    if (ext.status !== 'trapped') {
      const qNew = active.configs[ext.nodeIdx];
      const con = connect(other, qNew);
      if (con.status === 'reached') {
        // Path = active root -> ... -> qNew, then other connection node -> ... -> other root.
        const left = trace(active, ext.nodeIdx).reverse();
        const right = trace(other, con.nodeIdx);
        const lastLeft = left[left.length - 1];
        const firstRight = right[0];
        const duplicate = cfgDistance(lastLeft, firstRight) < 1e-9;
        solvedPath = duplicate ? left.concat(right.slice(1)) : left.concat(right);
        break;
      }
    }
    growA = !growA;

    if (onProgress && (iter & 15) === 0) {
      const t = now();
      if (t - lastReport >= 40) {
        lastReport = t;
        onProgress({ iterations: iter, statesChecked: stats.states, elapsedMs: t - t0 });
      }
    }
  }

  if (!solvedPath) {
    return {
      solved: false,
      failure: 'maxIterations',
      path: [],
      iterations,
      statesChecked: stats.states,
      timeMs: now() - t0,
      treeSizes: [treeA.configs.length, treeB.configs.length],
      rawCost: 0,
    };
  }

  return {
    solved: true,
    path: solvedPath,
    iterations,
    statesChecked: stats.states,
    timeMs: now() - t0,
    treeSizes: [treeA.configs.length, treeB.configs.length],
    rawCost: pathCost(solvedPath),
  };
}
