import {
  compileObstacle,
  sphereHitsCompiled,
  type CompiledObstacle,
  type Obstacle,
} from '../geometry/primitives';
import type { RobotKinematics } from './kinematics';
import { ROBOT_SPHERES } from './sphereModel';
import type { Mat4 } from './math';

export type CollisionReason = 'limits' | 'self' | 'floor' | 'obstacle';

export interface CollisionResult {
  valid: boolean;
  reason?: CollisionReason;
  /** Set when reason === 'obstacle'. */
  obstacleId?: string;
  /** Colliding links (self) or the robot link involved (floor / obstacle). */
  linkA?: number;
  linkB?: number;
  /** How many robot spheres are inside / touching the reported obstacle or plane. */
  overlappingSpheres?: number;
}

export interface CollisionOptions {
  /** World Z of the ground plane; null disables floor collision. Default 0. */
  floorZ?: number | null;
  /** Extra radius added to every robot sphere when checking collisions. */
  margin?: number;
}

interface SelfPair {
  a: number;
  b: number;
  sumR: number;
  linkA: number;
  linkB: number;
}

const SPHERE_COUNT = ROBOT_SPHERES.length;
const SPHERE_LINK = Int32Array.from(ROBOT_SPHERES.map((s) => s.link));

/**
 * Structurally impossible self-collision pairs that are not adjacent links:
 *  - (3, 5): elbow housing vs wrist. The wrist sits at the far end of the 0.335 m
 *    forearm (link_4); link_5 is only 0.08 m long, so it can never reach back
 *    to link_3 without first hitting link_4 (an adjacent pair that is skipped).
 *  - (4, 6): forearm vs flange. The flange trails the wrist (link_5) and is
 *    shorter than the wrist link, so link_5 always makes contact first.
 * Skipping these avoids false positives from the inflated sphere radii of
 * the auto-generated model near the wrist joint.
 */
const IMPOSSIBLE_SELF_PAIRS: ReadonlyArray<readonly [number, number]> = [
  [3, 5],
  [4, 6],
];

/** Pairs of spheres on non-adjacent links that may collide. */
function buildSelfPairs(): SelfPair[] {
  const pairs: SelfPair[] = [];
  for (let a = 0; a < SPHERE_COUNT; a++) {
    for (let b = a + 1; b < SPHERE_COUNT; b++) {
      const la = ROBOT_SPHERES[a].link;
      const lb = ROBOT_SPHERES[b].link;
      if (!isSelfCollisionPair(la, lb)) continue;
      pairs.push({ a, b, sumR: ROBOT_SPHERES[a].r + ROBOT_SPHERES[b].r, linkA: la, linkB: lb });
    }
  }
  return pairs;
}

export const SELF_COLLISION_PAIRS: readonly SelfPair[] = buildSelfPairs();

/** Whether a pair of links is checked for self-collision (non-adjacent, geometrically reachable links). */
export function isSelfCollisionPair(linkA: number, linkB: number): boolean {
  const lo = Math.min(linkA, linkB);
  const hi = Math.max(linkA, linkB);
  if (hi - lo < 2) return false;
  for (const [a, b] of IMPOSSIBLE_SELF_PAIRS) if (lo === a && hi === b) return false;
  return true;
}

/**
 * World-space sphere approximation of the robot at a configuration.
 * Reused across calls to avoid garbage in the planner hot loop.
 */
export interface SphereWorld {
  x: Float64Array;
  y: Float64Array;
  z: Float64Array;
  r: Float64Array;
  link: Int32Array;
  count: number;
}

export function createSphereWorld(): SphereWorld {
  return {
    x: new Float64Array(SPHERE_COUNT),
    y: new Float64Array(SPHERE_COUNT),
    z: new Float64Array(SPHERE_COUNT),
    r: Float64Array.from(ROBOT_SPHERES.map((s) => s.r)),
    link: SPHERE_LINK,
    count: SPHERE_COUNT,
  };
}

/**
 * Sphere-model collision checker: robot spheres vs obstacles (sphere, cuboid,
 * capsule), robot self-collision between non-adjacent links, ground plane and
 * joint limits.
 */
export class CollisionChecker {
  readonly kinematics: RobotKinematics;
  readonly margin: number;
  readonly floorZ: number | null;

  private compiled: CompiledObstacle[] = [];
  private readonly links: Mat4[];
  private readonly world: SphereWorld = createSphereWorld();
  private readonly pairSumR: Float64Array;
  private readonly qBuffer: number[];

  constructor(kinematics: RobotKinematics, obstacles: Obstacle[] = [], options: CollisionOptions = {}) {
    this.kinematics = kinematics;
    this.margin = options.margin ?? 0;
    this.floorZ = options.floorZ === undefined ? 0 : options.floorZ;
    this.links = kinematics.model.links.map(() => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
    this.pairSumR = Float64Array.from(SELF_COLLISION_PAIRS, (p) => p.sumR + 2 * this.margin);
    this.qBuffer = new Array<number>(kinematics.dof).fill(0);
    this.setObstacles(obstacles);
  }

  setObstacles(obstacles: Obstacle[]): void {
    this.compiled = obstacles.map(compileObstacle);
  }

  getObstacles(): readonly CompiledObstacle[] {
    return this.compiled;
  }

  /** Compute the world-space robot spheres at configuration q. */
  computeSpheres(q: ArrayLike<number>, out: SphereWorld = this.world): SphereWorld {
    const links = this.kinematics.linkTransforms(q, this.links);
    const { x, y, z, r, link } = out;
    for (let i = 0; i < SPHERE_COUNT; i++) {
      const s = ROBOT_SPHERES[i];
      const m = links[s.link];
      x[i] = m[0] * s.x + m[1] * s.y + m[2] * s.z + m[3];
      y[i] = m[4] * s.x + m[5] * s.y + m[6] * s.z + m[7];
      z[i] = m[8] * s.x + m[9] * s.y + m[10] * s.z + m[11];
      r[i] = s.r + this.margin;
    }
    link[0] = SPHERE_LINK[0];
    return out;
  }

  /** First self-collision hit for the given world spheres, or null. */
  private findSelfCollision(world: SphereWorld): { linkA: number; linkB: number; count: number } | null {
    const { x, y, z } = world;
    let linkA = -1, linkB = -1, count = 0;
    for (let p = 0; p < SELF_COLLISION_PAIRS.length; p++) {
      const pair = SELF_COLLISION_PAIRS[p];
      const dx = x[pair.a] - x[pair.b];
      const dy = y[pair.a] - y[pair.b];
      const dz = z[pair.a] - z[pair.b];
      const sum = this.pairSumR[p];
      if (dx * dx + dy * dy + dz * dz <= sum * sum) {
        count++;
        if (linkA < 0) {
          linkA = pair.linkA;
          linkB = pair.linkB;
        }
      }
    }
    return linkA < 0 ? null : { linkA, linkB, count };
  }

  /** Detailed collision query. Allocates a small result object; use isValid in hot loops. */
  check(q: ArrayLike<number>): CollisionResult {
    const kin = this.kinematics;
    if (!kin.withinLimits(q, 1e-9)) return { valid: false, reason: 'limits' };

    const world = this.computeSpheres(q);
    const { x, y, z, r, link } = world;

    // 1. Self-collision (non-adjacent links).
    const self = this.findSelfCollision(world);
    if (self) return { valid: false, reason: 'self', linkA: self.linkA, linkB: self.linkB, overlappingSpheres: self.count };

    // 2. Ground plane: all moving links (link >= 1) must stay above z = floorZ.
    if (this.floorZ !== null) {
      let count = 0;
      let worstLink = -1;
      for (let i = 0; i < SPHERE_COUNT; i++) {
        if (link[i] === 0) continue; // fixed base sits on the floor
        if (z[i] - r[i] < this.floorZ) {
          count++;
          if (worstLink < 0) worstLink = link[i];
        }
      }
      if (count > 0) return { valid: false, reason: 'floor', linkA: worstLink, overlappingSpheres: count };
    }

    // 3. Obstacles.
    for (let i = 0; i < SPHERE_COUNT; i++) {
      const px = x[i], py = y[i], pz = z[i], pr = r[i];
      for (let o = 0; o < this.compiled.length; o++) {
        const ob = this.compiled[o];
        if (sphereHitsCompiled(px, py, pz, pr, ob)) {
          return { valid: false, reason: 'obstacle', obstacleId: ob.id, linkA: link[i], overlappingSpheres: 1 };
        }
      }
    }
    return { valid: true };
  }

  /** Fast boolean collision query (joint limits, self, floor, obstacles). */
  isValid(q: ArrayLike<number>): boolean {
    const kin = this.kinematics;
    if (!kin.withinLimits(q, 1e-9)) return false;

    const world = this.computeSpheres(q);
    const { x, y, z, r, link } = world;

    for (let p = 0; p < SELF_COLLISION_PAIRS.length; p++) {
      const pair = SELF_COLLISION_PAIRS[p];
      const dx = x[pair.a] - x[pair.b];
      const dy = y[pair.a] - y[pair.b];
      const dz = z[pair.a] - z[pair.b];
      const sum = this.pairSumR[p];
      if (dx * dx + dy * dy + dz * dz <= sum * sum) return false;
    }

    if (this.floorZ !== null) {
      for (let i = 0; i < SPHERE_COUNT; i++) {
        if (link[i] !== 0 && z[i] - r[i] < this.floorZ) return false;
      }
    }

    const obstacles = this.compiled;
    for (let i = 0; i < SPHERE_COUNT; i++) {
      const px = x[i], py = y[i], pz = z[i], pr = r[i];
      for (let o = 0; o < obstacles.length; o++) {
        if (sphereHitsCompiled(px, py, pz, pr, obstacles[o])) return false;
      }
    }
    return true;
  }

  /**
   * Discrete motion validation between two configurations: the straight line in
   * joint space is sampled so that no joint moves more than `resolution` radians
   * between consecutive checked states. The start state is assumed valid; every
   * intermediate state and the end state are checked. Returns the number of
   * states checked via `stats.states`.
   */
  isValidSegment(q0: ArrayLike<number>, q1: ArrayLike<number>, resolution: number, stats?: { states: number }): boolean {
    const dof = this.kinematics.dof;
    let maxDelta = 0;
    for (let j = 0; j < dof; j++) {
      const d = Math.abs(q1[j] - q0[j]);
      if (d > maxDelta) maxDelta = d;
    }
    const steps = Math.max(1, Math.ceil(maxDelta / Math.max(resolution, 1e-6)));
    const q = this.qBuffer;
    for (let s = 1; s <= steps; s++) {
      const t = s / steps;
      for (let j = 0; j < dof; j++) q[j] = q0[j] + (q1[j] - q0[j]) * t;
      if (stats) stats.states++;
      if (!this.isValid(q)) return false;
    }
    return true;
  }
}

/** Convert the world spheres to plain objects (for rendering / debugging). */
export function sphereWorldToList(world: SphereWorld): { link: number; x: number; y: number; z: number; r: number }[] {
  const out: { link: number; x: number; y: number; z: number; r: number }[] = [];
  for (let i = 0; i < world.count; i++) {
    out.push({ link: world.link[i], x: world.x[i], y: world.y[i], z: world.z[i], r: world.r[i] });
  }
  return out;
}
