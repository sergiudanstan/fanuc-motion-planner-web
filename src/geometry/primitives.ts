import { clamp, type Vec3 } from '../robot/math';

/**
 * Obstacle primitives used by the planner and the viewer.
 * All coordinates are in metres in the robot base frame (Z up).
 */
export interface ObstacleBase {
  id: string;
  name: string;
  /** Optional CSS colour used by the viewer; falls back to a scene palette otherwise. */
  color?: string;
}

export interface SphereObstacle extends ObstacleBase {
  type: 'sphere';
  center: Vec3;
  radius: number;
}

export interface CuboidObstacle extends ObstacleBase {
  type: 'cuboid';
  center: Vec3;
  halfExtents: Vec3;
  /** URDF-style roll / pitch / yaw in radians (R = Rz(yaw) Ry(pitch) Rx(roll)). */
  rotation: Vec3;
}

export interface CapsuleObstacle extends ObstacleBase {
  type: 'capsule';
  /** Endpoints of the capsule's core segment. */
  a: Vec3;
  b: Vec3;
  radius: number;
}

export type Obstacle = SphereObstacle | CuboidObstacle | CapsuleObstacle;
export type ObstacleType = Obstacle['type'];

// ---------------------------------------------------------------------------
// Flat, allocation-free representation for the collision hot loop
// ---------------------------------------------------------------------------

export interface CompiledObstacle {
  id: string;
  type: ObstacleType;
  /** Bounding sphere used for fast rejection. */
  bx: number;
  by: number;
  bz: number;
  br: number;
  /** Sphere / capsule radius. */
  r: number;
  /** Capsule segment: a + t * ab, t in [0, 1]. */
  ax: number;
  ay: number;
  az: number;
  abx: number;
  aby: number;
  abz: number;
  abLenSq: number;
  /** Cuboid half extents and rotation matrix (row-major, world-from-local). */
  hx: number;
  hy: number;
  hz: number;
  r00: number;
  r01: number;
  r02: number;
  r10: number;
  r11: number;
  r12: number;
  r20: number;
  r21: number;
  r22: number;
}

export function compileObstacle(o: Obstacle): CompiledObstacle {
  const c: CompiledObstacle = {
    id: o.id,
    type: o.type,
    bx: 0, by: 0, bz: 0, br: 0,
    r: 0,
    ax: 0, ay: 0, az: 0, abx: 0, aby: 0, abz: 0, abLenSq: 0,
    hx: 0, hy: 0, hz: 0,
    r00: 1, r01: 0, r02: 0, r10: 0, r11: 1, r12: 0, r20: 0, r21: 0, r22: 1,
  };
  if (o.type === 'sphere') {
    c.bx = o.center[0];
    c.by = o.center[1];
    c.bz = o.center[2];
    c.r = o.radius;
    c.br = o.radius;
  } else if (o.type === 'capsule') {
    c.ax = o.a[0]; c.ay = o.a[1]; c.az = o.a[2];
    c.abx = o.b[0] - o.a[0];
    c.aby = o.b[1] - o.a[1];
    c.abz = o.b[2] - o.a[2];
    c.abLenSq = c.abx * c.abx + c.aby * c.aby + c.abz * c.abz;
    c.r = o.radius;
    c.bx = (o.a[0] + o.b[0]) / 2;
    c.by = (o.a[1] + o.b[1]) / 2;
    c.bz = (o.a[2] + o.b[2]) / 2;
    c.br = Math.sqrt(c.abLenSq) / 2 + o.radius;
  } else {
    c.bx = o.center[0];
    c.by = o.center[1];
    c.bz = o.center[2];
    c.hx = o.halfExtents[0];
    c.hy = o.halfExtents[1];
    c.hz = o.halfExtents[2];
    c.br = Math.hypot(c.hx, c.hy, c.hz);
    const [roll, pitch, yaw] = o.rotation;
    const cr = Math.cos(roll), sr = Math.sin(roll);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    // R = Rz(yaw) * Ry(pitch) * Rx(roll)
    c.r00 = cy * cp;
    c.r01 = cy * sp * sr - sy * cr;
    c.r02 = cy * sp * cr + sy * sr;
    c.r10 = sy * cp;
    c.r11 = sy * sp * sr + cy * cr;
    c.r12 = sy * sp * cr - cy * sr;
    c.r20 = -sp;
    c.r21 = cp * sr;
    c.r22 = cp * cr;
  }
  return c;
}

/**
 * Exact sphere-vs-obstacle overlap test (touching counts as overlap).
 * The first check rejects against the obstacle's bounding sphere.
 */
export function sphereHitsCompiled(px: number, py: number, pz: number, radius: number, o: CompiledObstacle): boolean {
  let dx = px - o.bx;
  let dy = py - o.by;
  let dz = pz - o.bz;
  const reach = o.br + radius;
  if (dx * dx + dy * dy + dz * dz > reach * reach) return false;

  if (o.type === 'sphere') {
    const sum = o.r + radius;
    return dx * dx + dy * dy + dz * dz <= sum * sum;
  }

  if (o.type === 'capsule') {
    // Closest point on segment a -> b.
    let t = 0;
    if (o.abLenSq > 0) {
      t = ((px - o.ax) * o.abx + (py - o.ay) * o.aby + (pz - o.az) * o.abz) / o.abLenSq;
      if (t < 0) t = 0;
      else if (t > 1) t = 1;
    }
    dx = px - (o.ax + o.abx * t);
    dy = py - (o.ay + o.aby * t);
    dz = pz - (o.az + o.abz * t);
    const sum = o.r + radius;
    return dx * dx + dy * dy + dz * dz <= sum * sum;
  }

  // Cuboid: move sphere centre into the box's local frame and clamp to the box.
  dx = px - o.bx;
  dy = py - o.by;
  dz = pz - o.bz;
  const lx = o.r00 * dx + o.r10 * dy + o.r20 * dz;
  const ly = o.r01 * dx + o.r11 * dy + o.r21 * dz;
  const lz = o.r02 * dx + o.r12 * dy + o.r22 * dz;
  let cx = lx;
  if (cx < -o.hx) cx = -o.hx; else if (cx > o.hx) cx = o.hx;
  let cy = ly;
  if (cy < -o.hy) cy = -o.hy; else if (cy > o.hy) cy = o.hy;
  let cz = lz;
  if (cz < -o.hz) cz = -o.hz; else if (cz > o.hz) cz = o.hz;
  const ex = lx - cx, ey = ly - cy, ez = lz - cz;
  return ex * ex + ey * ey + ez * ez <= radius * radius;
}

// ---------------------------------------------------------------------------
// Convenience / reference primitives (used in tests and UI helpers)
// ---------------------------------------------------------------------------

export function sphereSphereOverlap(c1: Vec3, r1: number, c2: Vec3, r2: number): boolean {
  const dx = c1[0] - c2[0], dy = c1[1] - c2[1], dz = c1[2] - c2[2];
  const sum = r1 + r2;
  return dx * dx + dy * dy + dz * dz <= sum * sum;
}

export function sphereCuboidOverlap(center: Vec3, radius: number, box: CuboidObstacle): boolean {
  return sphereHitsCompiled(center[0], center[1], center[2], radius, compileObstacle(box));
}

export function sphereCapsuleOverlap(center: Vec3, radius: number, capsule: CapsuleObstacle): boolean {
  return sphereHitsCompiled(center[0], center[1], center[2], radius, compileObstacle(capsule));
}

/** Closest point on segment a -> b to point p. */
export function closestPointOnSegment(p: Vec3, a: Vec3, b: Vec3): Vec3 {
  const abx = b[0] - a[0], aby = b[1] - a[1], abz = b[2] - a[2];
  const lenSq = abx * abx + aby * aby + abz * abz;
  let t = 0;
  if (lenSq > 0) {
    t = clamp(((p[0] - a[0]) * abx + (p[1] - a[1]) * aby + (p[2] - a[2]) * abz) / lenSq, 0, 1);
  }
  return [a[0] + abx * t, a[1] + aby * t, a[2] + abz * t];
}

/** Squared distance between two 3D line segments (Ericson, Real-Time Collision Detection). */
export function segmentSegmentDistanceSq(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3): number {
  const eps = 1e-12;
  const d1x = q1[0] - p1[0], d1y = q1[1] - p1[1], d1z = q1[2] - p1[2];
  const d2x = q2[0] - p2[0], d2y = q2[1] - p2[1], d2z = q2[2] - p2[2];
  const rx = p1[0] - p2[0], ry = p1[1] - p2[1], rz = p1[2] - p2[2];
  const a = d1x * d1x + d1y * d1y + d1z * d1z;
  const e = d2x * d2x + d2y * d2y + d2z * d2z;
  const f = d2x * rx + d2y * ry + d2z * rz;
  let s: number, t: number;
  if (a <= eps && e <= eps) {
    return rx * rx + ry * ry + rz * rz;
  }
  if (a <= eps) {
    s = 0;
    t = clamp(f / e, 0, 1);
  } else {
    const c = d1x * rx + d1y * ry + d1z * rz;
    if (e <= eps) {
      t = 0;
      s = clamp(-c / a, 0, 1);
    } else {
      const b = d1x * d2x + d1y * d2y + d1z * d2z;
      const denom = a * e - b * b;
      s = denom !== 0 ? clamp((b * f - c * e) / denom, 0, 1) : 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = clamp(-c / a, 0, 1);
      } else if (t > 1) {
        t = 1;
        s = clamp((b - c) / a, 0, 1);
      }
    }
  }
  const c1x = p1[0] + d1x * s, c1y = p1[1] + d1y * s, c1z = p1[2] + d1z * s;
  const c2x = p2[0] + d2x * t, c2y = p2[1] + d2y * t, c2z = p2[2] + d2z * t;
  const dx = c1x - c2x, dy = c1y - c2y, dz = c1z - c2z;
  return dx * dx + dy * dy + dz * dz;
}

export function capsuleCapsuleOverlap(c1: CapsuleObstacle, c2: CapsuleObstacle): boolean {
  const d2 = segmentSegmentDistanceSq(c1.a, c1.b, c2.a, c2.b);
  const sum = c1.radius + c2.radius;
  return d2 <= sum * sum;
}

export function pointInCuboid(point: Vec3, box: CuboidObstacle): boolean {
  const c = compileObstacle(box);
  const dx = point[0] - c.bx, dy = point[1] - c.by, dz = point[2] - c.bz;
  const lx = c.r00 * dx + c.r10 * dy + c.r20 * dz;
  const ly = c.r01 * dx + c.r11 * dy + c.r21 * dz;
  const lz = c.r02 * dx + c.r12 * dy + c.r22 * dz;
  return Math.abs(lx) <= c.hx && Math.abs(ly) <= c.hy && Math.abs(lz) <= c.hz;
}

/** World-space axis-aligned bounding box of an obstacle (used for camera framing, etc.). */
export function obstacleAabb(o: Obstacle): { min: Vec3; max: Vec3 } {
  if (o.type === 'sphere') {
    return {
      min: [o.center[0] - o.radius, o.center[1] - o.radius, o.center[2] - o.radius],
      max: [o.center[0] + o.radius, o.center[1] + o.radius, o.center[2] + o.radius],
    };
  }
  if (o.type === 'capsule') {
    const r = o.radius;
    return {
      min: [Math.min(o.a[0], o.b[0]) - r, Math.min(o.a[1], o.b[1]) - r, Math.min(o.a[2], o.b[2]) - r],
      max: [Math.max(o.a[0], o.b[0]) + r, Math.max(o.a[1], o.b[1]) + r, Math.max(o.a[2], o.b[2]) + r],
    };
  }
  const c = compileObstacle(o);
  const ex = Math.abs(c.r00) * c.hx + Math.abs(c.r01) * c.hy + Math.abs(c.r02) * c.hz;
  const ey = Math.abs(c.r10) * c.hx + Math.abs(c.r11) * c.hy + Math.abs(c.r12) * c.hz;
  const ez = Math.abs(c.r20) * c.hx + Math.abs(c.r21) * c.hy + Math.abs(c.r22) * c.hz;
  return {
    min: [o.center[0] - ex, o.center[1] - ey, o.center[2] - ez],
    max: [o.center[0] + ex, o.center[1] + ey, o.center[2] + ez],
  };
}
