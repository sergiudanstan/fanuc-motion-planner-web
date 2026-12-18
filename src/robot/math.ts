/**
 * Minimal, allocation-friendly vector / 4x4 matrix helpers used by the
 * kinematics, collision and planning code. Matrices are row-major arrays of
 * 16 numbers: element (row r, column c) lives at m[r * 4 + c].
 * Keeping this module free of Three.js makes it cheap to run inside the
 * planning Web Worker and under Vitest in Node.
 */

export type Vec3 = [number, number, number];
export type Mat4 = number[];

export function vec3(x = 0, y = 0, z = 0): Vec3 {
  return [x, y, z];
}

export function add3(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function sub3(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function scale3(a: Vec3, s: number): Vec3 {
  return [a[0] * s, a[1] * s, a[2] * s];
}

export function dot3(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function cross3(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

export function length3(a: Vec3): number {
  return Math.hypot(a[0], a[1], a[2]);
}

export function distance3(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

export function normalize3(a: Vec3): Vec3 {
  const l = length3(a);
  return l > 0 ? [a[0] / l, a[1] / l, a[2] / l] : [0, 0, 0];
}

// ---------------------------------------------------------------------------
// 4x4 matrices (row-major)
// ---------------------------------------------------------------------------

export function identity4(): Mat4 {
  return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
}

export function copy4(m: Mat4, out: Mat4 = new Array<number>(16)): Mat4 {
  for (let i = 0; i < 16; i++) out[i] = m[i];
  return out;
}

/** out = a * b (rigid transforms are assumed for the last row, which is kept as 0 0 0 1). */
export function multiply4(a: Mat4, b: Mat4, out: Mat4 = new Array<number>(16)): Mat4 {
  const a0 = a[0], a1 = a[1], a2 = a[2], a3 = a[3];
  const a4 = a[4], a5 = a[5], a6 = a[6], a7 = a[7];
  const a8 = a[8], a9 = a[9], a10 = a[10], a11 = a[11];
  const b0 = b[0], b1 = b[1], b2 = b[2], b3 = b[3];
  const b4 = b[4], b5 = b[5], b6 = b[6], b7 = b[7];
  const b8 = b[8], b9 = b[9], b10 = b[10], b11 = b[11];
  out[0] = a0 * b0 + a1 * b4 + a2 * b8;
  out[1] = a0 * b1 + a1 * b5 + a2 * b9;
  out[2] = a0 * b2 + a1 * b6 + a2 * b10;
  out[3] = a0 * b3 + a1 * b7 + a2 * b11 + a3;
  out[4] = a4 * b0 + a5 * b4 + a6 * b8;
  out[5] = a4 * b1 + a5 * b5 + a6 * b9;
  out[6] = a4 * b2 + a5 * b6 + a6 * b10;
  out[7] = a4 * b3 + a5 * b7 + a6 * b11 + a7;
  out[8] = a8 * b0 + a9 * b4 + a10 * b8;
  out[9] = a8 * b1 + a9 * b5 + a10 * b9;
  out[10] = a8 * b2 + a9 * b6 + a10 * b10;
  out[11] = a8 * b3 + a9 * b7 + a10 * b11 + a11;
  out[12] = 0;
  out[13] = 0;
  out[14] = 0;
  out[15] = 1;
  return out;
}

export function translation4(x: number, y: number, z: number): Mat4 {
  return [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1];
}

/** Rotation about an arbitrary unit axis (Rodrigues' formula). */
export function rotationAxis4(axis: Vec3, angle: number, out: Mat4 = new Array<number>(16)): Mat4 {
  const [ax, ay, az] = axis;
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const t = 1 - c;
  out[0] = t * ax * ax + c;
  out[1] = t * ax * ay - s * az;
  out[2] = t * ax * az + s * ay;
  out[3] = 0;
  out[4] = t * ax * ay + s * az;
  out[5] = t * ay * ay + c;
  out[6] = t * ay * az - s * ax;
  out[7] = 0;
  out[8] = t * ax * az - s * ay;
  out[9] = t * ay * az + s * ax;
  out[10] = t * az * az + c;
  out[11] = 0;
  out[12] = 0;
  out[13] = 0;
  out[14] = 0;
  out[15] = 1;
  return out;
}

/**
 * URDF fixed-axis roll-pitch-yaw rotation: R = Rz(yaw) * Ry(pitch) * Rx(roll).
 * Returned as a row-major rigid 4x4 matrix.
 */
export function rotationRpy4(roll: number, pitch: number, yaw: number): Mat4 {
  const cr = Math.cos(roll), sr = Math.sin(roll);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  return [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, 0,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, 0,
    -sp, cp * sr, cp * cr, 0,
    0, 0, 0, 1,
  ];
}

/** Rigid transform from a translation and URDF rpy angles. */
export function pose4(xyz: Vec3, rpy: Vec3 = [0, 0, 0]): Mat4 {
  const r = rotationRpy4(rpy[0], rpy[1], rpy[2]);
  r[3] = xyz[0];
  r[7] = xyz[1];
  r[11] = xyz[2];
  return r;
}

/** Transform a point (x, y, z) by a rigid row-major matrix; writes into out[0..2]. */
export function transformPoint4(m: Mat4, x: number, y: number, z: number, out: Vec3 | Float64Array = [0, 0, 0], offset = 0): void {
  out[offset] = m[0] * x + m[1] * y + m[2] * z + m[3];
  out[offset + 1] = m[4] * x + m[5] * y + m[6] * z + m[7];
  out[offset + 2] = m[8] * x + m[9] * y + m[10] * z + m[11];
}

/** Transform a direction vector (ignores translation). */
export function transformDirection4(m: Mat4, v: Vec3): Vec3 {
  return [
    m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
    m[4] * v[0] + m[5] * v[1] + m[6] * v[2],
    m[8] * v[0] + m[9] * v[1] + m[10] * v[2],
  ];
}

export function clamp(x: number, lo: number, hi: number): number {
  return x < lo ? lo : x > hi ? hi : x;
}

export function degToRad(d: number): number {
  return (d * Math.PI) / 180;
}

export function radToDeg(r: number): number {
  return (r * 180) / Math.PI;
}
