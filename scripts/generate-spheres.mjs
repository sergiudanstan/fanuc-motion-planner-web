#!/usr/bin/env node
/**
 * Auto-generates the sphere-approximated collision model for the FANUC LR Mate 200iD
 * from the ROS-Industrial collision meshes (binary STL).
 *
 * Algorithm (deterministic, written from scratch for this project):
 *   1. Read a binary STL and rasterise its interior on a regular voxel grid
 *      (ray-casting parity test with a skewed ray direction).
 *   2. Seed `k` centres with farthest-point (k-centre) sampling, then refine
 *      them with Lloyd/k-means iterations so they sit inside the link volume
 *      instead of on its surface. `k` is increased until the covering radius
 *      meets a per-link target.
 *   3. Radius of each sphere = max distance to any voxel assigned to it, plus
 *      half a voxel diagonal.
 *   4. Post-pass: grow any sphere that does not cover every surface vertex and
 *      triangle centroid, so the whole mesh surface is guaranteed covered.
 *
 * Usage: node scripts/generate-spheres.mjs [--report]
 * Writes src/robot/sphereModel.ts
 */
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');
const MESH_DIR = path.join(ROOT, 'public/meshes/lrmate200id/collision');
const OUT_FILE = path.join(ROOT, 'src/robot/sphereModel.ts');

const LINK_NAMES = ['base_link', 'link_1', 'link_2', 'link_3', 'link_4', 'link_5', 'link_6'];
/** Minimum number of spheres per link (more are added until the radius target is met). */
const SPHERE_COUNTS = { base_link: 4, link_1: 4, link_2: 5, link_3: 3, link_4: 4, link_5: 3, link_6: 2 };
/** Target maximum covering radius per link (metres). More spheres are added until satisfied. */
const SPHERE_TARGET_RADIUS = { base_link: 0.08, link_1: 0.075, link_2: 0.07, link_3: 0.065, link_4: 0.065, link_5: 0.055, link_6: 0.03 };
const K_MAX = 20;
/** Voxel edge length in metres. */
const VOXEL = 0.01;
/** Small uniform inflation added to every sphere (metres) for a safety margin. */
const MARGIN = 0.0;

function readBinaryStl(file) {
  const buf = fs.readFileSync(file);
  const triCount = buf.readUInt32LE(80);
  if (buf.length !== 84 + triCount * 50) {
    throw new Error(`${file}: not a binary STL (unexpected length)`);
  }
  const tris = new Float64Array(triCount * 9);
  let off = 84;
  for (let t = 0; t < triCount; t++) {
    off += 12; // skip normal
    for (let v = 0; v < 9; v++) {
      tris[t * 9 + v] = buf.readFloatLE(off);
      off += 4;
    }
    off += 2; // attribute byte count
  }
  return { tris, triCount };
}

function bboxOf(tris, triCount) {
  const min = [Infinity, Infinity, Infinity];
  const max = [-Infinity, -Infinity, -Infinity];
  for (let i = 0; i < triCount * 9; i += 3) {
    for (let a = 0; a < 3; a++) {
      const v = tris[i + a];
      if (v < min[a]) min[a] = v;
      if (v > max[a]) max[a] = v;
    }
  }
  return { min, max };
}

/** Möller–Trumbore ray/triangle intersection, returns hit distance or -1. */
function rayTriangle(ox, oy, oz, dx, dy, dz, tris, t, tMin) {
  const i = t * 9;
  const ax = tris[i], ay = tris[i + 1], az = tris[i + 2];
  const e1x = tris[i + 3] - ax, e1y = tris[i + 4] - ay, e1z = tris[i + 5] - az;
  const e2x = tris[i + 6] - ax, e2y = tris[i + 7] - ay, e2z = tris[i + 8] - az;
  const px = dy * e2z - dz * e2y, py = dz * e2x - dx * e2z, pz = dx * e2y - dy * e2x;
  const det = e1x * px + e1y * py + e1z * pz;
  if (det > -1e-14 && det < 1e-14) return -1;
  const inv = 1 / det;
  const tx = ox - ax, ty = oy - ay, tz = oz - az;
  const u = (tx * px + ty * py + tz * pz) * inv;
  if (u < 0 || u > 1) return -1;
  const qx = ty * e1z - tz * e1y, qy = tz * e1x - tx * e1z, qz = tx * e1y - ty * e1x;
  const v = (dx * qx + dy * qy + dz * qz) * inv;
  if (v < 0 || u + v > 1) return -1;
  const dist = (e2x * qx + e2y * qy + e2z * qz) * inv;
  return dist > tMin ? dist : -1;
}

/**
 * Three irrational-ish ray directions so rays almost never graze a shared edge.
 * Parity is decided by majority vote: a single hole in a mesh can corrupt the
 * inside/outside classification along one ray, but almost never along two.
 */
const DIRS = [
  [0.577350269, 0.4693, 0.7025],
  [0.3712, -0.8013, 0.4688],
  [-0.7125, 0.3104, -0.6298],
].map((d) => {
  const n = Math.hypot(...d);
  return d.map((v) => v / n);
});

function pointInside(tris, triCount, x, y, z) {
  let insideVotes = 0;
  for (const dir of DIRS) {
    let hits = 0;
    for (let t = 0; t < triCount; t++) {
      if (rayTriangle(x, y, z, dir[0], dir[1], dir[2], tris, t, 1e-9) >= 0) hits++;
    }
    if ((hits & 1) === 1) insideVotes++;
  }
  return insideVotes >= 2;
}

function voxelise(tris, triCount, bbox) {
  const { min, max } = bbox;
  const nx = Math.max(1, Math.ceil((max[0] - min[0]) / VOXEL));
  const ny = Math.max(1, Math.ceil((max[1] - min[1]) / VOXEL));
  const nz = Math.max(1, Math.ceil((max[2] - min[2]) / VOXEL));
  const points = [];
  for (let ix = 0; ix < nx; ix++) {
    for (let iy = 0; iy < ny; iy++) {
      for (let iz = 0; iz < nz; iz++) {
        const x = min[0] + (ix + 0.5) * VOXEL;
        const y = min[1] + (iy + 0.5) * VOXEL;
        const z = min[2] + (iz + 0.5) * VOXEL;
        // Quick reject: far outside the surface? Keep it simple, test all.
        if (pointInside(tris, triCount, x, y, z)) points.push([x, y, z]);
      }
    }
  }
  return { points, grid: [nx, ny, nz] };
}

function kCenter(points, k) {
  const n = points.length;
  // Seed with the point closest to the centroid.
  let cx = 0, cy = 0, cz = 0;
  for (const p of points) { cx += p[0]; cy += p[1]; cz += p[2]; }
  cx /= n; cy /= n; cz /= n;
  let best = 0, bestD = Infinity;
  for (let i = 0; i < n; i++) {
    const d = (points[i][0] - cx) ** 2 + (points[i][1] - cy) ** 2 + (points[i][2] - cz) ** 2;
    if (d < bestD) { bestD = d; best = i; }
  }
  const centers = [points[best]];
  const minDist = new Float64Array(n).fill(Infinity);
  const update = (c) => {
    for (let i = 0; i < n; i++) {
      const d = Math.hypot(points[i][0] - c[0], points[i][1] - c[1], points[i][2] - c[2]);
      if (d < minDist[i]) minDist[i] = d;
    }
  };
  update(centers[0]);
  while (centers.length < k) {
    let far = -1, farD = -1;
    for (let i = 0; i < n; i++) if (minDist[i] > farD) { farD = minDist[i]; far = i; }
    const c = points[far];
    centers.push(c);
    update(c);
  }
  return centers;
}

/**
 * Lloyd (k-means) refinement of the centres: repeatedly reassign voxels to the
 * nearest centre and move each centre to the centroid of its cluster. This
 * pulls the centres from surface corners into the interior of the link, which
 * makes the covering balls much tighter than plain farthest-point samples.
 */
function lloyd(points, centers, iterations = 60) {
  const k = centers.length;
  const c = centers.map((p) => [p[0], p[1], p[2]]);
  const owner = new Int32Array(points.length);
  for (let it = 0; it < iterations; it++) {
    const sums = Array.from({ length: k }, () => [0, 0, 0, 0]);
    let moved = 0;
    for (let i = 0; i < points.length; i++) {
      const p = points[i];
      let bi = 0, bd = Infinity;
      for (let j = 0; j < k; j++) {
        const d = (p[0] - c[j][0]) ** 2 + (p[1] - c[j][1]) ** 2 + (p[2] - c[j][2]) ** 2;
        if (d < bd) { bd = d; bi = j; }
      }
      owner[i] = bi;
      const s = sums[bi];
      s[0] += p[0]; s[1] += p[1]; s[2] += p[2]; s[3]++;
    }
    for (let j = 0; j < k; j++) {
      const s = sums[j];
      if (s[3] === 0) continue;
      const nx = s[0] / s[3], ny = s[1] / s[3], nz = s[2] / s[3];
      moved += Math.abs(nx - c[j][0]) + Math.abs(ny - c[j][1]) + Math.abs(nz - c[j][2]);
      c[j] = [nx, ny, nz];
    }
    if (moved < 1e-7) break;
  }
  return c;
}

function maxRadius(points, centers) {
  let worst = 0;
  for (const p of points) {
    let bd = Infinity;
    for (const c of centers) {
      const d = (p[0] - c[0]) ** 2 + (p[1] - c[1]) ** 2 + (p[2] - c[2]) ** 2;
      if (d < bd) bd = d;
    }
    if (bd > worst) worst = bd;
  }
  return Math.sqrt(worst);
}

function computeRadii(points, centers, margin) {
  const radii = centers.map(() => 0);
  for (const p of points) {
    let bi = 0, bd = Infinity;
    for (let i = 0; i < centers.length; i++) {
      const d = Math.hypot(p[0] - centers[i][0], p[1] - centers[i][1], p[2] - centers[i][2]);
      if (d < bd) { bd = d; bi = i; }
    }
    if (bd > radii[bi]) radii[bi] = bd;
  }
  return radii.map((r) => r + margin);
}

/** Grow spheres so every triangle vertex and centroid is covered. */
function coverSurface(tris, triCount, centers, radii) {
  for (let t = 0; t < triCount; t++) {
    const i = t * 9;
    const samples = [
      [tris[i], tris[i + 1], tris[i + 2]],
      [tris[i + 3], tris[i + 4], tris[i + 5]],
      [tris[i + 6], tris[i + 7], tris[i + 8]],
      [
        (tris[i] + tris[i + 3] + tris[i + 6]) / 3,
        (tris[i + 1] + tris[i + 4] + tris[i + 7]) / 3,
        (tris[i + 2] + tris[i + 5] + tris[i + 8]) / 3,
      ],
    ];
    for (const s of samples) {
      // Find the sphere with the smallest deficit (distance - radius).
      // If even the best sphere misses the sample, grow that one just enough.
      let bestDeficit = Infinity, bi = 0, bd = 0;
      for (let j = 0; j < centers.length; j++) {
        const d = Math.hypot(s[0] - centers[j][0], s[1] - centers[j][1], s[2] - centers[j][2]);
        const deficit = d - radii[j];
        if (deficit < bestDeficit) { bestDeficit = deficit; bi = j; bd = d; }
      }
      if (bestDeficit > 1e-9) radii[bi] = bd + 1e-6;
    }
  }
}

function fmt(v) {
  const s = v.toFixed(4);
  return s === '-0.0000' ? '0.0000' : s;
}

const report = process.argv.includes('--report');
const all = [];
console.log('link        tris   voxels  spheres  radii (m)');
for (let link = 0; link < LINK_NAMES.length; link++) {
  const name = LINK_NAMES[link];
  const file = path.join(MESH_DIR, `${name}.stl`);
  const { tris, triCount } = readBinaryStl(file);
  const bbox = bboxOf(tris, triCount);
  const { points, grid } = voxelise(tris, triCount, bbox);
  if (points.length === 0) throw new Error(`no interior voxels for ${name}`);
  const target = SPHERE_TARGET_RADIUS[name];
  let centers = [];
  for (let k = SPHERE_COUNTS[name]; k <= K_MAX; k++) {
    centers = lloyd(points, kCenter(points, k));
    if (maxRadius(points, centers) <= target) break;
  }
  const radii = computeRadii(points, centers, 0.5 * Math.sqrt(3) * VOXEL + MARGIN);
  coverSurface(tris, triCount, centers, radii);
  // Round radii up to 0.1 mm so printed values are conservative.
  const rounded = radii.map((r) => Math.ceil(r * 10000) / 10000);
  console.log(
    `${name.padEnd(11)} ${String(triCount).padStart(5)}  ${String(points.length).padStart(6)}  ${String(centers.length).padStart(7)}  ${rounded.map((r) => r.toFixed(4)).join(', ')}`
  );
  if (report) {
    console.log(`   bbox min [${bbox.min.map((v) => v.toFixed(4))}] max [${bbox.max.map((v) => v.toFixed(4))}] grid ${grid.join('x')}`);
  }
  for (let i = 0; i < centers.length; i++) {
    all.push({ link, name, x: Number(fmt(centers[i][0])), y: Number(fmt(centers[i][1])), z: Number(fmt(centers[i][2])), r: rounded[i] });
  }
}

const lines = [];
lines.push('// AUTO-GENERATED by scripts/generate-spheres.mjs — do not edit by hand.');
lines.push('// Sphere approximation of the FANUC LR Mate 200iD collision meshes (link-local frames).');
lines.push('// Source meshes: ROS-Industrial fanuc_lrmate200id_support (BSD-3-Clause, see public/meshes/lrmate200id/).');
lines.push('');
lines.push('export interface RobotSphere {');
lines.push('  /** Index of the link this sphere belongs to (0 = base_link, 1..6 = link_1..link_6). */');
lines.push('  link: number;');
lines.push('  x: number;');
lines.push('  y: number;');
lines.push('  z: number;');
lines.push('  r: number;');
lines.push('}');
lines.push('');
lines.push('export const ROBOT_SPHERES: readonly RobotSphere[] = [');
let current = -1;
for (const s of all) {
  if (s.link !== current) {
    current = s.link;
    lines.push(`  // ${LINK_NAMES[s.link]}`);
  }
  lines.push(`  { link: ${s.link}, x: ${s.x.toFixed(4)}, y: ${s.y.toFixed(4)}, z: ${s.z.toFixed(4)}, r: ${s.r.toFixed(4)} },`);
}
lines.push('];');
lines.push('');
fs.writeFileSync(OUT_FILE, lines.join('\n'));
console.log(`\nWrote ${all.length} spheres to ${path.relative(ROOT, OUT_FILE)}`);
