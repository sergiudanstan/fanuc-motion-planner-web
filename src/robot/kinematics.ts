import type { FixedFrameSpec, RobotModel } from './lrmate200id';
import {
  copy4,
  identity4,
  multiply4,
  normalize3,
  pose4,
  rotationAxis4,
  transformPoint4,
  type Mat4,
  type Vec3,
} from './math';

export interface ToolPose {
  /** 4x4 world transform of the tool frame (row-major). */
  matrix: Mat4;
  /** Origin of the tool frame in world coordinates. */
  position: Vec3;
}

/**
 * Forward kinematics for a serial chain described by URDF joint values.
 *
 * Every revolute joint contributes the transform
 *     T_parent_child(q) = T(origin.xyz) * R(origin.rpy) * R(axis, q)
 * exactly as specified by the URDF <joint> element. Fixed frames (base,
 * flange, tool0) are evaluated with the same convention.
 */
export class RobotKinematics {
  readonly model: RobotModel;
  readonly dof: number;
  readonly lower: readonly number[];
  readonly upper: readonly number[];
  readonly velocityLimits: readonly number[];

  private readonly jointOrigins: Mat4[];
  private readonly axes: Vec3[];
  private readonly toolOrigin: Mat4;

  // Scratch buffers reused by every query to keep the hot collision loop
  // allocation-free (the class is used from a single thread at a time).
  private readonly scratchCur = identity4();
  private readonly scratchTmp = identity4();
  private readonly scratchRot = identity4();
  private readonly scratchLinks: Mat4[];

  constructor(model: RobotModel) {
    this.model = model;
    this.dof = model.joints.length;
    this.jointOrigins = model.joints.map((j) => pose4(j.originXyz, j.originRpy));
    this.axes = model.joints.map((j) => normalize3(j.axis));
    this.lower = model.joints.map((j) => j.lower);
    this.upper = model.joints.map((j) => j.upper);
    this.velocityLimits = model.joints.map((j) => j.velocity);
    this.toolOrigin = pose4(model.toolFrame.originXyz, model.toolFrame.originRpy);
    this.scratchLinks = model.links.map(() => identity4());
  }

  /** World transforms of every link (index 0 = base_link, always identity). */
  linkTransforms(q: ArrayLike<number>, out?: Mat4[]): Mat4[] {
    const targets = out ?? this.model.links.map(() => identity4());
    while (targets.length < this.model.links.length) targets.push(identity4());
    const cur = this.scratchCur;
    const tmp = this.scratchTmp;
    const rot = this.scratchRot;
    for (let i = 0; i < 16; i++) cur[i] = i % 5 === 0 ? 1 : 0;
    copy4(cur, targets[0]);
    for (let j = 0; j < this.dof; j++) {
      multiply4(cur, this.jointOrigins[j], tmp);
      rotationAxis4(this.axes[j], q[j], rot);
      multiply4(tmp, rot, cur);
      copy4(cur, targets[j + 1]);
    }
    return targets;
  }

  /** World transform of the ROS-Industrial tool0 frame. */
  toolTransform(q: ArrayLike<number>, out?: Mat4): Mat4 {
    const links = this.linkTransforms(q, this.scratchLinks);
    const target = out ?? identity4();
    return multiply4(links[this.model.toolFrame.parentLink], this.toolOrigin, target);
  }

  /** Tool position and matrix in one call. */
  toolPose(q: ArrayLike<number>): ToolPose {
    const matrix = this.toolTransform(q);
    const p: Vec3 = [0, 0, 0];
    transformPoint4(matrix, 0, 0, 0, p);
    return { matrix, position: p };
  }

  /** Evaluate any fixed frame attached to a link (e.g. the Fanuc 'base' frame). */
  fixedFrameTransform(frame: FixedFrameSpec, links: Mat4[]): Mat4 {
    return multiply4(links[frame.parentLink], pose4(frame.originXyz, frame.originRpy));
  }

  /** True when every joint of q lies inside its URDF limits. */
  withinLimits(q: ArrayLike<number>, eps = 1e-9): boolean {
    for (let j = 0; j < this.dof; j++) {
      const v = q[j];
      if (!Number.isFinite(v) || v < this.lower[j] - eps || v > this.upper[j] + eps) return false;
    }
    return true;
  }

  /** Clamp a configuration to the joint limits (returns a new array). */
  clampToLimits(q: ArrayLike<number>): number[] {
    const out = new Array<number>(this.dof);
    for (let j = 0; j < this.dof; j++) {
      const v = q[j];
      out[j] = Math.min(this.upper[j], Math.max(this.lower[j], Number.isFinite(v) ? v : 0));
    }
    return out;
  }
}
