import { degToRad, type Vec3 } from './math';

/**
 * Kinematic description of a serial robot, transcribed from URDF values.
 * Link indices are 0..dof in chain order (0 = base_link).
 */
export interface LinkSpec {
  name: string;
  /** Visual mesh file name (served from /meshes/lrmate200id/). */
  visualMesh: string;
  /** Display colour for the visual mesh. */
  color: string;
  /** Short human-readable description. */
  label: string;
}

export interface JointSpec {
  name: string;
  parentLink: number;
  childLink: number;
  originXyz: Vec3;
  originRpy: Vec3;
  axis: Vec3;
  lower: number;
  upper: number;
  velocity: number;
  effort: number;
}

export interface FixedFrameSpec {
  name: string;
  parentLink: number;
  originXyz: Vec3;
  originRpy: Vec3;
}

export interface RobotModel {
  name: string;
  dof: number;
  links: LinkSpec[];
  joints: JointSpec[];
  baseFrame: FixedFrameSpec;
  toolFrame: FixedFrameSpec;
  source: string;
}

const FANUC_YELLOW = '#f2b705';
const FANUC_GRAY = '#9aa0a6';
const FANUC_BLACK = '#24272b';

/**
 * FANUC LR Mate 200iD (standard /7C variant, "J1 - Normal Range").
 *
 * All origins, axes, limits and velocities are taken verbatim from the
 * ROS-Industrial URDF macro:
 *   fanuc_lrmate200id_support/urdf/lrmate200id_macro.xacro
 * (values in the xacro are `radians(deg)` of the degree numbers below).
 */
export const LRMATE200ID: RobotModel = {
  name: 'FANUC LR Mate 200iD',
  dof: 6,
  source: 'ros-industrial/fanuc — fanuc_lrmate200id_support/urdf/lrmate200id_macro.xacro',
  links: [
    { name: 'base_link', visualMesh: 'base_link.stl', color: FANUC_GRAY, label: 'Base' },
    { name: 'link_1', visualMesh: 'link_1.stl', color: FANUC_YELLOW, label: 'J1 turret' },
    { name: 'link_2', visualMesh: 'link_2.stl', color: FANUC_YELLOW, label: 'Upper arm' },
    { name: 'link_3', visualMesh: 'link_3.stl', color: FANUC_YELLOW, label: 'Elbow' },
    { name: 'link_4', visualMesh: 'link_4.stl', color: FANUC_YELLOW, label: 'Forearm' },
    { name: 'link_5', visualMesh: 'link_5.stl', color: FANUC_YELLOW, label: 'Wrist' },
    { name: 'link_6', visualMesh: 'link_6.stl', color: FANUC_BLACK, label: 'Flange' },
  ],
  joints: [
    {
      name: 'joint_1', parentLink: 0, childLink: 1,
      originXyz: [0, 0, 0.33], originRpy: [0, 0, 0],
      axis: [0, 0, 1], lower: degToRad(-170), upper: degToRad(170), velocity: degToRad(450), effort: 0,
    },
    {
      name: 'joint_2', parentLink: 1, childLink: 2,
      originXyz: [0.05, 0, 0], originRpy: [0, 0, 0],
      axis: [0, 1, 0], lower: degToRad(-100), upper: degToRad(145), velocity: degToRad(380), effort: 0,
    },
    {
      name: 'joint_3', parentLink: 2, childLink: 3,
      originXyz: [0, 0, 0.33], originRpy: [0, 0, 0],
      axis: [0, -1, 0], lower: degToRad(-70), upper: degToRad(205), velocity: degToRad(520), effort: 0,
    },
    {
      name: 'joint_4', parentLink: 3, childLink: 4,
      originXyz: [0, 0, 0.035], originRpy: [0, 0, 0],
      axis: [-1, 0, 0], lower: degToRad(-190), upper: degToRad(190), velocity: degToRad(550), effort: 0,
    },
    {
      name: 'joint_5', parentLink: 4, childLink: 5,
      originXyz: [0.335, 0, 0], originRpy: [0, 0, 0],
      axis: [0, -1, 0], lower: degToRad(-125), upper: degToRad(125), velocity: degToRad(545), effort: 0,
    },
    {
      name: 'joint_6', parentLink: 5, childLink: 6,
      originXyz: [0.08, 0, 0], originRpy: [0, 0, 0],
      axis: [-1, 0, 0], lower: degToRad(-360), upper: degToRad(360), velocity: degToRad(1000), effort: 0,
    },
  ],
  // ROS-Industrial 'base' frame: base_link -> Fanuc world coordinates.
  baseFrame: { name: 'base', parentLink: 0, originXyz: [0, 0, 0.33], originRpy: [0, 0, 0] },
  // ROS-Industrial 'tool0' frame: all-zeros Fanuc tool frame on the flange.
  toolFrame: { name: 'tool0', parentLink: 6, originXyz: [0, 0, 0], originRpy: [Math.PI, -Math.PI / 2, 0] },
};
