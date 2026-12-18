import { RobotKinematics } from './kinematics';
import { LRMATE200ID } from './lrmate200id';

export * from './lrmate200id';
export * from './kinematics';
export * from './collision';
export { ROBOT_SPHERES } from './sphereModel';
export * from './math';

/** Shared kinematics instance for the FANUC LR Mate 200iD. */
export const robotKinematics = new RobotKinematics(LRMATE200ID);

/** Neutral (all zeros) configuration. */
export const ZERO_CONFIG: readonly number[] = [0, 0, 0, 0, 0, 0];
