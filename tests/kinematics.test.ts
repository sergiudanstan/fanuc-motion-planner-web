import { describe, expect, it } from 'vitest';
import { LRMATE200ID, ZERO_CONFIG, degToRad, robotKinematics } from '../src/robot';

function expectVec3Close(actual: readonly number[], expected: readonly number[], tol = 1e-6): void {
  expect(actual.length).toBe(3);
  for (let i = 0; i < 3; i++) {
    expect(actual[i]).toBeCloseTo(expected[i], -Math.log10(tol));
  }
}

describe('RobotKinematics (FANUC LR Mate 200iD)', () => {
  it('computes exact hand-derived link & tool0 poses at all-zero configuration', () => {
    const links = robotKinematics.linkTransforms(ZERO_CONFIG);
    // base_link = identity
    expectVec3Close([links[0][3], links[0][7], links[0][11]], [0, 0, 0]);
    // link_1: z = 0.330
    expectVec3Close([links[1][3], links[1][7], links[1][11]], [0, 0, 0.33]);
    // link_2: x = 0.050, z = 0.330
    expectVec3Close([links[2][3], links[2][7], links[2][11]], [0.05, 0, 0.33]);
    // link_3: x = 0.050, z = 0.660
    expectVec3Close([links[3][3], links[3][7], links[3][11]], [0.05, 0, 0.66]);
    // link_4: x = 0.050, z = 0.695
    expectVec3Close([links[4][3], links[4][7], links[4][11]], [0.05, 0, 0.695]);
    // link_5: x = 0.385, z = 0.695
    expectVec3Close([links[5][3], links[5][7], links[5][11]], [0.385, 0, 0.695]);
    // link_6 / flange: x = 0.465, z = 0.695
    expectVec3Close([links[6][3], links[6][7], links[6][11]], [0.465, 0, 0.695]);

    const tool = robotKinematics.toolPose(ZERO_CONFIG);
    expectVec3Close(tool.position, [0.465, 0, 0.695]);
    // tool0 rpy = [pi, -pi/2, 0] -> R = [[0,0,1],[0,-1,0],[1,0,0]]
    expect(tool.matrix[0]).toBeCloseTo(0, 6);
    expect(tool.matrix[2]).toBeCloseTo(1, 6);
    expect(tool.matrix[5]).toBeCloseTo(-1, 6);
    expect(tool.matrix[8]).toBeCloseTo(1, 6);
  });

  it('rotates J1 (+Z) by +90 deg as expected', () => {
    const q = [Math.PI / 2, 0, 0, 0, 0, 0];
    const tool = robotKinematics.toolPose(q);
    // Rotating (0.465, 0, 0.695) by +90 deg around Z gives (0, 0.465, 0.695)
    expectVec3Close(tool.position, [0, 0.465, 0.695]);
  });

  it('rotates J2 (+Y) by +90 deg (tips upper arm forward along +X)', () => {
    const q = [0, Math.PI / 2, 0, 0, 0, 0];
    const tool = robotKinematics.toolPose(q);
    // Relative to J2 origin (0.05, 0, 0.33), tool offset at zero is dx=0.415, dz=0.365.
    // Ry(+90) maps (dx, 0, dz) -> (dz, 0, -dx) = (0.365, 0, -0.415).
    // Final position = (0.05 + 0.365, 0, 0.33 - 0.415) = (0.415, 0, -0.085).
    expectVec3Close(tool.position, [0.415, 0, -0.085]);
  });

  it('rotates J3 (-Y) by +90 deg (pitches forearm upward along +Z)', () => {
    const q = [0, 0, Math.PI / 2, 0, 0, 0];
    const tool = robotKinematics.toolPose(q);
    // Relative to J3 origin (0.05, 0, 0.66), tool offset at zero is dx=0.415, dz=0.035.
    // Rotation around -Y by +90 deg is Ry(-90): (dx, 0, dz) -> (-dz, 0, dx) = (-0.035, 0, 0.415).
    // Final position = (0.05 - 0.035, 0, 0.66 + 0.415) = (0.015, 0, 1.075).
    expectVec3Close(tool.position, [0.015, 0, 1.075]);
  });

  it('rotates J5 (-Y) by -90 deg (pitches flange down along -Z)', () => {
    const q = [0, 0, 0, 0, -Math.PI / 2, 0];
    const tool = robotKinematics.toolPose(q);
    // Relative to J5 origin (0.385, 0, 0.695), flange is at +0.080 along X.
    // Axis is -Y, angle is -pi/2 -> equivalent to Ry(+pi/2), which maps (+0.08, 0, 0) -> (0, 0, -0.08).
    expectVec3Close(tool.position, [0.385, 0, 0.615]);
  });

  it('enforces URDF joint limits accurately', () => {
    expect(robotKinematics.withinLimits(ZERO_CONFIG)).toBe(true);
    expect(robotKinematics.withinLimits(LRMATE200ID.joints.map((j) => j.lower))).toBe(true);
    expect(robotKinematics.withinLimits(LRMATE200ID.joints.map((j) => j.upper))).toBe(true);
    expect(robotKinematics.withinLimits([degToRad(171), 0, 0, 0, 0, 0])).toBe(false);
    expect(robotKinematics.withinLimits([0, degToRad(-101), 0, 0, 0, 0])).toBe(false);
    expect(robotKinematics.withinLimits([0, 0, degToRad(206), 0, 0, 0])).toBe(false);
  });
});
