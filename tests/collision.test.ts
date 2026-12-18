import { describe, expect, it } from 'vitest';
import {
  capsuleCapsuleOverlap,
  sphereCapsuleOverlap,
  sphereCuboidOverlap,
  sphereSphereOverlap,
  type CapsuleObstacle,
  type CuboidObstacle,
} from '../src/geometry/primitives';
import { CollisionChecker, ZERO_CONFIG, degToRad, robotKinematics } from '../src/robot';

describe('Collision geometry primitives', () => {
  it('detects sphere-sphere overlap and separation', () => {
    expect(sphereSphereOverlap([0, 0, 0], 0.5, [0.9, 0, 0], 0.5)).toBe(true);
    expect(sphereSphereOverlap([0, 0, 0], 0.5, [1.0, 0, 0], 0.5)).toBe(true);
    expect(sphereSphereOverlap([0, 0, 0], 0.5, [1.01, 0, 0], 0.5)).toBe(false);
  });

  it('detects sphere-cuboid overlap for axis-aligned and rotated cuboids', () => {
    const box: CuboidObstacle = {
      id: 'b1',
      name: 'Box',
      type: 'cuboid',
      center: [0, 0, 0],
      halfExtents: [0.5, 0.2, 0.2],
      rotation: [0, 0, 0],
    };
    expect(sphereCuboidOverlap([0.55, 0, 0], 0.1, box)).toBe(true);
    expect(sphereCuboidOverlap([0.65, 0, 0], 0.1, box)).toBe(false);

    // Rotate box 90 deg around Z -> long axis is now Y (halfExtent 0.5 along Y, 0.2 along X)
    const rotBox: CuboidObstacle = { ...box, rotation: [0, 0, Math.PI / 2] };
    expect(sphereCuboidOverlap([0, 0.55, 0], 0.1, rotBox)).toBe(true);
    expect(sphereCuboidOverlap([0.45, 0, 0], 0.1, rotBox)).toBe(false);
  });

  it('detects sphere-capsule and capsule-capsule overlap', () => {
    const cap: CapsuleObstacle = {
      id: 'c1',
      name: 'Cap',
      type: 'capsule',
      a: [0, 0, 0],
      b: [0, 0, 1],
      radius: 0.1,
    };
    expect(sphereCapsuleOverlap([0.15, 0, 0.5], 0.1, cap)).toBe(true);
    expect(sphereCapsuleOverlap([0.25, 0, 0.5], 0.1, cap)).toBe(false);
    // Endcap test
    expect(sphereCapsuleOverlap([0, 0, 1.18], 0.1, cap)).toBe(true);
    expect(sphereCapsuleOverlap([0, 0, 1.25], 0.1, cap)).toBe(false);

    const cap2: CapsuleObstacle = {
      id: 'c2',
      name: 'Cap2',
      type: 'capsule',
      a: [0.15, -0.5, 0.5],
      b: [0.15, 0.5, 0.5],
      radius: 0.1,
    };
    expect(capsuleCapsuleOverlap(cap, cap2)).toBe(true);
  });
});

describe('Robot CollisionChecker', () => {
  it('accepts zero configuration in empty workspace', () => {
    const checker = new CollisionChecker(robotKinematics, [], { floorZ: 0 });
    expect(checker.check(ZERO_CONFIG).valid).toBe(true);
  });

  it('rejects out-of-limit configurations', () => {
    const checker = new CollisionChecker(robotKinematics, [], { floorZ: 0 });
    const res = checker.check([degToRad(200), 0, 0, 0, 0, 0]);
    expect(res.valid).toBe(false);
    expect(res.reason).toBe('limits');
  });

  it('detects floor collision when arm dips below z = 0', () => {
    const checker = new CollisionChecker(robotKinematics, [], { floorZ: 0 });
    // Pitching J2 forward by 95 deg drives the forearm/flange below z = 0
    const res = checker.check([0, degToRad(95), 0, 0, 0, 0]);
    expect(res.valid).toBe(false);
    expect(res.reason).toBe('floor');
  });

  it('detects obstacle collision at tool position', () => {
    const toolPos = robotKinematics.toolPose(ZERO_CONFIG).position;
    const checker = new CollisionChecker(robotKinematics, [
      { id: 'hit', name: 'Hit', type: 'sphere', center: toolPos, radius: 0.05 },
    ]);
    const res = checker.check(ZERO_CONFIG);
    expect(res.valid).toBe(false);
    expect(res.reason).toBe('obstacle');
    expect(res.obstacleId).toBe('hit');
  });

  it('detects self-collision when arm folds tightly back onto base', () => {
    const checker = new CollisionChecker(robotKinematics, [], { floorZ: null });
    // Fold J2 back and J3 sharply down so forearm/wrist intersects base/link_1
    const folded = [0, degToRad(-40), degToRad(-65), 0, degToRad(-90), 0];
    const res = checker.check(folded);
    expect(res.valid).toBe(false);
    expect(res.reason).toBe('self');
  });
});
