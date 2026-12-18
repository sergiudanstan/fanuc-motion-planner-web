import { describe, expect, it } from 'vitest';
import { planMotion } from '../src/planner/plan';
import { Rng } from '../src/planner/rng';
import { DEFAULT_PLANNER_SETTINGS, DEFAULT_SIMPLIFY_SETTINGS } from '../src/planner/types';
import { CollisionChecker, robotKinematics } from '../src/robot';
import { SCENE_PRESETS } from '../src/scenes/presets';

describe('RRT-Connect planner on all preset scenes', () => {
  for (const preset of SCENE_PRESETS) {
    it(`solves preset scene "${preset.id}" with a collision-free trajectory`, () => {
      const checker = new CollisionChecker(robotKinematics, preset.obstacles, { floorZ: preset.floorZ });

      const startCheck = checker.check(preset.start);
      expect(startCheck.valid, `${preset.id} start invalid: ${JSON.stringify(startCheck)}`).toBe(true);

      const goalCheck = checker.check(preset.goal);
      expect(goalCheck.valid, `${preset.id} goal invalid: ${JSON.stringify(goalCheck)}`).toBe(true);

      const rng = new Rng(42);
      const res = planMotion(
        checker,
        preset.start,
        preset.goal,
        { ...DEFAULT_PLANNER_SETTINGS, maxIterations: 5000 },
        DEFAULT_SIMPLIFY_SETTINGS,
        rng,
      );

      expect(res.solved, `${preset.id} failed: ${res.failure}`).toBe(true);
      expect(res.trajectory.length).toBeGreaterThanOrEqual(2);
      expect(res.statesChecked).toBeGreaterThan(0);

      // Verify every state and segment along the returned trajectory is valid
      for (let i = 0; i < res.trajectory.length; i++) {
        expect(checker.isValid(res.trajectory[i])).toBe(true);
        if (i > 0) {
          expect(checker.isValidSegment(res.trajectory[i - 1], res.trajectory[i], 0.05)).toBe(true);
        }
      }
    });
  }
});
