import { describe, expect, it } from 'vitest';
import fkReference from './fixtures/fk_reference.json';
import { LRMATE200ID, robotKinematics } from '../src/robot';

const TOL = 1e-9;

describe('FK cross-check against shared fk_reference.json (20 configs x 10 frames)', () => {
  for (const cfg of fkReference.configurations) {
    it(`matches all 10 link frames within ${TOL} for "${cfg.name}"`, () => {
      const links = robotKinematics.linkTransforms(cfg.q);
      const baseFrame = robotKinematics.fixedFrameTransform(LRMATE200ID.baseFrame, links);
      const flangeFrame = links[6]; // link_6-flange is identity
      const tool0Frame = robotKinematics.toolTransform(cfg.q);

      const computed: Record<string, number[]> = {
        base_link: links[0],
        link_1: links[1],
        link_2: links[2],
        link_3: links[3],
        link_4: links[4],
        link_5: links[5],
        link_6: links[6],
        base: baseFrame,
        flange: flangeFrame,
        tool0: tool0Frame,
      };

      const refFrames = cfg.frames as Record<string, number[][]>;
      for (const [frameName, refMat] of Object.entries(refFrames)) {
        const actual = computed[frameName];
        expect(actual, `Missing frame ${frameName}`).toBeDefined();
        for (let r = 0; r < 4; r++) {
          for (let c = 0; c < 4; c++) {
            const diff = Math.abs(actual[r * 4 + c] - refMat[r][c]);
            expect(
              diff,
              `${cfg.name} frame=${frameName} [${r},${c}]: actual=${actual[r * 4 + c]} ref=${refMat[r][c]} diff=${diff}`,
            ).toBeLessThan(TOL);
          }
        }
      }
    });
  }
});
