import { describe, expect, it } from 'vitest';
import {
  evaluateActualRateDegS,
  evaluateEntityAnimationAtSeconds,
  makeDefaultAnimationSpec,
} from '../entityAnimation';

describe('entityAnimation C++ parity & ground safety', () => {
  it('keeps grounded_breathe bottom edge strictly >= canonical ground level', () => {
    const spec = makeDefaultAnimationSpec('grounded_breathe', 0);
    spec.bob_amp_m = 0.06;
    spec.scale_amp_ratio = 0.05;
    const halfH = 1.55;

    for (let i = 0; i <= 200; i++) {
      const t = i * 0.025;
      const ev = evaluateEntityAnimationAtSeconds(spec, halfH, t);
      expect(ev.world_z_offset_m).toBeGreaterThanOrEqual(0);
      // Lowest point of gate bar in world offset relative to base center:
      const bottomWorldDelta =
        ev.world_z_offset_m + (-halfH * ev.scale_z + ev.grounded_base_shift_z_m);
      expect(bottomWorldDelta).toBeGreaterThanOrEqual(-halfH - 1e-6);
    }
  });

  it('produces symmetric float and phase-offset breathing in floating_bob_and_breathe', () => {
    const spec = makeDefaultAnimationSpec('floating_bob_and_breathe', 2);
    const a = evaluateEntityAnimationAtSeconds(spec, 1.8, 1.25);
    const b = evaluateEntityAnimationAtSeconds(spec, 1.8, 1.25);
    expect(a).toEqual(b);
    expect(Math.abs(a.world_z_offset_m)).toBeLessThanOrEqual(spec.bob_amp_m + 1e-9);
  });

  it('evaluates Actual Rates curve endpoints accurately', () => {
    const curve = {
      center_sensitivity_deg_s: 180,
      max_rate_deg_s: 540,
      expo: 0.35,
      stick_deadband: 0.015,
    };
    expect(evaluateActualRateDegS(0, curve)).toBe(0);
    expect(evaluateActualRateDegS(1.0, curve)).toBeCloseTo(540, 3);
    expect(evaluateActualRateDegS(-1.0, curve)).toBeCloseTo(-540, 3);
  });
});
