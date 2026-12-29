import type { AcroRates, AnimationMode, EntityAnimationSpec } from '../types/groundstation';

const GOLDEN_ANGLE_RAD = 2.39996322972865332;
const TWO_PI = Math.PI * 2.0;

export function wrapTwoPi(rad: number): number {
  let r = rad % TWO_PI;
  if (r < 0) r += TWO_PI;
  return r;
}

export function makeDefaultAnimationSpec(
  mode: AnimationMode,
  sequenceIdx = 0
): EntityAnimationSpec {
  const phase = wrapTwoPi(Math.max(0, sequenceIdx) * GOLDEN_ANGLE_RAD);
  if (mode === 'floating_bob_and_breathe') {
    return {
      mode,
      bob_amp_m: 0.045,
      bob_freq_hz: 0.45,
      scale_amp_ratio: 0.025,
      scale_freq_hz: 0.60,
      corner_pulse_m: 0.035,
      emissive_pulse_ratio: 0.08,
      spin_deg_s: 40.0,
      phase_offset_rad: phase,
    };
  }
  if (mode === 'grounded_breathe') {
    return {
      mode,
      bob_amp_m: 0.035,
      bob_freq_hz: 0.42,
      scale_amp_ratio: 0.022,
      scale_freq_hz: 0.58,
      corner_pulse_m: 0.032,
      emissive_pulse_ratio: 0.08,
      spin_deg_s: 40.0,
      phase_offset_rad: phase,
    };
  }
  if (mode === 'spin_and_bob') {
    return {
      mode,
      bob_amp_m: 0.055,
      bob_freq_hz: 0.65,
      scale_amp_ratio: 0.045,
      scale_freq_hz: 0.90,
      corner_pulse_m: 0.020,
      emissive_pulse_ratio: 0.12,
      spin_deg_s: 48.0,
      phase_offset_rad: phase,
    };
  }
  return {
    mode: 'none',
    bob_amp_m: 0,
    bob_freq_hz: 0.45,
    scale_amp_ratio: 0,
    scale_freq_hz: 0.60,
    corner_pulse_m: 0,
    emissive_pulse_ratio: 0,
    spin_deg_s: 0,
    phase_offset_rad: 0,
  };
}

export function resolveEntityAnimationSpec(
  baseSpec: Partial<EntityAnimationSpec> | undefined,
  overrideSpec: Partial<EntityAnimationSpec> | undefined,
  sequenceIdx = 0
): EntityAnimationSpec {
  const mode: AnimationMode =
    (overrideSpec?.mode as AnimationMode | undefined) ??
    (baseSpec?.mode as AnimationMode | undefined) ??
    'none';
  const def = makeDefaultAnimationSpec(mode, sequenceIdx);
  return {
    ...def,
    ...(baseSpec ?? {}),
    ...(overrideSpec ?? {}),
    mode,
  };
}

export interface EvaluatedAnimationSample {
  world_z_offset_m: number;
  local_spin_rad: number;
  scale_y: number;
  scale_z: number;
  grounded_base_shift_z_m: number;
  corner_expand_m: number;
  emissive_gain: number;
}

/**
 * Exact 1:1 analytical mirror of C++ `VirtualEntityGeometryBuilder::evaluate_animation()`
 * in `core/compositor/virtual_entity_geometry.cpp`.
 */
export function evaluateEntityAnimationAtSeconds(
  spec: EntityAnimationSpec,
  halfHeightM: number,
  tSeconds: number
): EvaluatedAnimationSample {
  if (!spec || spec.mode === 'none') {
    return {
      world_z_offset_m: 0,
      local_spin_rad: 0,
      scale_y: 1,
      scale_z: 1,
      grounded_base_shift_z_m: 0,
      corner_expand_m: 0,
      emissive_gain: 1,
    };
  }

  const wBob = TWO_PI * spec.bob_freq_hz * tSeconds + spec.phase_offset_rad;
  const wScl =
    TWO_PI * spec.scale_freq_hz * tSeconds + spec.phase_offset_rad + Math.PI / 3.0;
  const sWave = Math.sin(wScl);

  if (spec.mode === 'floating_bob_and_breathe') {
    const sc = Math.max(0.25, 1.0 + spec.scale_amp_ratio * sWave);
    return {
      world_z_offset_m: spec.bob_amp_m * Math.sin(wBob),
      local_spin_rad: 0,
      scale_y: sc,
      scale_z: sc,
      grounded_base_shift_z_m: 0,
      corner_expand_m: 0.5 * spec.corner_pulse_m * (1.0 + sWave),
      emissive_gain: Math.max(0.2, 1.0 + spec.emissive_pulse_ratio * sWave),
    };
  }

  if (spec.mode === 'grounded_breathe') {
    const nonNegBreath = 0.5 * (1.0 + sWave);
    const scaleY = Math.max(0.25, 1.0 + spec.scale_amp_ratio * sWave);
    const scaleZ = 1.0 + Math.max(0, spec.scale_amp_ratio) * nonNegBreath;
    return {
      world_z_offset_m: 0.5 * Math.max(0, spec.bob_amp_m) * (1.0 - Math.cos(wBob)),
      local_spin_rad: 0,
      scale_y: scaleY,
      scale_z: scaleZ,
      grounded_base_shift_z_m: (scaleZ - 1.0) * halfHeightM,
      corner_expand_m: Math.max(0, spec.corner_pulse_m) * nonNegBreath,
      emissive_gain: Math.max(0.2, 1.0 + spec.emissive_pulse_ratio * sWave),
    };
  }

  // spin_and_bob
  const sc = Math.max(0.25, 1.0 + spec.scale_amp_ratio * sWave);
  return {
    world_z_offset_m: spec.bob_amp_m * Math.sin(wBob),
    local_spin_rad: wrapTwoPi((spec.spin_deg_s * Math.PI) / 180.0 * tSeconds + spec.phase_offset_rad),
    scale_y: sc,
    scale_z: sc,
    grounded_base_shift_z_m: 0,
    corner_expand_m: 0.5 * spec.corner_pulse_m * (1.0 + sWave),
    emissive_gain: Math.max(0.2, 1.0 + spec.emissive_pulse_ratio * sWave),
  };
}

/**
 * Mirrors C++ `ElrsHidController::evaluate_actual_rate_deg_s()` for Pilot Profile rate curves.
 */
export function evaluateActualRateDegS(stickNorm: number, curve: AcroRates): number {
  const clamped = Math.max(-1, Math.min(1, stickNorm));
  const absS = Math.abs(clamped);
  if (absS <= curve.stick_deadband) return 0;
  const x = (absS - curve.stick_deadband) / Math.max(1e-6, 1.0 - curve.stick_deadband);
  const expoFactor = (1.0 - curve.expo) * x + curve.expo * x * x * x;
  const linPart = curve.center_sensitivity_deg_s * x;
  const highPart =
    Math.max(0, curve.max_rate_deg_s - curve.center_sensitivity_deg_s) * expoFactor * x;
  return Math.sign(clamped) * (linPart + highPart);
}
