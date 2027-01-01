#include "ar_fpv/visual_design/design_tokens.hpp"

#include <algorithm>
#include <cmath>

namespace ar_fpv::visual_design {
namespace {

Eigen::Vector3f clamp_rgb(const Eigen::Vector3f& c) noexcept {
  return {
      std::clamp(c.x(), 0.0f, 1.0f),
      std::clamp(c.y(), 0.0f, 1.0f),
      std::clamp(c.z(), 0.0f, 1.0f)};
}

DualPolarityMaterial make_token_mat(
    const Eigen::Vector3f& accent,
    const Eigen::Vector3f& core_tint,
    const Eigen::Vector3f& corona_tint,
    float core_a = 0.96f,
    float accent_a = 0.88f,
    float corona_a = 0.42f,
    float chassis_a = 0.68f) noexcept {
  DualPolarityMaterial m{};
  m.accent_rgb = clamp_rgb(accent);
  m.core_rgb = clamp_rgb(core_tint);
  m.corona_rgb = clamp_rgb(corona_tint);
  // Smoked obsidian chassis subtly tinted (8%) by the semantic hue so dark frames feel integrated
  m.chassis_rgb = clamp_rgb(Eigen::Vector3f(0.038f, 0.056f, 0.088f) + 0.085f * m.accent_rgb);
  m.core_alpha = core_a;
  m.accent_alpha = accent_a;
  m.corona_alpha = corona_a;
  m.chassis_alpha = chassis_a;
  return m;
}

}  // namespace

ExposureAdaptationScale resolve_exposure_adaptation(AmbientExposureProfile profile) noexcept {
  switch (profile) {
    case AmbientExposureProfile::kBrightDaylightGlare:
      return {
          .chassis_alpha_scale = 1.20f,
          .core_alpha_scale = 1.04f,
          .corona_alpha_scale = 1.12f,
          .corona_width_scale = 1.05f,
          .core_whiteness_boost = 0.10f,
      };
    case AmbientExposureProfile::kTwilightHangar:
      return {
          .chassis_alpha_scale = 0.78f,
          .core_alpha_scale = 0.90f,
          .corona_alpha_scale = 0.92f,
          .corona_width_scale = 1.18f,
          .core_whiteness_boost = -0.04f,
      };
    case AmbientExposureProfile::kHighContrastCompetitive:
      return {
          .chassis_alpha_scale = 1.18f,
          .core_alpha_scale = 1.05f,
          .corona_alpha_scale = 0.78f,
          .corona_width_scale = 0.85f,
          .core_whiteness_boost = 0.14f,
      };
    case AmbientExposureProfile::kStandardOutdoor:
    default:
      return {};
  }
}

std::string_view exposure_profile_to_string(AmbientExposureProfile profile) noexcept {
  switch (profile) {
    case AmbientExposureProfile::kBrightDaylightGlare:
      return "bright_daylight_glare";
    case AmbientExposureProfile::kTwilightHangar:
      return "twilight_hangar";
    case AmbientExposureProfile::kHighContrastCompetitive:
      return "high_contrast_competitive";
    case AmbientExposureProfile::kStandardOutdoor:
    default:
      return "standard_outdoor";
  }
}

AmbientExposureProfile exposure_profile_from_string(std::string_view name) noexcept {
  if (name == "bright_daylight_glare" || name == "daylight" || name == "glare") {
    return AmbientExposureProfile::kBrightDaylightGlare;
  }
  if (name == "twilight_hangar" || name == "twilight" || name == "dark") {
    return AmbientExposureProfile::kTwilightHangar;
  }
  if (name == "high_contrast_competitive" || name == "competitive") {
    return AmbientExposureProfile::kHighContrastCompetitive;
  }
  return AmbientExposureProfile::kStandardOutdoor;
}

DualPolarityMaterial DualPolarityMaterial::from_accent_rgb(
    const Eigen::Vector3f& rgb,
    float opacity_scale) noexcept {
  const Eigen::Vector3f acc = clamp_rgb(rgb);
  const Eigen::Vector3f core = clamp_rgb(0.42f * acc + Eigen::Vector3f(0.58f, 0.58f, 0.58f));
  const Eigen::Vector3f cor = clamp_rgb(0.92f * acc + Eigen::Vector3f(0.03f, 0.04f, 0.06f));
  DualPolarityMaterial m = make_token_mat(acc, core, cor);
  m.core_alpha = std::clamp(m.core_alpha * opacity_scale, 0.0f, 1.0f);
  m.accent_alpha = std::clamp(m.accent_alpha * opacity_scale, 0.0f, 1.0f);
  m.corona_alpha = std::clamp(m.corona_alpha * opacity_scale, 0.0f, 1.0f);
  m.chassis_alpha = std::clamp(m.chassis_alpha * opacity_scale, 0.0f, 1.0f);
  return m;
}

DualPolarityMaterial DualPolarityMaterial::adapted(
    AmbientExposureProfile profile,
    float opacity_scale) const noexcept {
  const ExposureAdaptationScale s = resolve_exposure_adaptation(profile);
  DualPolarityMaterial out = *this;
  if (std::abs(s.core_whiteness_boost) > 1e-4f) {
    if (s.core_whiteness_boost > 0.0f) {
      out.core_rgb = clamp_rgb(
          (1.0f - s.core_whiteness_boost) * out.core_rgb +
          s.core_whiteness_boost * Eigen::Vector3f(1.0f, 1.0f, 1.0f));
    } else {
      const float k = -s.core_whiteness_boost;
      out.core_rgb = clamp_rgb((1.0f - k) * out.core_rgb + k * out.accent_rgb);
    }
  }
  out.core_alpha = std::clamp(out.core_alpha * s.core_alpha_scale * opacity_scale, 0.0f, 1.0f);
  out.accent_alpha = std::clamp(out.accent_alpha * s.core_alpha_scale * opacity_scale, 0.0f, 1.0f);
  out.corona_alpha =
      std::clamp(out.corona_alpha * s.corona_alpha_scale * opacity_scale, 0.0f, 1.0f);
  out.chassis_alpha =
      std::clamp(out.chassis_alpha * s.chassis_alpha_scale * opacity_scale, 0.0f, 1.0f);
  return out;
}

DualPolarityMaterial lookup_semantic_material(
    SemanticTokenId token,
    AmbientExposureProfile profile,
    float opacity_scale) noexcept {
  DualPolarityMaterial base{};
  switch (token) {
    case SemanticTokenId::kRaceGateActive:
      base = make_token_mat(
          {0.07f, 0.95f, 0.89f}, {0.84f, 1.00f, 0.98f}, {0.04f, 0.76f, 0.88f},
          0.97f, 0.92f, 0.46f, 0.74f);
      break;
    case SemanticTokenId::kRaceGateUpcoming:
      base = make_token_mat(
          {1.00f, 0.69f, 0.14f}, {1.00f, 0.92f, 0.70f}, {0.94f, 0.52f, 0.08f},
          0.86f, 0.78f, 0.32f, 0.58f);
      break;
    case SemanticTokenId::kRaceGateDormant:
      base = make_token_mat(
          {0.36f, 0.46f, 0.58f}, {0.56f, 0.66f, 0.78f}, {0.24f, 0.32f, 0.42f},
          0.46f, 0.38f, 0.14f, 0.44f);
      break;
    case SemanticTokenId::kRaceGateCleared:
      base = make_token_mat(
          {0.14f, 0.95f, 0.52f}, {0.85f, 1.00f, 0.91f}, {0.08f, 0.80f, 0.44f},
          0.96f, 0.90f, 0.48f, 0.64f);
      break;
    case SemanticTokenId::kRacePersonalBest:
      base = make_token_mat(
          {1.00f, 0.84f, 0.28f}, {1.00f, 0.97f, 0.82f}, {0.82f, 0.48f, 1.00f},
          0.97f, 0.92f, 0.48f, 0.72f);
      break;
    case SemanticTokenId::kWrongWayHazard:
      base = make_token_mat(
          {1.00f, 0.22f, 0.33f}, {1.00f, 0.82f, 0.84f}, {0.92f, 0.10f, 0.24f},
          0.96f, 0.90f, 0.46f, 0.76f);
      break;

    case SemanticTokenId::kPeerFriendly:
      base = make_token_mat(
          {0.22f, 0.76f, 0.98f}, {0.84f, 0.96f, 1.00f}, {0.12f, 0.58f, 0.92f},
          0.94f, 0.86f, 0.38f, 0.66f);
      break;
    case SemanticTokenId::kPeerRivalMagenta:
      base = make_token_mat(
          {0.95f, 0.15f, 0.66f}, {1.00f, 0.80f, 0.94f}, {0.86f, 0.08f, 0.58f},
          0.95f, 0.88f, 0.42f, 0.68f);
      break;
    case SemanticTokenId::kPeerLeaderGold:
      base = make_token_mat(
          {0.98f, 0.80f, 0.10f}, {1.00f, 0.96f, 0.76f}, {0.92f, 0.62f, 0.06f},
          0.96f, 0.90f, 0.42f, 0.70f);
      break;

    case SemanticTokenId::kBattleCandidate:
      base = make_token_mat(
          {0.85f, 0.72f, 0.44f}, {0.96f, 0.92f, 0.80f}, {0.72f, 0.56f, 0.28f},
          0.74f, 0.64f, 0.24f, 0.52f);
      break;
    case SemanticTokenId::kBattleAcquiring:
      base = make_token_mat(
          {1.00f, 0.56f, 0.10f}, {1.00f, 0.90f, 0.68f}, {0.96f, 0.38f, 0.06f},
          0.94f, 0.88f, 0.42f, 0.68f);
      break;
    case SemanticTokenId::kBattleLocked:
      base = make_token_mat(
          {1.00f, 0.15f, 0.27f}, {1.00f, 0.84f, 0.86f}, {0.94f, 0.06f, 0.18f},
          0.98f, 0.94f, 0.52f, 0.76f);
      break;
    case SemanticTokenId::kBattleShield:
      base = make_token_mat(
          {0.14f, 0.84f, 1.00f}, {0.86f, 0.98f, 1.00f}, {0.08f, 0.60f, 0.96f},
          0.95f, 0.88f, 0.46f, 0.64f);
      break;
    case SemanticTokenId::kBattleSonarXray:
      base = make_token_mat(
          {0.68f, 0.36f, 1.00f}, {0.42f, 0.95f, 1.00f}, {0.56f, 0.22f, 0.96f},
          0.90f, 0.80f, 0.40f, 0.46f);
      break;
    case SemanticTokenId::kBattleDepleted:
      base = make_token_mat(
          {0.44f, 0.50f, 0.58f}, {0.66f, 0.72f, 0.78f}, {0.32f, 0.36f, 0.44f},
          0.52f, 0.44f, 0.18f, 0.48f);
      break;

    case SemanticTokenId::kPickupSpeedBoost:
      base = make_token_mat(
          {1.00f, 0.72f, 0.11f}, {1.00f, 0.95f, 0.74f}, {1.00f, 0.48f, 0.06f},
          0.97f, 0.90f, 0.48f, 0.68f);
      break;
    case SemanticTokenId::kPickupShieldCell:
      base = make_token_mat(
          {0.13f, 0.83f, 0.94f}, {0.85f, 0.98f, 1.00f}, {0.08f, 0.56f, 0.92f},
          0.96f, 0.88f, 0.46f, 0.68f);
      break;
    case SemanticTokenId::kPickupRepairIntegrity:
      base = make_token_mat(
          {0.13f, 0.92f, 0.50f}, {0.86f, 1.00f, 0.92f}, {0.06f, 0.74f, 0.38f},
          0.96f, 0.88f, 0.46f, 0.68f);
      break;
    case SemanticTokenId::kPickupOrdnanceCharge:
      base = make_token_mat(
          {1.00f, 0.32f, 0.18f}, {1.00f, 0.88f, 0.76f}, {0.94f, 0.18f, 0.10f},
          0.96f, 0.90f, 0.46f, 0.68f);
      break;
    case SemanticTokenId::kPickupSonarReveal:
      base = make_token_mat(
          {0.70f, 0.40f, 1.00f}, {0.92f, 0.84f, 1.00f}, {0.50f, 0.22f, 0.96f},
          0.96f, 0.88f, 0.46f, 0.68f);
      break;
    case SemanticTokenId::kPickupObjectiveRelic:
      base = make_token_mat(
          {1.00f, 0.90f, 0.56f}, {1.00f, 0.99f, 0.92f}, {0.36f, 0.92f, 0.96f},
          0.98f, 0.92f, 0.50f, 0.72f);
      break;

    case SemanticTokenId::kSpatialWaypoint:
      base = make_token_mat(
          {0.18f, 0.84f, 0.76f}, {0.86f, 0.99f, 0.96f}, {0.10f, 0.66f, 0.68f},
          0.92f, 0.84f, 0.38f, 0.64f);
      break;
    case SemanticTokenId::kSpatialGeofenceBoundary:
      base = make_token_mat(
          {1.00f, 0.42f, 0.21f}, {1.00f, 0.88f, 0.76f}, {0.94f, 0.24f, 0.14f},
          0.90f, 0.82f, 0.36f, 0.58f);
      break;
    case SemanticTokenId::kNeutralTelemetryHud:
    default:
      base = make_token_mat(
          {0.78f, 0.86f, 0.95f}, {0.95f, 0.98f, 1.00f}, {0.42f, 0.56f, 0.72f},
          0.94f, 0.82f, 0.28f, 0.74f);
      break;
  }
  return base.adapted(profile, opacity_scale);
}

std::string_view semantic_token_name(SemanticTokenId token) noexcept {
  switch (token) {
    case SemanticTokenId::kRaceGateActive:
      return "race.gate.active";
    case SemanticTokenId::kRaceGateUpcoming:
      return "race.gate.upcoming";
    case SemanticTokenId::kRaceGateDormant:
      return "race.gate.dormant";
    case SemanticTokenId::kRaceGateCleared:
      return "race.gate.cleared";
    case SemanticTokenId::kRacePersonalBest:
      return "race.personal_best";
    case SemanticTokenId::kWrongWayHazard:
      return "race.wrong_way_hazard";
    case SemanticTokenId::kPeerFriendly:
      return "peer.friendly";
    case SemanticTokenId::kPeerRivalMagenta:
      return "peer.rival_magenta";
    case SemanticTokenId::kPeerLeaderGold:
      return "peer.leader_gold";
    case SemanticTokenId::kBattleCandidate:
      return "battle.candidate";
    case SemanticTokenId::kBattleAcquiring:
      return "battle.acquiring";
    case SemanticTokenId::kBattleLocked:
      return "battle.locked";
    case SemanticTokenId::kBattleShield:
      return "battle.shield";
    case SemanticTokenId::kBattleSonarXray:
      return "battle.sonar_xray";
    case SemanticTokenId::kBattleDepleted:
      return "battle.depleted";
    case SemanticTokenId::kPickupSpeedBoost:
      return "pickup.speed_boost";
    case SemanticTokenId::kPickupShieldCell:
      return "pickup.shield_cell";
    case SemanticTokenId::kPickupRepairIntegrity:
      return "pickup.repair_integrity";
    case SemanticTokenId::kPickupOrdnanceCharge:
      return "pickup.ordnance_charge";
    case SemanticTokenId::kPickupSonarReveal:
      return "pickup.sonar_reveal";
    case SemanticTokenId::kPickupObjectiveRelic:
      return "pickup.objective_relic";
    case SemanticTokenId::kSpatialWaypoint:
      return "spatial.waypoint";
    case SemanticTokenId::kSpatialGeofenceBoundary:
      return "spatial.geofence_boundary";
    case SemanticTokenId::kNeutralTelemetryHud:
      return "hud.neutral_telemetry";
  }
  return "hud.neutral_telemetry";
}

DualPolarityMaterial lerp_material(
    const DualPolarityMaterial& a,
    const DualPolarityMaterial& b,
    float t) noexcept {
  const float u = curves::clamp01(t);
  const float v = 1.0f - u;
  DualPolarityMaterial out{};
  out.core_rgb = v * a.core_rgb + u * b.core_rgb;
  out.accent_rgb = v * a.accent_rgb + u * b.accent_rgb;
  out.corona_rgb = v * a.corona_rgb + u * b.corona_rgb;
  out.chassis_rgb = v * a.chassis_rgb + u * b.chassis_rgb;
  out.core_alpha = v * a.core_alpha + u * b.core_alpha;
  out.accent_alpha = v * a.accent_alpha + u * b.accent_alpha;
  out.corona_alpha = v * a.corona_alpha + u * b.corona_alpha;
  out.chassis_alpha = v * a.chassis_alpha + u * b.chassis_alpha;
  return out;
}

}  // namespace ar_fpv::visual_design
