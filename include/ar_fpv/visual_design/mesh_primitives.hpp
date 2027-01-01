#pragma once

#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include <Eigen/Core>
#include <sophus/se3.hpp>

#include "ar_fpv/visual_design/design_tokens.hpp"

namespace ar_fpv::visual_design {

// ============================================================================
// 1. 3D World-Space Optical & Structural Composition Primitives (ENU meters)
// ============================================================================

// Computes camera-facing billboard axes (`right`, `up` in world ENU) at `target_enu`.
void compute_camera_billboard_axes_enu(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3d& target_enu,
    Eigen::Vector3f& out_right_enu,
    Eigen::Vector3f& out_up_enu,
    double* out_range_m = nullptr) noexcept;

// Emits a sleek beveled/chamfered 3D aerospace structural beam between `p0_local` and `p1_local`
// (transformed by `T_world_vis`), with directional sky/entry hemisphere shading on a smoked
// obsidian chassis + optional inlaid luminous filament strip along the `glow_normal_local` face.
void emit_chamfered_aero_strut_enu(
    const Sophus::SE3d& T_world_vis,
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& p0_local,
    const Eigen::Vector3f& p1_local,
    const Eigen::Vector3f& width_axis_local,
    const Eigen::Vector3f& depth_axis_local,
    float half_width_m,
    float half_depth_m,
    const DualPolarityMaterial& mat,
    bool emit_inlaid_core_filament,
    std::vector<DepthSortedPeerQuad>& out_translucent_quads,
    float sort_bias_m = 0.0f);

// Emits a depth-writing (`opaque_tris_enu`) dark smoked/anodized U-channel architectural cowl
// segment with a recessed front HDR neon diffuser channel and flush inner-bore HDR emitter strip.
// `inward_miter0_local` and `inward_miter1_local` point inward toward the portal bore (pass
// unnormalized `u_a + u_b` at 90-deg corners for watertight 45-deg miter-welded joints!).
void emit_mitered_neon_cowl_segment_enu(
    const Sophus::SE3d& T_world_vis,
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& p0_local,
    const Eigen::Vector3f& p1_local,
    const Eigen::Vector3f& inward_miter0_local,
    const Eigen::Vector3f& inward_miter1_local,
    const Eigen::Vector3f& depth_axis_local,
    float cowl_width_m,
    float half_depth_m,
    const Eigen::Vector3f& neon_hue_rgb,
    float hdr_power0,
    float hdr_power1,
    float housing_alpha,
    bool cap_start,
    bool cap_end,
    std::vector<ColoredVertexEnu>& out_opaque_tris);

// Emits a pure-additive (`alpha < 0`, zero background darkening) elliptical/stadium neon light pool
// onto the ground plane beneath an energized gate or beacon.
void emit_planar_ground_light_spill_enu(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& ground_center_enu,
    const Eigen::Vector3f& axis_span_y_enu,
    const Eigen::Vector3f& axis_depth_x_enu,
    float half_span_y_m,
    float half_depth_x_m,
    const Eigen::Vector3f& neon_hue_rgb,
    float peak_additive_gain,
    std::vector<DepthSortedPeerQuad>& out_translucent_quads,
    int segments = 28);

// Emits an anti-aliased, camera-facing 3D dual-polarity optical filament segment from `p0_enu` to
// `p1_enu`: smoked dark contrast backing + feathered quartic chromatic corona + hot white-tinted
// core, with automatic near-camera flythrough safety attenuation.
void emit_feathered_filament_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& p0_enu,
    const Eigen::Vector3f& p1_enu,
    float core_half_width_m,
    float corona_half_width_m,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads,
    bool include_smoked_backing = true,
    float sort_bias_m = 0.0f);

// Emits a smooth 3D circular/elliptical dual-polarity ring or partial arc `[angle_start_rad, angle_end_rad]`
// spanned by orthonormal axes `(axis_u_enu, axis_v_enu)` around `center_enu`.
void emit_dual_polarity_arc_ring_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& center_enu,
    const Eigen::Vector3f& axis_u_enu,
    const Eigen::Vector3f& axis_v_enu,
    float radius_u_m,
    float radius_v_m,
    float core_half_width_m,
    float corona_half_width_m,
    float angle_start_rad,
    float angle_end_rad,
    int segments,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads,
    bool include_smoked_backing = true,
    float sort_bias_m = 0.0f);

// Emits a filled translucent planar annular sector / shockwave waveband (`r_inner` -> `r_outer`)
// with smooth radial feathering (e.g. portal traversal shockwave, ground pad aura, sonar ripple).
void emit_feathered_annulus_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& center_enu,
    const Eigen::Vector3f& axis_u_enu,
    const Eigen::Vector3f& axis_v_enu,
    float r_inner_m,
    float r_outer_m,
    float angle_start_rad,
    float angle_end_rad,
    int segments,
    const Eigen::Vector4f& inner_rgba,
    const Eigen::Vector4f& peak_rgba,
    const Eigen::Vector4f& outer_rgba,
    std::vector<DepthSortedPeerQuad>& out_quads,
    float sort_bias_m = 0.0f);

// Emits a swept aerodynamic 3D chevron pointing along `+forward_enu` with wings along `+-wing_axis_enu`.
void emit_swept_chevron_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& apex_enu,
    const Eigen::Vector3f& forward_enu,
    const Eigen::Vector3f& wing_axis_enu,
    float wing_span_half_m,
    float sweep_back_m,
    float stroke_half_width_m,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads,
    bool include_smoked_backing = true,
    float sort_bias_m = 0.0f);

// Emits a soft translucent vertical atmospheric light pillar rising from `base_enu` to `base_enu + height_m * +Z`,
// fading smoothly with altitude and transverse quartic bell profile.
void emit_vertical_light_pillar_enu(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& base_enu,
    float radius_base_m,
    float radius_top_m,
    float height_m,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads);

// Emits a faceted 3D geodesic/lat-lon energy shell or directional shield flare hemisphere around `center_enu`.
// When `impact_dir_unit_enu` has norm > 0.5, concentrates Fresnel + impact ripple intensity toward the hit normal.
void emit_energy_shell_sphere_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& center_enu,
    float radius_m,
    float spin_rad,
    const Eigen::Vector3f& impact_dir_unit_enu,
    float impact_focus_01,
    const DualPolarityMaterial& mat,
    std::vector<DepthSortedPeerQuad>& out_quads);

// Emits a crisp 3D world-space camera-facing vector-stroke label with optional smoked telemetry pill backing.
void emit_world_billboard_label_3d(
    const Eigen::Vector3d& cam_pos_enu,
    const Eigen::Vector3f& anchor_enu,
    std::string_view text,
    float glyph_height_m,
    const DualPolarityMaterial& mat,
    bool draw_pill_backing,
    std::vector<DepthSortedPeerQuad>& out_quads,
    float sort_bias_m = -0.02f);

// ============================================================================
// 2. 2D Post-LUT Screen-Space Peripheral & Micro-HUD Primitives (Normalized UV)
// ============================================================================
class ScreenSpaceHudBuilder {
 public:
  static void push_quad_uv(
      std::vector<ScreenSpaceVertexUv>& dst,
      const Eigen::Vector2f& a0,
      const Eigen::Vector2f& a1,
      const Eigen::Vector2f& b1,
      const Eigen::Vector2f& b0,
      const Eigen::Vector4f& col_a0,
      const Eigen::Vector4f& col_a1,
      const Eigen::Vector4f& col_b1,
      const Eigen::Vector4f& col_b0);

  // Anti-aliased feathered 2D stroke in normalized UV (aspect-corrected thickness in vertical UV units).
  static void emit_feathered_line_uv(
      std::vector<ScreenSpaceVertexUv>& dst,
      const Eigen::Vector2f& p0_uv,
      const Eigen::Vector2f& p1_uv,
      float aspect_w_over_h,
      float core_half_thick_v,
      float feather_half_thick_v,
      const Eigen::Vector4f& core_rgba,
      const Eigen::Vector4f& corona_rgba);

  // Chamfered / octagonally rounded smoked-glass telemetry pill badge in normalized UV.
  static void emit_chamfered_pill_uv(
      std::vector<ScreenSpaceVertexUv>& dst,
      const Eigen::Vector2f& center_uv,
      float half_w_u,
      float half_h_v,
      float aspect_w_over_h,
      const Eigen::Vector4f& fill_rgba,
      const Eigen::Vector4f& border_rgba,
      float border_thick_v = 0.0020f);

  // Circular/radial 2D arc gauge in normalized UV (`0 rad` = 12 o'clock top, clockwise positive).
  static void emit_circular_arc_uv(
      std::vector<ScreenSpaceVertexUv>& dst,
      const Eigen::Vector2f& center_uv,
      float radius_v,
      float aspect_w_over_h,
      float start_clock_rad,
      float end_clock_rad,
      int segments,
      float core_half_thick_v,
      const Eigen::Vector4f& core_rgba,
      const Eigen::Vector4f& corona_rgba);

  // Directional 2D chevron pointing along `dir_unit_screen` (in aspect-corrected screen space).
  static void emit_chevron_uv(
      std::vector<ScreenSpaceVertexUv>& dst,
      const Eigen::Vector2f& apex_uv,
      const Eigen::Vector2f& dir_unit_screen,
      float aspect_w_over_h,
      float wing_span_v,
      float sweep_v,
      float stroke_thick_v,
      const DualPolarityMaterial& mat);

  // Peripheral directional or full-margin chromatic vignette pulse that keeps the central 70%+
  // pilot flight cone 100% clear (`sector_angle_rad` + `sector_half_width_rad` for directional hits!).
  static void emit_peripheral_edge_pulse_uv(
      std::vector<ScreenSpaceVertexUv>& dst,
      float aspect_w_over_h,
      float margin_depth_v,
      const Eigen::Vector4f& edge_rgba,
      bool directional_only = false,
      float dir_clock_rad = 0.0f,
      float dir_half_cone_rad = 0.85f);

  // Measures width (in `u` normalized units) of `text` at `glyph_height_v`.
  [[nodiscard]] static float measure_vector_text_width_u(
      std::string_view text,
      float glyph_height_v,
      float aspect_w_over_h) noexcept;

  // Renders crisp aerospace geometric vector stroke typography (`A-Z`, `0-9`, `+-:./%<>[]!# `)
  // with optional drop-contrast backing. `align_x`: 0.0 = left, 0.5 = center, 1.0 = right.
  static void emit_vector_text_uv(
      std::vector<ScreenSpaceVertexUv>& dst,
      const Eigen::Vector2f& anchor_uv,
      std::string_view text,
      float glyph_height_v,
      float aspect_w_over_h,
      const Eigen::Vector4f& fg_rgba,
      float align_x = 0.5f,
      bool subtle_shadow = true);
};

}  // namespace ar_fpv::visual_design
