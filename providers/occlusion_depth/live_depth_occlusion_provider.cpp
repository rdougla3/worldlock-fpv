#include "ar_fpv/occlusion_provider.hpp"

namespace ar_fpv {

// Post-MVP seam placeholder for onboard active/passive stereo Euclidean ray-depth merging.
class LiveDepthOcclusionProvider final : public IOcclusionProvider {
 public:
  bool load_static_mesh(const StaticTerrainMesh&) override { return true; }

  void record_multiview_depth(
      std::uint64_t,
      const Sophus::SE3d&,
      const std::array<Eigen::Matrix4f, PyramidMultiviewConfig::kFaceCount>&) override {}
};

}  // namespace ar_fpv
