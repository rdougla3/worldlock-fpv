#include "static_mesh_occlusion_provider.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>

#include <Eigen/Geometry>

#if defined(AR_FPV_HAS_TINYGLTF)
#if defined(AR_FPV_TINYGLTF_HEADER_ONLY_IMPL)
#define TINYGLTF_IMPLEMENTATION
#define STB_IMAGE_IMPLEMENTATION
#define STB_IMAGE_WRITE_IMPLEMENTATION
#endif
#include <tiny_gltf.h>
#endif

namespace ar_fpv {

namespace {

#if defined(AR_FPV_HAS_TINYGLTF)
Eigen::Matrix4d node_local_matrix(const tinygltf::Node& node) {
  if (node.matrix.size() == 16u) {
    Eigen::Matrix4d M;
    // glTF matrices are column-major
    for (int col = 0; col < 4; ++col) {
      for (int row = 0; row < 4; ++row) {
        M(row, col) = node.matrix[static_cast<std::size_t>(col * 4 + row)];
      }
    }
    return M;
  }

  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
  if (node.translation.size() == 3u) {
    T(0, 3) = node.translation[0];
    T(1, 3) = node.translation[1];
    T(2, 3) = node.translation[2];
  }

  Eigen::Matrix4d R = Eigen::Matrix4d::Identity();
  if (node.rotation.size() == 4u) {
    // glTF quaternion order is [x, y, z, w]
    const Eigen::Quaterniond q(
        node.rotation[3], node.rotation[0], node.rotation[1], node.rotation[2]);
    R.block<3, 3>(0, 0) = q.normalized().toRotationMatrix();
  }

  Eigen::Matrix4d S = Eigen::Matrix4d::Identity();
  if (node.scale.size() == 3u) {
    S(0, 0) = node.scale[0];
    S(1, 1) = node.scale[1];
    S(2, 2) = node.scale[2];
  }
  return T * R * S;
}

bool extract_primitive_mesh(
    const tinygltf::Model& model,
    const tinygltf::Primitive& prim,
    const Eigen::Matrix4d& world_from_node,
    StaticTerrainMesh& accum_mesh,
    std::string* out_error) {
  if (prim.mode != TINYGLTF_MODE_TRIANGLES && prim.mode != -1) {
    return true;  // Ignore point/line debug primitives
  }
  const auto pos_it = prim.attributes.find("POSITION");
  if (pos_it == prim.attributes.end()) {
    return true;
  }

  const tinygltf::Accessor& pos_acc = model.accessors.at(static_cast<std::size_t>(pos_it->second));
  if (pos_acc.type != TINYGLTF_TYPE_VEC3 ||
      pos_acc.componentType != TINYGLTF_COMPONENT_TYPE_FLOAT ||
      pos_acc.bufferView < 0) {
    if (out_error) {
      *out_error = "Unsupported glTF POSITION accessor format (expected float32 VEC3)";
    }
    return false;
  }

  const tinygltf::BufferView& pos_bv =
      model.bufferViews.at(static_cast<std::size_t>(pos_acc.bufferView));
  const tinygltf::Buffer& pos_buf = model.buffers.at(static_cast<std::size_t>(pos_bv.buffer));
  const std::size_t pos_stride =
      (pos_bv.byteStride > 0) ? pos_bv.byteStride : (sizeof(float) * 3u);
  const std::uint8_t* pos_base =
      pos_buf.data.data() + pos_bv.byteOffset + pos_acc.byteOffset;

  const std::uint32_t base_vertex =
      static_cast<std::uint32_t>(accum_mesh.vertices_enu_m.size());
  accum_mesh.vertices_enu_m.reserve(accum_mesh.vertices_enu_m.size() + pos_acc.count);

  for (std::size_t i = 0; i < pos_acc.count; ++i) {
    float xyz[3]{0.0f, 0.0f, 0.0f};
    std::memcpy(xyz, pos_base + i * pos_stride, sizeof(xyz));
    const Eigen::Vector4d p_world =
        world_from_node * Eigen::Vector4d(xyz[0], xyz[1], xyz[2], 1.0);
    accum_mesh.vertices_enu_m.emplace_back(
        static_cast<float>(p_world.x()),
        static_cast<float>(p_world.y()),
        static_cast<float>(p_world.z()));
  }

  if (prim.indices < 0) {
    for (std::size_t i = 0; i + 2 < pos_acc.count; i += 3) {
      accum_mesh.indices.push_back(base_vertex + static_cast<std::uint32_t>(i + 0));
      accum_mesh.indices.push_back(base_vertex + static_cast<std::uint32_t>(i + 1));
      accum_mesh.indices.push_back(base_vertex + static_cast<std::uint32_t>(i + 2));
    }
    return true;
  }

  const tinygltf::Accessor& idx_acc = model.accessors.at(static_cast<std::size_t>(prim.indices));
  const tinygltf::BufferView& idx_bv =
      model.bufferViews.at(static_cast<std::size_t>(idx_acc.bufferView));
  const tinygltf::Buffer& idx_buf = model.buffers.at(static_cast<std::size_t>(idx_bv.buffer));
  const std::uint8_t* idx_base =
      idx_buf.data.data() + idx_bv.byteOffset + idx_acc.byteOffset;

  auto read_index = [&](std::size_t k) -> std::uint32_t {
    switch (idx_acc.componentType) {
      case TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE: {
        const std::size_t s = (idx_bv.byteStride > 0) ? idx_bv.byteStride : 1u;
        return static_cast<std::uint32_t>(*(idx_base + k * s));
      }
      case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT: {
        const std::size_t s = (idx_bv.byteStride > 0) ? idx_bv.byteStride : 2u;
        std::uint16_t v = 0;
        std::memcpy(&v, idx_base + k * s, sizeof(v));
        return static_cast<std::uint32_t>(v);
      }
      case TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT: {
        const std::size_t s = (idx_bv.byteStride > 0) ? idx_bv.byteStride : 4u;
        std::uint32_t v = 0;
        std::memcpy(&v, idx_base + k * s, sizeof(v));
        return v;
      }
      default:
        return 0u;
    }
  };

  if (idx_acc.count % 3u != 0u) {
    if (out_error) {
      *out_error = "glTF triangle index count is not divisible by 3";
    }
    return false;
  }

  accum_mesh.indices.reserve(accum_mesh.indices.size() + idx_acc.count);
  for (std::size_t k = 0; k < idx_acc.count; ++k) {
    accum_mesh.indices.push_back(base_vertex + read_index(k));
  }
  return true;
}

bool traverse_gltf_node(
    const tinygltf::Model& model,
    int node_idx,
    const Eigen::Matrix4d& parent_transform,
    StaticTerrainMesh& accum_mesh,
    std::string* out_error) {
  if (node_idx < 0 || static_cast<std::size_t>(node_idx) >= model.nodes.size()) {
    return true;
  }
  const tinygltf::Node& node = model.nodes[static_cast<std::size_t>(node_idx)];
  const Eigen::Matrix4d world_from_node = parent_transform * node_local_matrix(node);

  if (node.mesh >= 0 && static_cast<std::size_t>(node.mesh) < model.meshes.size()) {
    const tinygltf::Mesh& mesh = model.meshes[static_cast<std::size_t>(node.mesh)];
    for (const auto& prim : mesh.primitives) {
      if (!extract_primitive_mesh(model, prim, world_from_node, accum_mesh, out_error)) {
        return false;
      }
    }
  }
  for (int child_idx : node.children) {
    if (!traverse_gltf_node(model, child_idx, world_from_node, accum_mesh, out_error)) {
      return false;
    }
  }
  return true;
}
#endif

}  // namespace

bool StaticMeshOcclusionProvider::load_static_mesh(const StaticTerrainMesh& mesh) {
  if (mesh.indices.size() % 3u != 0u) {
    return false;
  }
  filtered_mesh_.vertices_enu_m = mesh.vertices_enu_m;
  filtered_mesh_.indices.clear();
  filtered_mesh_.indices.reserve(mesh.indices.size());
  expanded_triangles_enu_.clear();
  expanded_triangles_enu_.reserve(mesh.indices.size());
  excluded_pad_triangles_ = 0;

  const float r2_min = pad_exclusion_radius_m_ * pad_exclusion_radius_m_;
  for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
    const std::uint32_t i0 = mesh.indices[i + 0];
    const std::uint32_t i1 = mesh.indices[i + 1];
    const std::uint32_t i2 = mesh.indices[i + 2];
    if (i0 >= mesh.vertices_enu_m.size() ||
        i1 >= mesh.vertices_enu_m.size() ||
        i2 >= mesh.vertices_enu_m.size()) {
      return false;
    }
    const Eigen::Vector3f& v0 = mesh.vertices_enu_m[i0];
    const Eigen::Vector3f& v1 = mesh.vertices_enu_m[i1];
    const Eigen::Vector3f& v2 = mesh.vertices_enu_m[i2];
    const Eigen::Vector3f centroid = (v0 + v1 + v2) / 3.0f;
    const float horiz_r2 = centroid.x() * centroid.x() + centroid.y() * centroid.y();
    // Exclude triangles inside ~1 m radius of Takeoff Pad (0,0,0) to prevent self-occluding pad checks
    if (horiz_r2 < r2_min) {
      ++excluded_pad_triangles_;
      continue;
    }
    filtered_mesh_.indices.push_back(i0);
    filtered_mesh_.indices.push_back(i1);
    filtered_mesh_.indices.push_back(i2);

    expanded_triangles_enu_.push_back(v0);
    expanded_triangles_enu_.push_back(v1);
    expanded_triangles_enu_.push_back(v2);
  }
  return true;
}

bool StaticMeshOcclusionProvider::load_from_glb_file(
    const std::string& glb_path,
    std::string* out_error) {
#if !defined(AR_FPV_HAS_TINYGLTF)
  (void)glb_path;
  if (out_error) {
    *out_error = "ar_fpv built without libtinygltf-dev support";
  }
  return false;
#else
  tinygltf::TinyGLTF loader;
  tinygltf::Model model;
  std::string err;
  std::string warn;

  const bool is_ascii =
      (glb_path.size() >= 5u && glb_path.substr(glb_path.size() - 5u) == ".gltf");
  const bool ok = is_ascii
                      ? loader.LoadASCIIFromFile(&model, &err, &warn, glb_path)
                      : loader.LoadBinaryFromFile(&model, &err, &warn, glb_path);
  if (!ok) {
    if (out_error) {
      *out_error = err.empty() ? ("Failed to load glTF/GLB: " + glb_path) : err;
    }
    return false;
  }

  // Check asset.extras.coordinate_frame:
  // - If "ENU_meters", root coordinates are already canonical ENU (+X East, +Y North, +Z Up).
  // - Otherwise convert standard glTF 2.0 Y-up (+X Right, +Y Up, +Z South) -> ENU (+X East, +Y North, +Z Up).
  bool direct_enu = false;
  if (model.asset.extras.IsObject() && model.asset.extras.Has("coordinate_frame")) {
    const auto& cf = model.asset.extras.Get("coordinate_frame");
    if (cf.IsString() && cf.Get<std::string>() == "ENU_meters") {
      direct_enu = true;
    }
  }

  Eigen::Matrix4d root_enu_from_gltf = Eigen::Matrix4d::Identity();
  if (!direct_enu) {
    // Standard glTF Y-up (+X East, +Y Up, -Z North) -> ENU (+X East, +Y North, +Z Up), det = +1
    root_enu_from_gltf.setZero();
    root_enu_from_gltf(0, 0) = 1.0;
    root_enu_from_gltf(1, 2) = -1.0;
    root_enu_from_gltf(2, 1) = 1.0;
    root_enu_from_gltf(3, 3) = 1.0;
  }

  StaticTerrainMesh raw_mesh{};
  if (!model.scenes.empty()) {
    const int scene_idx = (model.defaultScene >= 0) ? model.defaultScene : 0;
    const auto& scene = model.scenes[static_cast<std::size_t>(scene_idx)];
    for (int node_idx : scene.nodes) {
      if (!traverse_gltf_node(model, node_idx, root_enu_from_gltf, raw_mesh, out_error)) {
        return false;
      }
    }
  } else {
    for (std::size_t i = 0; i < model.nodes.size(); ++i) {
      if (!traverse_gltf_node(
              model, static_cast<int>(i), root_enu_from_gltf, raw_mesh, out_error)) {
        return false;
      }
    }
  }

  if (raw_mesh.indices.empty()) {
    if (out_error) {
      *out_error = "Loaded .glb contains zero triangle indices";
    }
    return false;
  }
  return load_static_mesh(raw_mesh);
#endif
}

void StaticMeshOcclusionProvider::record_multiview_depth(
    std::uint64_t vk_command_buffer,
    const Sophus::SE3d& T_world_cam,
    const std::array<Eigen::Matrix4f, PyramidMultiviewConfig::kFaceCount>& view_proj_matrices) {
  (void)vk_command_buffer;
  (void)T_world_cam;
  (void)view_proj_matrices;
}

}  // namespace ar_fpv
