#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

struct sqlite3;

namespace ar_fpv::gsd {

struct CachedTilePayload {
  std::string content_type = "image/svg+xml";
  std::vector<std::uint8_t> bytes;
  bool from_cache = false;
  bool offline_fallback = false;
};

struct TileCacheStats {
  std::uint64_t cached_tile_count = 0;
  std::uint64_t total_bytes = 0;
};

// Local SQLite slippy-tile proxy & offline field cache (`tile_cache.sqlite`):
// - Supports zero-key `esri_world_imagery` out of the box plus custom XYZ/Google/Mapbox templates.
// - Automatically caches every fetched tile locally for offline field operation.
// - Falls back seamlessly to a deterministic coordinate-gridded tactical ortho-survey SVG tile when
//   operating completely offline without pre-cached imagery (zero broken map tiles in field or CI).
class TileCacheService {
 public:
  TileCacheService() = default;
  ~TileCacheService();

  TileCacheService(const TileCacheService&) = delete;
  TileCacheService& operator=(const TileCacheService&) = delete;

  bool open(const std::string& sqlite_path, std::string* out_error = nullptr);
  void close() noexcept;

  [[nodiscard]] CachedTilePayload get_or_fetch_tile(
      const std::string& provider,
      int z,
      int x,
      int y,
      const std::string& custom_url_template = "",
      bool allow_network_fetch = true);

  // Pre-caches a bounding box around `(center_lat_deg, center_lon_deg)` across zoom levels
  // `[min_zoom, max_zoom]` for offline field operations.
  nlohmann::json prefetch_bounding_box(
      const std::string& provider,
      double center_lat_deg,
      double center_lon_deg,
      double radius_m,
      int min_zoom,
      int max_zoom,
      const std::string& custom_url_template = "");

  [[nodiscard]] TileCacheStats get_stats() const;

 private:
  [[nodiscard]] std::optional<CachedTilePayload> lookup_cached(
      const std::string& provider,
      int z,
      int x,
      int y) const;

  void store_cached(
      const std::string& provider,
      int z,
      int x,
      int y,
      const std::string& content_type,
      const std::vector<std::uint8_t>& bytes);

  [[nodiscard]] static std::string build_offline_survey_svg_tile(int z, int x, int y);

  mutable std::mutex mu_;
  sqlite3* db_ = nullptr;
};

}  // namespace ar_fpv::gsd
