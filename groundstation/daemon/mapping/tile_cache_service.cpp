#include "tile_cache_service.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <sstream>

#include <sqlite3.h>

namespace ar_fpv::gsd {
namespace {

bool has_curl_binary() {
#if defined(_WIN32)
  static const bool available = (std::system("where curl.exe >NUL 2>&1") == 0);
#else
  static const bool available = (std::system("command -v curl >/dev/null 2>&1") == 0);
#endif
  return available;
}

std::string build_provider_url(
    const std::string& provider,
    int z,
    int x,
    int y,
    const std::string& custom_tpl) {
  auto replace_all = [](std::string s, const std::string& from, const std::string& to) {
    std::size_t pos = 0;
    while ((pos = s.find(from, pos)) != std::string::npos) {
      s.replace(pos, from.size(), to);
      pos += to.size();
    }
    return s;
  };
  if (!custom_tpl.empty()) {
    std::string u = replace_all(custom_tpl, "{z}", std::to_string(z));
    u = replace_all(u, "{x}", std::to_string(x));
    u = replace_all(u, "{y}", std::to_string(y));
    return u;
  }
  if (provider == "osm_standard") {
    return "https://tile.openstreetmap.org/" + std::to_string(z) + "/" +
           std::to_string(x) + "/" + std::to_string(y) + ".png";
  }
  // Default zero-key Esri World Imagery (Note Esri uses /{z}/{y}/{x} order!)
  return "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/" +
         std::to_string(z) + "/" + std::to_string(y) + "/" + std::to_string(x);
}

std::optional<std::vector<std::uint8_t>> fetch_url_bytes_bounded(const std::string& url) {
  if (!has_curl_binary()) return std::nullopt;
  // Disallow shell metacharacters in URL
  for (char c : url) {
    if (c == '\'' || c == '"' || c == '`' || c == '$' || c == ';' || c == '|' || c == '&' ||
        c == ' ' || c == '%' || c == '\r' || c == '\n') {
      return std::nullopt;
    }
  }
#if defined(_WIN32)
  const std::string cmd =
      "curl.exe -fsSL --connect-timeout 2 --max-time 4 -A \"WorldLockGroundstation/1.0\" \"" +
      url + "\"";
  FILE* pipe = _popen(cmd.c_str(), "rb");
#else
  const std::string cmd =
      "curl -fsSL --connect-timeout 2 --max-time 4 -A \"WorldLockGroundstation/1.0\" \"" +
      url + "\"";
  FILE* pipe = popen(cmd.c_str(), "r");
#endif
  if (pipe == nullptr) return std::nullopt;
  std::vector<std::uint8_t> buf;
  std::uint8_t chunk[4096];
  while (true) {
    const std::size_t n = std::fread(chunk, 1, sizeof(chunk), pipe);
    if (n > 0) buf.insert(buf.end(), chunk, chunk + n);
    if (n < sizeof(chunk)) break;
  }
#if defined(_WIN32)
  const int rc = _pclose(pipe);
#else
  const int rc = pclose(pipe);
#endif
  if (rc != 0 || buf.size() < 64u) return std::nullopt;
  return buf;
}

std::string sniff_image_mime(const std::vector<std::uint8_t>& b) {
  if (b.size() >= 4 && b[0] == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G') {
    return "image/png";
  }
  if (b.size() >= 3 && b[0] == 0xFF && b[1] == 0xD8 && b[2] == 0xFF) {
    return "image/jpeg";
  }
  return "image/jpeg";
}

void latlon_to_tile_xy(double lat_deg, double lon_deg, int z, int& out_x, int& out_y) noexcept {
  const double n = std::pow(2.0, z);
  const double lat_rad = std::clamp(lat_deg, -85.0511, 85.0511) * (std::numbers::pi / 180.0);
  out_x = static_cast<int>(std::floor(((lon_deg + 180.0) / 360.0) * n));
  out_y = static_cast<int>(std::floor(
      (1.0 - std::log(std::tan(lat_rad) + 1.0 / std::cos(lat_rad)) / std::numbers::pi) * 0.5 * n));
  const int max_idx = static_cast<int>(n) - 1;
  out_x = std::clamp(out_x, 0, max_idx);
  out_y = std::clamp(out_y, 0, max_idx);
}

}  // namespace

TileCacheService::~TileCacheService() { close(); }

bool TileCacheService::open(const std::string& sqlite_path, std::string* out_error) {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ != nullptr) {
    sqlite3_close(db_);
    db_ = nullptr;
  }
  if (sqlite_path != ":memory:") {
    const auto parent = std::filesystem::path(sqlite_path).parent_path();
    if (!parent.empty()) {
      std::error_code ec;
      std::filesystem::create_directories(parent, ec);
    }
  }
  const int rc = sqlite3_open_v2(
      sqlite_path.c_str(),
      &db_,
      SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_FULLMUTEX,
      nullptr);
  if (rc != SQLITE_OK) {
    if (out_error != nullptr) *out_error = sqlite3_errstr(rc);
    return false;
  }
  char* errmsg = nullptr;
  const char* sql = R"SQL(
PRAGMA journal_mode=WAL;
CREATE TABLE IF NOT EXISTS tiles (
  provider TEXT NOT NULL,
  z INTEGER NOT NULL,
  x INTEGER NOT NULL,
  y INTEGER NOT NULL,
  content_type TEXT NOT NULL,
  tile_blob BLOB NOT NULL,
  fetched_at_ms INTEGER NOT NULL,
  PRIMARY KEY(provider, z, x, y)
);
)SQL";
  if (sqlite3_exec(db_, sql, nullptr, nullptr, &errmsg) != SQLITE_OK) {
    if (out_error != nullptr && errmsg != nullptr) *out_error = errmsg;
    if (errmsg != nullptr) sqlite3_free(errmsg);
    return false;
  }
  return true;
}

void TileCacheService::close() noexcept {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ != nullptr) {
    sqlite3_close(db_);
    db_ = nullptr;
  }
}

std::optional<CachedTilePayload> TileCacheService::lookup_cached(
    const std::string& provider,
    int z,
    int x,
    int y) const {
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return std::nullopt;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "SELECT content_type, tile_blob FROM tiles WHERE provider=?1 AND z=?2 AND x=?3 AND y=?4;",
      -1, &st, nullptr);
  sqlite3_bind_text(st, 1, provider.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int(st, 2, z);
  sqlite3_bind_int(st, 3, x);
  sqlite3_bind_int(st, 4, y);

  std::optional<CachedTilePayload> res;
  if (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    CachedTilePayload p{};
    const unsigned char* ct = sqlite3_column_text(st, 0);
    p.content_type = (ct != nullptr) ? reinterpret_cast<const char*>(ct) : "image/jpeg";
    const int nbytes = sqlite3_column_bytes(st, 1);
    const auto* blob = static_cast<const std::uint8_t*>(sqlite3_column_blob(st, 1));
    if (blob != nullptr && nbytes > 0) {
      p.bytes.assign(blob, blob + nbytes);
      p.from_cache = true;
      res = std::move(p);
    }
  }
  if (st != nullptr) sqlite3_finalize(st);
  return res;
}

void TileCacheService::store_cached(
    const std::string& provider,
    int z,
    int x,
    int y,
    const std::string& content_type,
    const std::vector<std::uint8_t>& bytes) {
  if (bytes.empty()) return;
  std::lock_guard<std::mutex> lk(mu_);
  if (db_ == nullptr) return;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_,
      "INSERT OR REPLACE INTO tiles(provider, z, x, y, content_type, tile_blob, fetched_at_ms) "
      "VALUES(?1, ?2, ?3, ?4, ?5, ?6, ?7);",
      -1, &st, nullptr);
  const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                          std::chrono::system_clock::now().time_since_epoch())
                          .count();
  sqlite3_bind_text(st, 1, provider.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_int(st, 2, z);
  sqlite3_bind_int(st, 3, x);
  sqlite3_bind_int(st, 4, y);
  sqlite3_bind_text(st, 5, content_type.c_str(), -1, SQLITE_TRANSIENT);
  sqlite3_bind_blob(st, 6, bytes.data(), static_cast<int>(bytes.size()), SQLITE_TRANSIENT);
  sqlite3_bind_int64(st, 7, now_ms);
  sqlite3_step(st);
  sqlite3_finalize(st);
}

std::string TileCacheService::build_offline_survey_svg_tile(int z, int x, int y) {
  // Deterministic topographic/satellite-toned tactical survey tile so offline field ops work cleanly
  const unsigned h = static_cast<unsigned>((x * 73856093) ^ (y * 19349663) ^ (z * 83492791));
  const int g_base = 30 + static_cast<int>(h % 14u);
  const int b_base = 24 + static_cast<int>((h >> 4) % 10u);
  std::ostringstream ss;
  ss << "<svg xmlns='http://www.w3.org/2000/svg' width='256' height='256' viewBox='0 0 256 256'>"
     << "<rect width='256' height='256' fill='rgb(20," << g_base << "," << b_base << ")'/>"
     << "<path d='M0 64H256M0 128H256M0 192H256M64 0V256M128 0V256M192 0V256' "
        "stroke='rgba(20,241,217,0.11)' stroke-width='1'/>"
     << "<rect x='0.5' y='0.5' width='255' height='255' fill='none' "
        "stroke='rgba(20,241,217,0.22)' stroke-width='1'/>"
     << "<circle cx='" << (48 + (h % 160u)) << "' cy='" << (48 + ((h >> 8) % 160u))
     << "' r='26' fill='rgba(36,74,48,0.45)'/>"
     << "<text x='10' y='22' fill='rgba(170,225,215,0.45)' font-family='monospace' font-size='10'>"
     << "OFFLINE SURVEY Z" << z << " [" << x << "," << y << "]</text></svg>";
  return ss.str();
}

CachedTilePayload TileCacheService::get_or_fetch_tile(
    const std::string& provider,
    int z,
    int x,
    int y,
    const std::string& custom_url_template,
    bool allow_network_fetch) {
  if (auto hit = lookup_cached(provider, z, x, y); hit.has_value()) {
    return *hit;
  }

  if (allow_network_fetch && provider != "offline_tactical_grid") {
    const std::string url = build_provider_url(provider, z, x, y, custom_url_template);
    if (auto fetched = fetch_url_bytes_bounded(url); fetched.has_value()) {
      const std::string mime = sniff_image_mime(*fetched);
      store_cached(provider, z, x, y, mime, *fetched);
      CachedTilePayload p{};
      p.content_type = mime;
      p.bytes = std::move(*fetched);
      p.from_cache = false;
      return p;
    }
  }

  const std::string svg = build_offline_survey_svg_tile(z, x, y);
  CachedTilePayload fb{};
  fb.content_type = "image/svg+xml";
  fb.bytes.assign(svg.begin(), svg.end());
  fb.offline_fallback = true;
  return fb;
}

nlohmann::json TileCacheService::prefetch_bounding_box(
    const std::string& provider,
    double center_lat_deg,
    double center_lon_deg,
    double radius_m,
    int min_zoom,
    int max_zoom,
    const std::string& custom_url_template) {
  min_zoom = std::clamp(min_zoom, 12, 19);
  max_zoom = std::clamp(max_zoom, min_zoom, 19);
  radius_m = std::clamp(radius_m, 100.0, 2000.0);

  const double dlat = radius_m / 111111.0;
  const double dlon =
      radius_m / (111111.0 * std::max(0.1, std::cos(center_lat_deg * (std::numbers::pi / 180.0))));

  int already_cached = 0;
  int newly_fetched = 0;
  int fallback_count = 0;
  constexpr int kMaxTilesPerBatch = 96;
  int processed = 0;

  for (int z = min_zoom; z <= max_zoom && processed < kMaxTilesPerBatch; ++z) {
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    latlon_to_tile_xy(center_lat_deg + dlat, center_lon_deg - dlon, z, x0, y0);
    latlon_to_tile_xy(center_lat_deg - dlat, center_lon_deg + dlon, z, x1, y1);
    for (int x = std::min(x0, x1); x <= std::max(x0, x1) && processed < kMaxTilesPerBatch; ++x) {
      for (int y = std::min(y0, y1); y <= std::max(y0, y1) && processed < kMaxTilesPerBatch; ++y) {
        const auto res = get_or_fetch_tile(provider, z, x, y, custom_url_template, true);
        if (res.from_cache) {
          ++already_cached;
        } else if (!res.offline_fallback) {
          ++newly_fetched;
        } else {
          ++fallback_count;
        }
        ++processed;
      }
    }
  }
  const auto st = get_stats();
  return {
      {"provider", provider},
      {"processed_tiles", processed},
      {"already_cached", already_cached},
      {"newly_fetched", newly_fetched},
      {"offline_fallbacks", fallback_count},
      {"total_cached_tiles", st.cached_tile_count},
      {"total_cached_bytes", st.total_bytes},
  };
}

TileCacheStats TileCacheService::get_stats() const {
  std::lock_guard<std::mutex> lk(mu_);
  TileCacheStats s{};
  if (db_ == nullptr) return s;
  sqlite3_stmt* st = nullptr;
  sqlite3_prepare_v2(
      db_, "SELECT COUNT(*), COALESCE(SUM(LENGTH(tile_blob)), 0) FROM tiles;", -1, &st, nullptr);
  if (st != nullptr && sqlite3_step(st) == SQLITE_ROW) {
    s.cached_tile_count = static_cast<std::uint64_t>(sqlite3_column_int64(st, 0));
    s.total_bytes = static_cast<std::uint64_t>(sqlite3_column_int64(st, 1));
  }
  if (st != nullptr) sqlite3_finalize(st);
  return s;
}

}  // namespace ar_fpv::gsd
