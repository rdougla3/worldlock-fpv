#include "local_api_server.hpp"

#include "../scenario/scenario_game_modes.hpp"
#include "ar_fpv/visual_design/asset_catalog.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace ar_fpv::gsd {
namespace {

// Compact RFC 3174 SHA-1 + Base64 solely for RFC 6455 Sec-WebSocket-Accept handshake
std::array<std::uint8_t, 20> sha1_digest(const std::string& msg) {
  std::vector<std::uint8_t> data(msg.begin(), msg.end());
  const std::uint64_t bit_len = static_cast<std::uint64_t>(data.size()) * 8ULL;
  data.push_back(0x80u);
  while ((data.size() % 64u) != 56u) data.push_back(0x00u);
  for (int i = 7; i >= 0; --i) {
    data.push_back(static_cast<std::uint8_t>((bit_len >> (i * 8)) & 0xFFu));
  }

  std::uint32_t h0 = 0x67452301u;
  std::uint32_t h1 = 0xEFCDAB89u;
  std::uint32_t h2 = 0x98BADCFEu;
  std::uint32_t h3 = 0x10325476u;
  std::uint32_t h4 = 0xC3D2E1F0u;

  auto rol = [](std::uint32_t v, int bits) noexcept -> std::uint32_t {
    return (v << bits) | (v >> (32 - bits));
  };

  for (std::size_t chunk = 0; chunk < data.size(); chunk += 64u) {
    std::uint32_t w[80]{};
    for (int i = 0; i < 16; ++i) {
      w[i] = (static_cast<std::uint32_t>(data[chunk + i * 4 + 0]) << 24) |
             (static_cast<std::uint32_t>(data[chunk + i * 4 + 1]) << 16) |
             (static_cast<std::uint32_t>(data[chunk + i * 4 + 2]) << 8) |
             (static_cast<std::uint32_t>(data[chunk + i * 4 + 3]));
    }
    for (int i = 16; i < 80; ++i) {
      w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    }
    std::uint32_t a = h0, b = h1, c = h2, d = h3, e = h4;
    for (int i = 0; i < 80; ++i) {
      std::uint32_t f = 0, k = 0;
      if (i < 20) {
        f = (b & c) | ((~b) & d);
        k = 0x5A827999u;
      } else if (i < 40) {
        f = b ^ c ^ d;
        k = 0x6ED9EBA1u;
      } else if (i < 60) {
        f = (b & c) | (b & d) | (c & d);
        k = 0x8F1BBCDCu;
      } else {
        f = b ^ c ^ d;
        k = 0xCA62C1D6u;
      }
      const std::uint32_t temp = rol(a, 5) + f + e + k + w[i];
      e = d;
      d = c;
      c = rol(b, 30);
      b = a;
      a = temp;
    }
    h0 += a;
    h1 += b;
    h2 += c;
    h3 += d;
    h4 += e;
  }

  std::array<std::uint8_t, 20> out{};
  const std::uint32_t hs[5] = {h0, h1, h2, h3, h4};
  for (int i = 0; i < 5; ++i) {
    out[i * 4 + 0] = static_cast<std::uint8_t>((hs[i] >> 24) & 0xFFu);
    out[i * 4 + 1] = static_cast<std::uint8_t>((hs[i] >> 16) & 0xFFu);
    out[i * 4 + 2] = static_cast<std::uint8_t>((hs[i] >> 8) & 0xFFu);
    out[i * 4 + 3] = static_cast<std::uint8_t>(hs[i] & 0xFFu);
  }
  return out;
}

std::string base64_encode_20(const std::array<std::uint8_t, 20>& in) {
  static constexpr char kLut[] =
      "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve(28);
  int val = 0, valb = -6;
  for (std::uint8_t c : in) {
    val = (val << 8) + c;
    valb += 8;
    while (valb >= 0) {
      out.push_back(kLut[(val >> valb) & 0x3F]);
      valb -= 6;
    }
  }
  if (valb > -6) out.push_back(kLut[((val << 8) >> (valb + 8)) & 0x3F]);
  while (out.size() % 4u != 0u) out.push_back('=');
  return out;
}

std::vector<std::uint8_t> build_ws_text_frame(const std::string& text) {
  std::vector<std::uint8_t> f;
  f.reserve(text.size() + 10u);
  f.push_back(0x81u);  // FIN=1, opcode=1 (text)
  const std::size_t n = text.size();
  if (n < 126u) {
    f.push_back(static_cast<std::uint8_t>(n));
  } else if (n <= 0xFFFFu) {
    f.push_back(126u);
    f.push_back(static_cast<std::uint8_t>((n >> 8) & 0xFFu));
    f.push_back(static_cast<std::uint8_t>(n & 0xFFu));
  } else {
    f.push_back(127u);
    for (int i = 7; i >= 0; --i) {
      f.push_back(static_cast<std::uint8_t>((static_cast<std::uint64_t>(n) >> (i * 8)) & 0xFFu));
    }
  }
  f.insert(f.end(), text.begin(), text.end());
  return f;
}

bool send_all_bytes(net::SocketHandle fd, const void* buf, std::size_t len) {
  const auto* p = static_cast<const std::uint8_t*>(buf);
  std::size_t sent = 0;
  while (sent < len) {
    const net::SSize n = net::socket_send(fd, p + sent, len - sent);
    if (n <= 0) return false;
    sent += static_cast<std::size_t>(n);
  }
  return true;
}

std::string guess_static_mime_type(const std::filesystem::path& p) {
  std::string ext = p.extension().string();
  std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  if (ext == ".html" || ext == ".htm") return "text/html; charset=utf-8";
  if (ext == ".js" || ext == ".mjs") return "application/javascript; charset=utf-8";
  if (ext == ".css") return "text/css; charset=utf-8";
  if (ext == ".json" || ext == ".map") return "application/json; charset=utf-8";
  if (ext == ".svg") return "image/svg+xml";
  if (ext == ".png") return "image/png";
  if (ext == ".jpg" || ext == ".jpeg") return "image/jpeg";
  if (ext == ".ico") return "image/x-icon";
  if (ext == ".woff2") return "font/woff2";
  if (ext == ".wasm") return "application/wasm";
  if (ext == ".glb") return "model/gltf-binary";
  return "application/octet-stream";
}

std::vector<std::string> split_path(const std::string& path_only) {
  std::vector<std::string> segs;
  std::stringstream ss(path_only);
  std::string item;
  while (std::getline(ss, item, '/')) {
    if (!item.empty()) segs.push_back(item);
  }
  return segs;
}

std::string url_decode(std::string_view in) {
  std::string out;
  out.reserve(in.size());
  for (std::size_t i = 0; i < in.size(); ++i) {
    if (in[i] == '%' && i + 2u < in.size() &&
        std::isxdigit(static_cast<unsigned char>(in[i + 1u])) &&
        std::isxdigit(static_cast<unsigned char>(in[i + 2u]))) {
      const std::string hex(in.substr(i + 1u, 2u));
      out.push_back(static_cast<char>(std::strtol(hex.c_str(), nullptr, 16)));
      i += 2u;
    } else if (in[i] == '+') {
      out.push_back(' ');
    } else {
      out.push_back(in[i]);
    }
  }
  return out;
}

std::unordered_map<std::string, std::string> parse_query_params(const std::string& target_path) {
  std::unordered_map<std::string, std::string> params;
  const auto qpos = target_path.find('?');
  if (qpos == std::string::npos || qpos + 1u >= target_path.size()) return params;
  std::stringstream ss(target_path.substr(qpos + 1u));
  std::string kv;
  while (std::getline(ss, kv, '&')) {
    if (kv.empty()) continue;
    const auto eq = kv.find('=');
    if (eq == std::string::npos) {
      params[url_decode(kv)] = "";
    } else {
      params[url_decode(kv.substr(0, eq))] = url_decode(kv.substr(eq + 1u));
    }
  }
  return params;
}

ScenarioEntityRecord parse_scenario_entity_dto(const nlohmann::json& ej, int idx) {
  ScenarioEntityRecord e{};
  if (!ej.is_object()) return e;
  e.instance_id = ej.value("instance_id", std::string{});
  e.parent_id = ej.value("parent_id", std::string{});
  e.node_kind = ej.value("node_kind", std::string("asset"));
  e.def_id = ej.value(
      "def_id", e.node_kind == "group" ? std::string("group.transform")
                                       : std::string("gate.precision_aperture"));
  e.label = ej.value(
      "label",
      (e.node_kind == "group" ? "Group " : "Node ") + std::to_string(idx + 1));
  if (ej.contains("sequence_index")) {
    if (!ej["sequence_index"].is_null()) {
      e.sequence_index = ej["sequence_index"].get<int>();
    }
  } else if (e.node_kind != "group") {
    e.sequence_index = idx;
  }
  if (ej.contains("pos_enu_m") && ej["pos_enu_m"].is_array() && ej["pos_enu_m"].size() == 3u) {
    e.pos_enu_m = {
        ej["pos_enu_m"][0].get<double>(),
        ej["pos_enu_m"][1].get<double>(),
        ej["pos_enu_m"][2].get<double>()};
  }
  if (ej.contains("quat_enu_xyzw") && ej["quat_enu_xyzw"].is_array() &&
      ej["quat_enu_xyzw"].size() == 4u) {
    e.quat_enu_xyzw = {
        ej["quat_enu_xyzw"][0].get<double>(),
        ej["quat_enu_xyzw"][1].get<double>(),
        ej["quat_enu_xyzw"][2].get<double>(),
        ej["quat_enu_xyzw"][3].get<double>()};
  }
  if (ej.contains("scale_xyz") && ej["scale_xyz"].is_array() && ej["scale_xyz"].size() == 3u) {
    e.scale_xyz = {
        ej["scale_xyz"][0].get<double>(),
        ej["scale_xyz"][1].get<double>(),
        ej["scale_xyz"][2].get<double>()};
  }
  e.placement_mode = ej.value("placement_mode", std::string("ground_snap"));
  if (ej.contains("param_overrides") && ej["param_overrides"].is_object()) {
    e.param_overrides_json = ej["param_overrides"];
  }
  if (ej.contains("animation_override") && ej["animation_override"].is_object()) {
    e.animation_override_json = ej["animation_override"];
  }
  if (ej.contains("behaviors_override") && ej["behaviors_override"].is_object()) {
    e.behaviors_override_json = ej["behaviors_override"];
  }
  return e;
}

std::uint64_t steady_now_us() noexcept {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}

AcroRatesDto parse_rates_dto(const nlohmann::json& j, const AcroRatesDto& fallback) {
  AcroRatesDto r = fallback;
  if (!j.is_object()) return r;
  r.center_sensitivity_deg_s = j.value("center_sensitivity_deg_s", r.center_sensitivity_deg_s);
  r.max_rate_deg_s = j.value("max_rate_deg_s", r.max_rate_deg_s);
  r.expo = j.value("expo", r.expo);
  r.stick_deadband = j.value("stick_deadband", r.stick_deadband);
  return r;
}

}  // namespace

GroundstationDaemon::HttpResponse GroundstationDaemon::HttpResponse::json(
    int code,
    const nlohmann::json& j) {
  HttpResponse r{};
  r.status_code = code;
  const std::string s = j.dump();
  r.body.assign(s.begin(), s.end());
  return r;
}

GroundstationDaemon::HttpResponse GroundstationDaemon::HttpResponse::error(
    int code,
    const std::string& message) {
  return json(code, {{"ok", false}, {"error", message}});
}

GroundstationDaemon::GroundstationDaemon(DaemonConfig cfg)
    : cfg_(std::move(cfg)),
      fleet_(store_),
      scanner_(
          store_,
          fleet_,
          (std::filesystem::path(cfg_.data_dir) / "arenas").string()),
      race_(store_, fleet_) {}

GroundstationDaemon::~GroundstationDaemon() { stop_server(); }

bool GroundstationDaemon::initialize(std::string* out_error) {
  std::error_code ec;
  std::filesystem::create_directories(cfg_.data_dir, ec);
  const std::filesystem::path db_path = std::filesystem::path(cfg_.data_dir) / "groundstation.db";
  const std::filesystem::path tile_db_path =
      std::filesystem::path(cfg_.data_dir) / "tile_cache.sqlite";

  if (!store_.open(db_path.string(), out_error)) {
    return false;
  }
  if (!tiles_.open(tile_db_path.string(), out_error)) {
    return false;
  }

  auto bcast = [this](const std::string& topic, const nlohmann::json& payload) {
    broadcast_ws_event(topic, payload);
  };
  fleet_.set_event_broadcaster(bcast);
  scanner_.set_event_broadcaster(bcast);
  race_.set_event_broadcaster(bcast);
  race_.set_compositor_pool(&comp_pool_);

  fleet_.seed_starter_fleet_if_empty();
  scanner_.seed_starter_arena_if_empty(cfg_.repo_root_hint);
  if (cfg_.shutdown_token.empty()) {
    if (const char* env_tok = std::getenv("AR_FPV_GSD_SHUTDOWN_TOKEN")) {
      cfg_.shutdown_token = env_tok;
    }
  }
  sync_mast_bridge_binding(store_.get_station_settings(), false);
  return true;
}

void GroundstationDaemon::set_shutdown_callback(std::function<void()> cb) {
  on_shutdown_cb_ = std::move(cb);
}

void GroundstationDaemon::sync_mast_bridge_binding(
    const StationSettingsRecord& settings,
    bool send_ctrl) {
#if defined(__linux__)
  const std::string def_mode = "usb_wfb_direct";
#else
  const std::string def_mode = "mast_bridge_udp";
#endif
  const std::string tx_mode = settings.wfb_config.value("transport_mode", def_mode);
  if (tx_mode == "mast_bridge_udp") {
    const std::string bhost =
        settings.wfb_config.value("mast_bind_host", std::string("0.0.0.0"));
    const auto tport = static_cast<std::uint16_t>(
        std::clamp(settings.wfb_config.value("mast_telemetry_udp_port", 5602), 0, 65535));
    (void)mast_bridge_.bind_or_rebind(bhost, tport);
    if (send_ctrl) {
      const std::string ctrl_ep = settings.wfb_config.value(
          "mast_control_endpoint", std::string("192.168.144.1:5601"));
      (void)mast_bridge_.send_wfb_control_config(ctrl_ep, settings.wfb_config);
    }
  } else {
    mast_bridge_.close();
  }
}

GroundstationDaemon::HttpResponse GroundstationDaemon::try_serve_static_web_asset(
    const std::string& path_only) const {
  if (cfg_.static_web_dir.empty()) {
    return HttpResponse::error(404, "Not Found");
  }
  std::error_code ec;
  const std::filesystem::path web_root =
      std::filesystem::weakly_canonical(std::filesystem::path(cfg_.static_web_dir), ec);
  if (ec || !std::filesystem::exists(web_root, ec)) {
    return HttpResponse::error(404, "Static web directory does not exist");
  }

  std::string rel = path_only;
  while (!rel.empty() && rel.front() == '/') rel.erase(rel.begin());
  if (rel.empty()) rel = "index.html";

  // Reject explicit parent-directory traversal attempts immediately
  if (rel.find("..") != std::string::npos) {
    return HttpResponse::error(403, "Forbidden path traversal");
  }

  std::filesystem::path cand = std::filesystem::weakly_canonical(web_root / rel, ec);
  if (ec) {
    return HttpResponse::error(404, "Invalid static path");
  }
  const std::string root_str = web_root.string();
  const std::string cand_str = cand.string();
  if (cand_str.size() < root_str.size() ||
      cand_str.compare(0, root_str.size(), root_str) != 0) {
    return HttpResponse::error(403, "Forbidden path outside web root");
  }

  if (std::filesystem::is_directory(cand, ec)) {
    cand = cand / "index.html";
  }
  if (!std::filesystem::is_regular_file(cand, ec)) {
    // SPA history-API fallback for extensionless UI routes
    if (std::filesystem::path(rel).extension().empty()) {
      cand = web_root / "index.html";
    }
    if (!std::filesystem::is_regular_file(cand, ec)) {
      return HttpResponse::error(404, "Static asset not found: " + path_only);
    }
  }

  std::ifstream ifs(cand, std::ios::binary | std::ios::ate);
  if (!ifs) {
    return HttpResponse::error(404, "Unable to read static asset");
  }
  const std::streamsize sz = ifs.tellg();
  if (sz < 0 || sz > 64 * 1024 * 1024) {
    return HttpResponse::error(500, "Static asset size out of bounds");
  }
  HttpResponse r{};
  r.status_code = 200;
  r.content_type = guess_static_mime_type(cand);
  r.body.resize(static_cast<std::size_t>(sz));
  ifs.seekg(0);
  if (sz > 0) {
    ifs.read(reinterpret_cast<char*>(r.body.data()), sz);
  }
  return r;
}

void GroundstationDaemon::broadcast_ws_event(
    const std::string& topic,
    const nlohmann::json& payload) {
  const nlohmann::json env = {
      {"topic", topic},
      {"t_epoch_ms", GroundstationStore::now_epoch_ms()},
      {"payload", payload},
  };
  const auto frame = build_ws_text_frame(env.dump());

  std::lock_guard<std::mutex> lk(ws_mu_);
  for (auto it = ws_clients_.begin(); it != ws_clients_.end();) {
    if (!send_all_bytes(*it, frame.data(), frame.size())) {
      net::close_socket(*it);
      it = ws_clients_.erase(it);
    } else {
      ++it;
    }
  }
}

GroundstationDaemon::HttpResponse GroundstationDaemon::handle_http_request(
    const std::string& method,
    const std::string& target_path,
    const std::string& body_str,
    const std::unordered_map<std::string, std::string>& req_headers,
    bool is_loopback_peer) {
  const std::size_t qpos = target_path.find('?');
  const std::string path_only =
      (qpos == std::string::npos) ? target_path : target_path.substr(0, qpos);
  const auto segs = split_path(path_only);

  auto parse_body = [&]() -> nlohmann::json {
    if (body_str.empty()) return nlohmann::json::object();
    auto j = nlohmann::json::parse(body_str, nullptr, false);
    return j.is_discarded() ? nlohmann::json::object() : j;
  };

  if (method == "OPTIONS") {
    return HttpResponse::json(200, {{"ok", true}});
  }

  // Health & Authenticated Loopback Graceful Shutdown
  if (path_only == "/api/v1/health" && method == "GET") {
    return HttpResponse::json(200, {
        {"ok", true},
        {"service", "ar_fpv_gsd"},
        {"data_dir", cfg_.data_dir},
        {"backend_mode", store_.get_station_settings().backend_mode},
    });
  }
  if (path_only == "/api/v1/system/shutdown" && method == "POST") {
    if (!is_loopback_peer) {
      return HttpResponse::error(403, "Forbidden: shutdown restricted to loopback supervisor");
    }
    if (!cfg_.shutdown_token.empty()) {
      std::string supplied;
      auto hit = req_headers.find("x-worldlock-shutdown-token");
      if (hit != req_headers.end()) {
        supplied = hit->second;
      } else {
        const auto b = parse_body();
        supplied = b.value("shutdown_token", std::string{});
      }
      if (supplied != cfg_.shutdown_token) {
        return HttpResponse::error(403, "Forbidden: invalid shutdown token");
      }
    }
    shutdown_requested_.store(true);
    if (on_shutdown_cb_) {
      on_shutdown_cb_();
    }
    return HttpResponse::json(200, {{"ok", true}, {"status", "SHUTTING_DOWN"}});
  }

  // ---------------- STAGE 1: STATION SETUP ----------------
  if (path_only == "/api/v1/setup/probe" && method == "GET") {
    const auto settings = store_.get_station_settings();
    const auto mast_snap = mast_bridge_.snapshot_status(steady_now_us());
    const auto rep = StationSetupProbe::probe_all(settings, &mast_snap);
    return HttpResponse::json(200, {
        {"ok", true},
        {"settings", to_json_dto(settings)},
        {"readiness", StationSetupProbe::to_json(rep)},
    });
  }
  if (path_only == "/api/v1/setup/settings") {
    if (method == "GET") {
      return HttpResponse::json(200, {{"ok", true}, {"settings", to_json_dto(store_.get_station_settings())}});
    }
    if (method == "PUT" || method == "POST") {
      auto cur = store_.get_station_settings();
      const auto b = parse_body();
      cur.backend_mode = b.value("backend_mode", cur.backend_mode);
      if (b.contains("wfb_config") && b["wfb_config"].is_object()) cur.wfb_config = b["wfb_config"];
      if (b.contains("rtk_base_config") && b["rtk_base_config"].is_object()) {
        cur.rtk_base_config = b["rtk_base_config"];
      }
      if (b.contains("drm_outputs") && b["drm_outputs"].is_object()) cur.drm_outputs = b["drm_outputs"];
      if (b.contains("tile_providers") && b["tile_providers"].is_object()) {
        cur.tile_providers = b["tile_providers"];
      }
      std::string err;
      if (!store_.save_station_settings(cur, &err)) return HttpResponse::error(400, err);
      sync_mast_bridge_binding(cur, true);
      const auto mast_snap = mast_bridge_.snapshot_status(steady_now_us());
      return HttpResponse::json(200, {
          {"ok", true},
          {"settings", to_json_dto(store_.get_station_settings())},
          {"readiness", StationSetupProbe::to_json(StationSetupProbe::probe_all(cur, &mast_snap))},
      });
    }
  }
  if (path_only == "/api/v1/emergency/disarm" && method == "POST") {
    scanner_.abort_active_scan();
    race_.stop_or_abort_session(true);
    fleet_.emergency_disarm_all();
    return HttpResponse::json(200, {{"ok", true}, {"status", "ALL_DISARMED"}});
  }

  // ---------------- STAGE 2: FLEET, ELRS BIND, PILOTS & RADIOS ----------------
  if (path_only == "/api/v1/pilots") {
    if (method == "GET") {
      nlohmann::json arr = nlohmann::json::array();
      for (const auto& p : store_.list_pilots(false)) arr.push_back(to_json_dto(p));
      return HttpResponse::json(200, {{"ok", true}, {"pilots", std::move(arr)}});
    }
    if (method == "POST") {
      const auto b = parse_body();
      PilotRecord p{};
      p.pilot_id = b.value("pilot_id", std::string{});
      p.callsign = b.value("callsign", std::string{});
      if (p.callsign.empty()) return HttpResponse::error(400, "callsign is required");
      p.display_name = b.value("display_name", p.callsign);
      p.accent_color_hex = b.value("accent_color_hex", std::string("#14f1d9"));
      p.channel_map = b.value("channel_map", std::string("AETR"));
      if (b.contains("roll_rates")) p.roll_rates = parse_rates_dto(b["roll_rates"], p.roll_rates);
      if (b.contains("pitch_rates")) p.pitch_rates = parse_rates_dto(b["pitch_rates"], p.pitch_rates);
      if (b.contains("yaw_rates")) p.yaw_rates = parse_rates_dto(b["yaw_rates"], p.yaw_rates);
      std::string err;
      if (!store_.upsert_pilot(p, &err)) return HttpResponse::error(400, err);
      fleet_.sync_from_store();
      return HttpResponse::json(200, {{"ok", true}, {"pilot", to_json_dto(p)}});
    }
  }
  if (segs.size() == 4 && segs[0] == "api" && segs[1] == "v1" && segs[2] == "pilots" &&
      method == "DELETE") {
    store_.archive_pilot(segs[3]);
    fleet_.sync_from_store();
    return HttpResponse::json(200, {{"ok", true}});
  }

  if (path_only == "/api/v1/radios") {
    if (method == "GET") {
      nlohmann::json arr = nlohmann::json::array();
      for (const auto& r : store_.list_radios()) arr.push_back(to_json_dto(r));
      return HttpResponse::json(200, {{"ok", true}, {"radios", std::move(arr)}});
    }
    if (method == "POST") {
      const auto b = parse_body();
      RadioRecord r{};
      r.radio_id = b.value("radio_id", std::string{});
      r.friendly_name = b.value("friendly_name", std::string("EdgeTX ELRS Radio"));
      r.elrs_uid_hex = b.value("elrs_uid_hex", std::string{});
      r.elrs_model_id = b.value("elrs_model_id", 0);
      r.usb_hid_fingerprint = b.value("usb_hid_fingerprint", std::string{});
      r.default_pilot_id = b.value("default_pilot_id", std::string{});
      std::string err;
      if (!store_.upsert_radio(r, &err)) return HttpResponse::error(400, err);
      fleet_.sync_from_store();
      return HttpResponse::json(200, {{"ok", true}, {"radio", to_json_dto(r)}});
    }
  }

  if (path_only == "/api/v1/drones") {
    if (method == "GET") {
      fleet_.sync_from_store();
      nlohmann::json arr = nlohmann::json::array();
      for (const auto& d : store_.list_drones()) {
        nlohmann::json item = to_json_dto(d);
        item["recommended_match"] = to_json_dto(store_.resolve_recommended_pilot(d.drone_id));
        if (const auto live = fleet_.get_live_drone(d.drone_id); live.has_value()) {
          item["live"] = FleetAndPilotManager::live_drone_to_json(*live);
        }
        arr.push_back(std::move(item));
      }
      return HttpResponse::json(200, {{"ok", true}, {"drones", std::move(arr)}});
    }
    if (method == "POST") {
      const auto b = parse_body();
      DroneRecord d{};
      d.drone_id = b.value("drone_id", std::string{});
      if (!d.drone_id.empty()) {
        if (auto ex = store_.get_drone(d.drone_id); ex.has_value()) d = *ex;
      }
      d.callsign = b.value("callsign", d.callsign.empty() ? "QUAD-NEW" : d.callsign);
      d.hardware_serial = b.value("hardware_serial", d.hardware_serial);
      d.som_profile = b.value("som_profile", d.som_profile);
      d.wfb_link_id = b.value("wfb_link_id", d.wfb_link_id);
      d.mavlink_sysid = b.value("mavlink_sysid", d.mavlink_sysid);
      d.bound_radio_id = b.value("bound_radio_id", d.bound_radio_id);
      d.last_pilot_id = b.value("last_pilot_id", d.last_pilot_id);
      if (b.contains("intrinsics") && b["intrinsics"].is_object()) d.intrinsics_json = b["intrinsics"];
      std::string err;
      if (!store_.upsert_drone(d, &err)) return HttpResponse::error(400, err);
      fleet_.sync_from_store();
      return HttpResponse::json(200, {{"ok", true}, {"drone", to_json_dto(d)}});
    }
  }

  if (segs.size() == 5 && segs[0] == "api" && segs[1] == "v1" && segs[2] == "drones" &&
      method == "POST") {
    const std::string& drone_id = segs[3];
    const std::string& action = segs[4];
    const auto b = parse_body();
    if (action == "elrs-bind") {
      nlohmann::json resp;
      std::string err;
      if (!fleet_.trigger_elrs_bind_mode(
              drone_id,
              b.value("radio_id", std::string{}),
              b.value("pilot_id", std::string{}),
              &resp,
              &err)) {
        return HttpResponse::error(409, err);
      }
      return HttpResponse::json(200, {{"ok", true}, {"bind", resp}});
    }
    if (action == "elrs-bind-confirm") {
      std::string err;
      if (!fleet_.complete_elrs_bind_handshake(
              drone_id,
              b.value("radio_id", std::string{}),
              b.value("pilot_id", std::string{}),
              &err)) {
        return HttpResponse::error(400, err);
      }
      return HttpResponse::json(200, {
          {"ok", true},
          {"recommended_match", to_json_dto(store_.resolve_recommended_pilot(drone_id))},
      });
    }
    if (action == "wiggle") {
      std::array<double, 4> sticks{0.68, -0.35, 0.20, 0.12};
      if (b.contains("sticks_rpyt") && b["sticks_rpyt"].is_array() && b["sticks_rpyt"].size() == 4u) {
        for (std::size_t i = 0; i < 4u; ++i) sticks[i] = b["sticks_rpyt"][i].get<double>();
      }
      fleet_.inject_stick_preview(drone_id, sticks);
      return HttpResponse::json(200, {{"ok", true}, {"sticks_rpyt", sticks}});
    }
  }

  // ---------------- STAGE 3: SATELLITE TILES, GEOFENCE & 3D ARENA SCAN ----------------
  if (segs.size() == 7 && segs[0] == "api" && segs[1] == "v1" && segs[2] == "tiles" &&
      method == "GET") {
    const std::string& provider = segs[3];
    const int z = std::atoi(segs[4].c_str());
    const int x = std::atoi(segs[5].c_str());
    std::string y_str = segs[6];
    if (const auto dot = y_str.find('.'); dot != std::string::npos) y_str = y_str.substr(0, dot);
    const int y = std::atoi(y_str.c_str());

    const auto st = store_.get_station_settings();
    const std::string custom_url = st.tile_providers.value("custom_xyz_url", std::string{});
    const auto tile = tiles_.get_or_fetch_tile(provider, z, x, y, custom_url, true);
    HttpResponse resp{};
    resp.status_code = 200;
    resp.content_type = tile.content_type;
    resp.body = tile.bytes;
    return resp;
  }
  if (path_only == "/api/v1/tiles/stats" && method == "GET") {
    const auto s = tiles_.get_stats();
    return HttpResponse::json(200, {
        {"ok", true},
        {"cached_tile_count", s.cached_tile_count},
        {"total_bytes", s.total_bytes},
    });
  }
  if (path_only == "/api/v1/tiles/prefetch" && method == "POST") {
    const auto b = parse_body();
    const auto st = store_.get_station_settings();
    const auto res = tiles_.prefetch_bounding_box(
        b.value("provider", std::string("esri_world_imagery")),
        b.value("lat_deg", 30.267153),
        b.value("lon_deg", -97.743061),
        b.value("radius_m", 350.0),
        b.value("min_zoom", 15),
        b.value("max_zoom", 18),
        st.tile_providers.value("custom_xyz_url", std::string{}));
    return HttpResponse::json(200, {{"ok", true}, {"prefetch", res}});
  }

  if (path_only == "/api/v1/arenas") {
    if (method == "GET") {
      nlohmann::json arr = nlohmann::json::array();
      for (const auto& a : store_.list_arenas()) arr.push_back(to_json_dto(a));
      return HttpResponse::json(200, {{"ok", true}, {"arenas", std::move(arr)}});
    }
    if (method == "POST") {
      const auto b = parse_body();
      ArenaRecord a{};
      a.arena_id = b.value("arena_id", std::string{});
      if (!a.arena_id.empty()) {
        if (auto ex = store_.get_arena(a.arena_id); ex.has_value()) a = *ex;
      }
      a.name = b.value("name", a.name.empty() ? "Field Arena" : a.name);
      a.pad_lat_deg = b.value("pad_lat_deg", a.pad_lat_deg);
      a.pad_lon_deg = b.value("pad_lon_deg", a.pad_lon_deg);
      a.pad_alt_ellipsoid_m = b.value("pad_alt_ellipsoid_m", a.pad_alt_ellipsoid_m);
      if (b.contains("geofence_geojson")) {
        a.geofence_geojson = b["geofence_geojson"].is_string()
                                 ? b["geofence_geojson"].get<std::string>()
                                 : b["geofence_geojson"].dump();
      }
      a.min_alt_enu_m = b.value("min_alt_enu_m", a.min_alt_enu_m);
      a.max_alt_enu_m = b.value("max_alt_enu_m", a.max_alt_enu_m);
      a.safety_inset_m = b.value("safety_inset_m", a.safety_inset_m);
      std::string err;
      if (!store_.upsert_arena(a, &err)) return HttpResponse::error(400, err);
      return HttpResponse::json(200, {{"ok", true}, {"arena", to_json_dto(a)}});
    }
  }
  if (path_only == "/api/v1/arenas/preview-plan" && method == "POST") {
    const auto b = parse_body();
    ArenaRecord a{};
    a.pad_lat_deg = b.value("pad_lat_deg", 30.267153);
    a.pad_lon_deg = b.value("pad_lon_deg", -97.743061);
    a.pad_alt_ellipsoid_m = b.value("pad_alt_ellipsoid_m", 165.0);
    if (b.contains("geofence_geojson")) {
      a.geofence_geojson = b["geofence_geojson"].is_string()
                               ? b["geofence_geojson"].get<std::string>()
                               : b["geofence_geojson"].dump();
    }
    a.min_alt_enu_m = b.value("min_alt_enu_m", 0.0);
    a.max_alt_enu_m = b.value("max_alt_enu_m", 25.0);
    a.safety_inset_m = b.value("safety_inset_m", 2.5);
    const double dur = b.value("target_duration_s", 360.0);
    return HttpResponse::json(200, {
        {"ok", true},
        {"preview", scanner_.preview_geofence_and_trajectory(a, dur)},
    });
  }
  if (path_only == "/api/v1/arenas/scan-status" && method == "GET") {
    return HttpResponse::json(200, {
        {"ok", true},
        {"scan", ScanOrchestrator::status_to_json(scanner_.get_status())},
    });
  }
  if (path_only == "/api/v1/arenas/scan-abort" && method == "POST") {
    scanner_.abort_active_scan();
    return HttpResponse::json(200, {{"ok", true}});
  }
  if (segs.size() == 5 && segs[0] == "api" && segs[1] == "v1" && segs[2] == "arenas") {
    const std::string& arena_id = segs[3];
    const std::string& sub = segs[4];
    if (sub == "scan" && method == "POST") {
      const auto b = parse_body();
      std::string err;
      if (!scanner_.start_3d_reconstruction_sequence(
              arena_id,
              b.value("drone_id", std::string{}),
              b.value("high_density_quality", false),
              &err)) {
        return HttpResponse::error(400, err);
      }
      return HttpResponse::json(200, {
          {"ok", true},
          {"scan", ScanOrchestrator::status_to_json(scanner_.get_status())},
      });
    }
    if (sub == "mesh.glb" && method == "GET") {
      const auto a_opt = store_.get_arena(arena_id);
      if (!a_opt.has_value() || a_opt->scanned_glb_path.empty() ||
          !std::filesystem::exists(a_opt->scanned_glb_path)) {
        return HttpResponse::error(404, "Arena .glb mesh not yet reconstructed");
      }
      std::ifstream ifs(a_opt->scanned_glb_path, std::ios::binary | std::ios::ate);
      if (!ifs.is_open()) return HttpResponse::error(500, "Failed opening .glb file");
      const auto sz = ifs.tellg();
      ifs.seekg(0, std::ios::beg);
      HttpResponse resp{};
      resp.status_code = 200;
      resp.content_type = "model/gltf-binary";
      resp.body.resize(static_cast<std::size_t>(sz));
      ifs.read(reinterpret_cast<char*>(resp.body.data()), sz);
      return resp;
    }
  }

  // ---------------- STAGE 4: 3D WORLD EDITOR, SHARED ASSET CATALOG & SCENARIOS ----------------
  if (path_only == "/api/v1/assets/catalog" && method == "GET") {
    nlohmann::json blueprints_j = nlohmann::json::array();
    for (const auto& bp : visual_design::AssetCatalog::builtin_blueprints()) {
      blueprints_j.push_back(bp.to_entity_definition_dto_json());
    }
    nlohmann::json prefabs_j = nlohmann::json::array();
    for (const auto& pf : visual_design::AssetCatalog::builtin_prefabs()) {
      prefabs_j.push_back(pf.to_json());
    }
    return HttpResponse::json(200, {
        {"ok", true},
        {"blueprints", std::move(blueprints_j)},
        {"prefabs", std::move(prefabs_j)},
        {"game_modes", IGameModeDefinition::list_supported_game_modes_metadata_json()},
    });
  }
  if (segs.size() == 5 && segs[0] == "api" && segs[1] == "v1" && segs[2] == "assets" &&
      segs[4] == "preview-mesh" && method == "GET") {
    const std::string def_id = url_decode(segs[3]);
    auto bp_opt = visual_design::AssetCatalog::find_blueprint(def_id);
    if (!bp_opt.has_value()) {
      for (const auto& sd : store_.list_entity_definitions()) {
        if (sd.def_id == def_id) {
          visual_design::AssetBlueprint custom{};
          custom.def_id = sd.def_id;
          custom.category = sd.category;
          custom.display_name = sd.display_name;
          custom.description = sd.description;
          custom.shape_kind = sd.mesh_source_json.value("shape_kind", std::string("rect_gate"));
          custom.capability_flags =
              visual_design::capability_flags_from_names(sd.capabilities_json);
          custom.default_params_json = sd.default_params_json;
          custom.default_animation =
              EntityAnimationSpec::from_json(sd.default_animation_json, 0);
          bp_opt = std::move(custom);
          break;
        }
      }
    }
    if (!bp_opt.has_value()) {
      return HttpResponse::error(404, "Unknown asset blueprint: " + def_id);
    }

    const auto qparams = parse_query_params(target_path);
    nlohmann::json overrides = nlohmann::json::object();
    auto copy_float_param = [&](const char* key) {
      if (const auto it = qparams.find(key); it != qparams.end() && !it->second.empty()) {
        overrides[key] = std::strtod(it->second.c_str(), nullptr);
      }
    };
    copy_float_param("half_width_m");
    copy_float_param("half_height_m");
    copy_float_param("radius_m");
    copy_float_param("height_m");
    copy_float_param("cooldown_s");
    if (qparams.contains("neon_r") && qparams.contains("neon_g") && qparams.contains("neon_b")) {
      overrides["neon_hue_rgb"] = {
          std::clamp(std::strtod(qparams.at("neon_r").c_str(), nullptr), 0.0, 1.0),
          std::clamp(std::strtod(qparams.at("neon_g").c_str(), nullptr), 0.0, 1.0),
          std::clamp(std::strtod(qparams.at("neon_b").c_str(), nullptr), 0.0, 1.0),
      };
    }

    Eigen::Vector3f scale_xyz(1.0f, 1.0f, 1.0f);
    if (const auto it = qparams.find("scale_x"); it != qparams.end()) {
      scale_xyz.x() = std::max(0.1f, static_cast<float>(std::strtod(it->second.c_str(), nullptr)));
    }
    if (const auto it = qparams.find("scale_y"); it != qparams.end()) {
      scale_xyz.y() = std::max(0.1f, static_cast<float>(std::strtod(it->second.c_str(), nullptr)));
    }
    if (const auto it = qparams.find("scale_z"); it != qparams.end()) {
      scale_xyz.z() = std::max(0.1f, static_cast<float>(std::strtod(it->second.c_str(), nullptr)));
    }
    float hdr_power = 3.85f;
    if (const auto it = qparams.find("hdr_power"); it != qparams.end() && !it->second.empty()) {
      hdr_power = std::clamp(
          static_cast<float>(std::strtod(it->second.c_str(), nullptr)), 0.05f, 6.0f);
    }

    const auto mesh =
        visual_design::AssetCatalog::generate_preview_mesh(*bp_opt, overrides, scale_xyz, hdr_power);
    HttpResponse resp{};
    resp.status_code = 200;
    resp.content_type = "application/octet-stream";
    resp.body = visual_design::AssetCatalog::encode_preview_mesh_wlm1(mesh);
    return resp;
  }
  if (path_only == "/api/v1/prefabs/instantiate" && method == "POST") {
    const auto b = parse_body();
    const std::string prefab_id = b.value("prefab_id", std::string{});
    std::array<double, 3> pos{0.0, 0.0, 0.0};
    std::array<double, 4> quat{0.0, 0.0, 0.0, 1.0};
    if (b.contains("pos_enu_m") && b["pos_enu_m"].is_array() && b["pos_enu_m"].size() == 3u) {
      pos = {
          b["pos_enu_m"][0].get<double>(),
          b["pos_enu_m"][1].get<double>(),
          b["pos_enu_m"][2].get<double>()};
    }
    if (b.contains("quat_enu_xyzw") && b["quat_enu_xyzw"].is_array() &&
        b["quat_enu_xyzw"].size() == 4u) {
      quat = {
          b["quat_enu_xyzw"][0].get<double>(),
          b["quat_enu_xyzw"][1].get<double>(),
          b["quat_enu_xyzw"][2].get<double>(),
          b["quat_enu_xyzw"][3].get<double>()};
    }
    const auto nodes = ResolvedSceneGraph::instantiate_prefab_nodes(prefab_id, pos, quat);
    if (nodes.empty()) {
      return HttpResponse::error(404, "Unknown prefab_id: " + prefab_id);
    }
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& n : nodes) arr.push_back(to_json_dto(n));
    return HttpResponse::json(200, {
        {"ok", true},
        {"prefab_id", prefab_id},
        {"entities", std::move(arr)},
    });
  }
  if (path_only == "/api/v1/entity-definitions" && method == "GET") {
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& e : store_.list_entity_definitions()) arr.push_back(to_json_dto(e));
    return HttpResponse::json(200, {{"ok", true}, {"entity_definitions", std::move(arr)}});
  }
  if (path_only == "/api/v1/scenarios") {
    if (method == "GET") {
      const auto qparams = parse_query_params(target_path);
      const std::string filter_arena =
          qparams.contains("arena_id") ? qparams.at("arena_id") : std::string{};
      nlohmann::json arr = nlohmann::json::array();
      for (const auto& s : store_.list_scenarios(filter_arena)) arr.push_back(to_json_dto(s));
      return HttpResponse::json(200, {{"ok", true}, {"scenarios", std::move(arr)}});
    }
    if (method == "POST") {
      const auto b = parse_body();
      ScenarioRecord s{};
      s.scenario_id = b.value("scenario_id", std::string{});
      s.arena_id = b.value("arena_id", std::string{});
      if (s.arena_id.empty()) return HttpResponse::error(400, "arena_id is required");
      s.name = b.value("name", std::string("Race Scenario"));
      s.scenario_type = b.value("scenario_type", std::string("race_v1"));
      if (b.contains("rules") && b["rules"].is_object()) s.rules_json = b["rules"];
      if (b.contains("game_mode") && b["game_mode"].is_object()) {
        s.game_mode_json = b["game_mode"];
        if (!b.contains("scenario_type") && s.game_mode_json.contains("mode_type")) {
          s.scenario_type = s.game_mode_json.value("mode_type", std::string("race"));
        }
      }
      if (b.contains("entities") && b["entities"].is_array()) {
        int idx = 0;
        for (const auto& ej : b["entities"]) {
          s.entities.push_back(parse_scenario_entity_dto(ej, idx));
          ++idx;
        }
      }
      std::string err;
      if (!store_.upsert_scenario(s, &err)) return HttpResponse::error(400, err);
      // Export both a per-scenario manifest file AND the latest arena_manifest.json snapshot
      const std::filesystem::path arena_dir =
          std::filesystem::path(cfg_.data_dir) / "arenas" / s.arena_id;
      const std::string per_scen_man_path =
          (arena_dir / "scenarios" / (s.scenario_id + ".manifest.json")).string();
      const std::string man_path = (arena_dir / "arena_manifest.json").string();
      store_.export_arena_and_scenario_manifest(s.scenario_id, per_scen_man_path, nullptr);
      store_.export_arena_and_scenario_manifest(s.scenario_id, man_path, nullptr);
      return HttpResponse::json(200, {
          {"ok", true},
          {"scenario", to_json_dto(*store_.get_scenario(s.scenario_id))},
          {"exported_manifest_path", man_path},
          {"exported_scenario_manifest_path", per_scen_man_path},
      });
    }
  }
  if (segs.size() == 4 && segs[0] == "api" && segs[1] == "v1" && segs[2] == "scenarios" &&
      method == "DELETE") {
    const std::string scen_id = url_decode(segs[3]);
    const auto existing = store_.get_scenario(scen_id);
    std::string err;
    if (!store_.delete_scenario(scen_id, &err)) {
      return HttpResponse::error(404, err.empty() ? "Scenario not found" : err);
    }
    if (existing.has_value()) {
      std::error_code ec;
      std::filesystem::remove(
          std::filesystem::path(cfg_.data_dir) / "arenas" / existing->arena_id / "scenarios" /
              (scen_id + ".manifest.json"),
          ec);
    }
    return HttpResponse::json(200, {{"ok", true}, {"deleted_scenario_id", scen_id}});
  }
  if (path_only == "/api/v1/scenarios/validate" && method == "POST") {
    const auto b = parse_body();
    const std::string arena_id = b.value("arena_id", std::string{});
    const auto a_opt = store_.get_arena(arena_id);
    if (!a_opt.has_value()) return HttpResponse::error(404, "Arena not found");

    ScenarioRecord draft{};
    draft.arena_id = arena_id;
    draft.scenario_type = b.value("scenario_type", std::string("race_v1"));
    if (b.contains("rules") && b["rules"].is_object()) draft.rules_json = b["rules"];
    if (b.contains("game_mode") && b["game_mode"].is_object()) {
      draft.game_mode_json = b["game_mode"];
    }
    if (b.contains("entities") && b["entities"].is_array()) {
      int idx = 0;
      for (const auto& ej : b["entities"]) {
        draft.entities.push_back(parse_scenario_entity_dto(ej, idx));
        ++idx;
      }
    }

    auto gf_val = scanner_.validate_scenario_entities(*a_opt, draft.entities);
    const auto graph = ResolvedSceneGraph::build(draft.entities, store_.list_entity_definitions());
    const auto gm = IGameModeDefinition::parse_or_migrate(draft, graph);
    const auto mode_rep = gm->validate(graph);
    gf_val["mode_validation"] = mode_rep.to_json();
    gf_val["ready_to_launch"] = gf_val.value("valid", false) && mode_rep.ready_to_launch;

    return HttpResponse::json(200, {
        {"ok", true},
        {"validation", std::move(gf_val)},
        {"mode_validation", mode_rep.to_json()},
        {"resolved_game_mode", gm->to_json()},
    });
  }

  // ---------------- STAGE 5: EVENT / RACE CONTROL & BLACKBOX VAULT ----------------
  if (path_only == "/api/v1/race/lobby" && method == "GET") {
    fleet_.sync_from_store();
    nlohmann::json slots = nlohmann::json::array();
    for (const auto& d : store_.list_drones()) {
      const auto rec_match = store_.resolve_recommended_pilot(d.drone_id);
      const auto live = fleet_.get_live_drone(d.drone_id);
      slots.push_back({
          {"drone", to_json_dto(d)},
          {"recommended_match", to_json_dto(rec_match)},
          {"live", live.has_value() ? FleetAndPilotManager::live_drone_to_json(*live)
                                    : nlohmann::json::object()},
      });
    }
    nlohmann::json pilots_j = nlohmann::json::array();
    for (const auto& p : store_.list_pilots(false)) pilots_j.push_back(to_json_dto(p));
    nlohmann::json radios_j = nlohmann::json::array();
    for (const auto& r : store_.list_radios()) radios_j.push_back(to_json_dto(r));
    return HttpResponse::json(200, {
        {"ok", true},
        {"drone_slots", std::move(slots)},
        {"pilots", std::move(pilots_j)},
        {"radios", std::move(radios_j)},
        {"live_race", race_.snapshot_live_race_state()},
    });
  }
  if (path_only == "/api/v1/race/start" && method == "POST") {
    const auto b = parse_body();
    const std::string scenario_id = b.value("scenario_id", std::string{});
    const double countdown_s = b.value("countdown_seconds", 3.0);
    std::vector<SessionParticipantRecord> parts;
    if (b.contains("participants") && b["participants"].is_array()) {
      for (const auto& pj : b["participants"]) {
        SessionParticipantRecord p{};
        p.drone_id = pj.value("drone_id", std::string{});
        p.pilot_id = pj.value("pilot_id", std::string{});
        p.radio_id = pj.value("radio_id", std::string{});
        p.drm_connector = pj.value("drm_connector", std::string{});
        if (!p.drone_id.empty() && !p.pilot_id.empty()) {
          parts.push_back(std::move(p));
        }
      }
    }
    const std::string bb_root = (std::filesystem::path(cfg_.data_dir) / "blackbox").string();
    EventSessionRecord sess{};
    std::string err;
    if (!race_.start_race_session(scenario_id, parts, bb_root, countdown_s, &sess, &err)) {
      return HttpResponse::error(400, err);
    }
    return HttpResponse::json(200, {
        {"ok", true},
        {"session", to_json_dto(sess)},
        {"live_race", race_.snapshot_live_race_state()},
    });
  }
  if (path_only == "/api/v1/race/stop" && method == "POST") {
    const auto b = parse_body();
    const bool aborted = b.value("aborted", false);
    race_.stop_or_abort_session(aborted);
    return HttpResponse::json(200, {
        {"ok", true},
        {"live_race", race_.snapshot_live_race_state()},
    });
  }
  if (path_only == "/api/v1/race/live" && method == "GET") {
    return HttpResponse::json(200, {
        {"ok", true},
        {"live_race", race_.snapshot_live_race_state()},
        {"compositor", comp_pool_.snapshot_diagnostics_json()},
    });
  }
  if (path_only == "/api/v1/race/peer_graphics") {
    if (method == "GET") {
      return HttpResponse::json(200, {
          {"ok", true},
          {"peer_graphics", comp_pool_.peer_graphics_config().to_json()},
      });
    }
    if (method == "PATCH" || method == "PUT" || method == "POST") {
      const auto b = parse_body();
      PeerGraphicsConfig cfg = comp_pool_.peer_graphics_config();
      cfg.apply_json_patch(b);
      comp_pool_.set_peer_graphics_config(cfg);
      const nlohmann::json cfg_j = cfg.to_json();
      broadcast_ws_event("peer_graphics_updated", cfg_j);
      return HttpResponse::json(200, {
          {"ok", true},
          {"peer_graphics", cfg_j},
      });
    }
  }
  if (path_only == "/api/v1/race/gameplay_overlay" &&
      (method == "PUT" || method == "POST" || method == "PATCH")) {
    const auto b = parse_body();
    const std::string drone_id = b.value("drone_id", std::string{});
    if (drone_id.empty()) {
      return HttpResponse::error(400, "drone_id is required");
    }
    const nlohmann::json state_j =
        (b.contains("gameplay_state") && b["gameplay_state"].is_object()) ? b["gameplay_state"] : b;
    const EgoGameplayOverlayState st = EgoGameplayOverlayState::from_json(state_j);
    if (!comp_pool_.set_drone_gameplay_overlay_state(drone_id, st)) {
      return HttpResponse::error(404, "No active compositor session for drone_id: " + drone_id);
    }
    nlohmann::json targets_j = nlohmann::json::array();
    for (const auto& t : comp_pool_.get_drone_resolved_peer_targets(drone_id)) {
      targets_j.push_back({
          {"peer_id", t.peer_id},
          {"pose_available", t.pose_available},
          {"fused_com_enu_m",
           {t.fused_com_enu_m.x(), t.fused_com_enu_m.y(), t.fused_com_enu_m.z()}},
          {"range_m", t.range_m},
          {"boresight_angle_deg", t.boresight_angle_rad * (180.0 / 3.14159265358979323846)},
          {"in_front_and_in_fov", t.in_front_and_in_fov},
          {"occluded_by_static_mesh", t.occluded_by_static_mesh},
          {"cv_obs_valid", t.cv_obs_valid},
      });
    }
    broadcast_ws_event(
        "gameplay_overlay_updated", {{"drone_id", drone_id}, {"gameplay_state", st.to_json()}});
    return HttpResponse::json(200, {
        {"ok", true},
        {"drone_id", drone_id},
        {"gameplay_state", st.to_json()},
        {"resolved_targets", std::move(targets_j)},
    });
  }
  if (path_only == "/api/v1/sessions" && method == "GET") {
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& s : store_.list_event_sessions(50)) arr.push_back(to_json_dto(s));
    return HttpResponse::json(200, {{"ok", true}, {"sessions", std::move(arr)}});
  }
  if (segs.size() == 5 && segs[0] == "api" && segs[1] == "v1" && segs[2] == "sessions" &&
      segs[4] == "details" && method == "GET") {
    const std::string& sid = segs[3];
    const auto s_opt = store_.get_event_session(sid);
    if (!s_opt.has_value()) return HttpResponse::error(404, "Session not found");
    nlohmann::json splits_j = nlohmann::json::array();
    for (const auto& sp : store_.list_session_splits(sid)) splits_j.push_back(to_json_dto(sp));
    nlohmann::json laps_j = nlohmann::json::array();
    for (const auto& lp : store_.list_session_laps(sid)) laps_j.push_back(to_json_dto(lp));
    nlohmann::json arts_j = nlohmann::json::array();
    for (const auto& a : store_.list_blackbox_artifacts(sid)) {
      nlohmann::json aj = to_json_dto(a);
      if (!a.perf_report_json_path.empty() && std::filesystem::exists(a.perf_report_json_path)) {
        std::ifstream pfs(a.perf_report_json_path);
        aj["perf_report"] = nlohmann::json::parse(pfs, nullptr, false);
      }
      arts_j.push_back(std::move(aj));
    }
    return HttpResponse::json(200, {
        {"ok", true},
        {"session", to_json_dto(*s_opt)},
        {"splits", std::move(splits_j)},
        {"laps", std::move(laps_j)},
        {"blackbox_artifacts", std::move(arts_j)},
    });
  }
  if (path_only == "/api/v1/blackbox" && method == "GET") {
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& a : store_.list_blackbox_artifacts()) arr.push_back(to_json_dto(a));
    return HttpResponse::json(200, {{"ok", true}, {"artifacts", std::move(arr)}});
  }

  if (!cfg_.static_web_dir.empty() && method == "GET" &&
      path_only.rfind("/api/", 0) != 0 && path_only != "/ws") {
    return try_serve_static_web_asset(path_only);
  }

  return HttpResponse::error(404, "Unknown endpoint: " + method + " " + path_only);
}

bool GroundstationDaemon::start_server(std::string* out_error) {
  if (running_.load()) return true;
  if (!net::ensure_sockets_initialized()) {
    if (out_error != nullptr) *out_error = "WSAStartup() failed";
    return false;
  }

  listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd_ == net::kInvalidSocket) {
    if (out_error != nullptr) *out_error = "socket() failed";
    return false;
  }
  net::set_socket_reuseaddr(listen_fd_);

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(cfg_.port);
  ::inet_pton(AF_INET, cfg_.bind_host.c_str(), &addr.sin_addr);

  if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
    if (out_error != nullptr) {
      *out_error = "bind() failed on " + cfg_.bind_host + ":" + std::to_string(cfg_.port);
    }
    net::close_socket(listen_fd_);
    listen_fd_ = net::kInvalidSocket;
    return false;
  }

  sockaddr_in actual{};
  net::SockLen alen = sizeof(actual);
  if (::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&actual), &alen) == 0) {
    bound_port_ = ntohs(actual.sin_port);
  } else {
    bound_port_ = cfg_.port;
  }

  if (::listen(listen_fd_, 64) != 0) {
    if (out_error != nullptr) *out_error = "listen() failed";
    net::close_socket(listen_fd_);
    listen_fd_ = net::kInvalidSocket;
    return false;
  }

  running_.store(true);
  accept_thread_ = std::thread([this]() { accept_loop(); });
  tick_thread_ = std::thread([this]() { sim_and_telemetry_loop(); });
  return true;
}

void GroundstationDaemon::stop_server() noexcept {
  if (!running_.exchange(false)) return;
  if (listen_fd_ != net::kInvalidSocket) {
    net::shutdown_socket_rdwr(listen_fd_);
    net::close_socket(listen_fd_);
    listen_fd_ = net::kInvalidSocket;
  }
  if (accept_thread_.joinable()) accept_thread_.join();
  if (tick_thread_.joinable()) tick_thread_.join();

  {
    std::lock_guard<std::mutex> lk(ws_mu_);
    for (net::SocketHandle fd : ws_clients_) {
      net::shutdown_socket_rdwr(fd);
      net::close_socket(fd);
    }
    ws_clients_.clear();
  }
  mast_bridge_.close();
  scanner_.abort_active_scan();
  scanner_.wait_for_completion();
  race_.stop_or_abort_session(true);
}

void GroundstationDaemon::accept_loop() {
  while (running_.load()) {
    sockaddr_in caddr{};
    net::SockLen clen = sizeof(caddr);
    const net::SocketHandle cfd =
        ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&caddr), &clen);
    if (cfd == net::kInvalidSocket) {
      if (!running_.load()) break;
      continue;
    }
    net::apply_socket_nosigpipe(cfd);
    const bool is_loopback = (ntohl(caddr.sin_addr.s_addr) == INADDR_LOOPBACK);
    std::thread([this, cfd, is_loopback]() { handle_client_socket(cfd, is_loopback); }).detach();
  }
}

void GroundstationDaemon::handle_client_socket(
    net::SocketHandle client_fd,
    bool is_loopback_peer) {
  std::string raw;
  raw.reserve(8192);
  char buf[4096];
  std::size_t header_end = std::string::npos;

  while (header_end == std::string::npos && raw.size() < 65536u) {
    const net::SSize n = net::socket_recv(client_fd, buf, sizeof(buf));
    if (n <= 0) {
      net::close_socket(client_fd);
      return;
    }
    raw.append(buf, static_cast<std::size_t>(n));
    header_end = raw.find("\r\n\r\n");
  }
  if (header_end == std::string::npos) {
    net::close_socket(client_fd);
    return;
  }

  const std::string header_block = raw.substr(0, header_end);
  std::istringstream hss(header_block);
  std::string method, target_path, http_ver;
  hss >> method >> target_path >> http_ver;
  std::string line;
  std::getline(hss, line);

  std::size_t content_length = 0;
  bool is_websocket = false;
  std::string ws_key;
  std::unordered_map<std::string, std::string> req_headers;

  while (std::getline(hss, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const auto colon = line.find(':');
    if (colon == std::string::npos) continue;
    std::string k = line.substr(0, colon);
    std::string v = line.substr(colon + 1);
    while (!v.empty() && v.front() == ' ') v.erase(v.begin());
    std::transform(k.begin(), k.end(), k.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    req_headers[k] = v;
    if (k == "content-length") {
      content_length = static_cast<std::size_t>(std::strtoull(v.c_str(), nullptr, 10));
    } else if (k == "upgrade") {
      std::string vl = v;
      std::transform(vl.begin(), vl.end(), vl.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
      });
      if (vl.find("websocket") != std::string::npos) is_websocket = true;
    } else if (k == "sec-websocket-key") {
      ws_key = v;
    }
  }

  // Handle RFC 6455 WebSocket upgrade (`GET /ws`)
  if (is_websocket && !ws_key.empty()) {
    const std::string magic = ws_key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    const std::string accept_b64 = base64_encode_20(sha1_digest(magic));
    const std::string hs =
        "HTTP/1.1 101 Switching Protocols\r\n"
        "Upgrade: websocket\r\n"
        "Connection: Upgrade\r\n"
        "Sec-WebSocket-Accept: " + accept_b64 + "\r\n\r\n";
    if (!send_all_bytes(client_fd, hs.data(), hs.size())) {
      net::close_socket(client_fd);
      return;
    }
    {
      std::lock_guard<std::mutex> lk(ws_mu_);
      ws_clients_.push_back(client_fd);
    }
    // Drain incoming client pings / close frames until socket closes
    std::uint8_t drain[512];
    while (running_.load()) {
      const net::SSize n = net::socket_recv(client_fd, drain, sizeof(drain));
      if (n <= 0) break;
      if ((drain[0] & 0x0Fu) == 0x08u) break;  // Close opcode
    }
    {
      std::lock_guard<std::mutex> lk(ws_mu_);
      ws_clients_.erase(
          std::remove(ws_clients_.begin(), ws_clients_.end(), client_fd), ws_clients_.end());
    }
    net::close_socket(client_fd);
    return;
  }

  // Read remaining HTTP request body up to Content-Length (capped at 16 MB)
  if (content_length > 16u * 1024u * 1024u) {
    net::close_socket(client_fd);
    return;
  }
  std::string body = raw.substr(header_end + 4u);
  while (body.size() < content_length) {
    const net::SSize n = net::socket_recv(client_fd, buf, sizeof(buf));
    if (n <= 0) break;
    body.append(buf, static_cast<std::size_t>(n));
  }
  if (body.size() > content_length) body.resize(content_length);

  const HttpResponse resp =
      handle_http_request(method, target_path, body, req_headers, is_loopback_peer);
  std::string status_text = "OK";
  if (resp.status_code == 400) status_text = "Bad Request";
  else if (resp.status_code == 403) status_text = "Forbidden";
  else if (resp.status_code == 404) status_text = "Not Found";
  else if (resp.status_code == 409) status_text = "Conflict";
  else if (resp.status_code >= 500) status_text = "Internal Server Error";

  std::ostringstream oss;
  oss << "HTTP/1.1 " << resp.status_code << " " << status_text << "\r\n"
      << "Content-Type: " << resp.content_type << "\r\n"
      << "Content-Length: " << resp.body.size() << "\r\n"
      << "Access-Control-Allow-Origin: *\r\n"
      << "Access-Control-Allow-Methods: GET, POST, PUT, PATCH, DELETE, OPTIONS\r\n"
      << "Access-Control-Allow-Headers: Content-Type, X-WorldLock-Shutdown-Token\r\n"
      << "Connection: close\r\n\r\n";
  const std::string hdr_out = oss.str();
  send_all_bytes(client_fd, hdr_out.data(), hdr_out.size());
  if (!resp.body.empty()) {
    send_all_bytes(client_fd, resp.body.data(), resp.body.size());
  }
  net::close_socket(client_fd);
}

void GroundstationDaemon::sim_and_telemetry_loop() {
  // Run simulation/timing tick at 120 Hz, broadcast UI telemetry snapshot at 20 Hz
  constexpr double kTickDtS = 1.0 / 120.0;
  int tick_idx = 0;
  auto next_wake = std::chrono::steady_clock::now();

  while (running_.load()) {
    next_wake += std::chrono::microseconds(8333);
    const std::uint64_t now_us = steady_now_us();

    (void)mast_bridge_.poll_and_dispatch(now_us, &comp_pool_);

    const std::string mode = store_.get_station_settings().backend_mode;
    if ((tick_idx % 6) == 0) {
      fleet_.tick(6.0 * kTickDtS, mode);
    }
    race_.tick(kTickDtS, now_us);

    if ((tick_idx % 6) == 0) {
      nlohmann::json fleet_arr = nlohmann::json::array();
      for (const auto& s : fleet_.snapshot_live_fleet()) {
        fleet_arr.push_back(FleetAndPilotManager::live_drone_to_json(s));
      }
      broadcast_ws_event("telemetry_tick", {
          {"fleet", std::move(fleet_arr)},
          {"race", race_.snapshot_live_race_state()},
          {"scan", ScanOrchestrator::status_to_json(scanner_.get_status())},
      });
    }
    ++tick_idx;
    std::this_thread::sleep_until(next_wake);
  }
}

}  // namespace ar_fpv::gsd
