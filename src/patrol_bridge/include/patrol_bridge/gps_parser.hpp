// Copyright 2026 Patrol Robot Workspace
// Lightweight pure C++17 NMEA-0183 (GGA/RMC/GSA) + u-blox UBX (NAV-PVT) stream parser.
#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

namespace patrol_bridge
{

enum class GpsProtocol : uint8_t { NONE = 0, NMEA, UBX };

struct GpsFilterConfig
{
  int min_fix_quality = 1;  // NMEA GGA fix quality >= 1 (or UBX 2D/3D fix + gnssFixOK)
  int min_satellites = 6;   // minimum satellites to reject weak non-RTK fixes
  double max_hdop = 5.0;    // maximum acceptable HDOP

  bool isValid() const noexcept
  {
    return min_fix_quality >= 1 && min_satellites >= 0 &&
           std::isfinite(max_hdop) && max_hdop > 0.0;
  }
};

struct GpsParsedFix
{
  GpsProtocol protocol = GpsProtocol::NONE;
  double lat_deg = 0.0;
  double lon_deg = 0.0;
  double alt_m = 0.0;
  double hdop = -1.0;
  double h_acc_m = -1.0;  // UBX horizontal 1-sigma estimate (m), <0 if unavailable
  double v_acc_m = -1.0;  // UBX vertical 1-sigma estimate (m), <0 if unavailable
  int fix_quality = 0;    // 0=invalid, 1=GPS, 2=DGPS, 4=RTK, 5=Float
  int satellites = 0;
};

struct GpsParserStats
{
  uint64_t valid_fixes = 0;
  uint64_t rejected_checksum = 0;
  uint64_t rejected_truncated = 0;
  uint64_t rejected_quality = 0;
};

namespace gps_detail
{

constexpr size_t kMaxNmeaLen = 128;
constexpr size_t kMaxUbxPayloadLen = 256;
constexpr uint8_t kUbxSync1 = 0xB5;
constexpr uint8_t kUbxSync2 = 0x62;
constexpr uint8_t kUbxClassNav = 0x01;
constexpr uint8_t kUbxIdNavPvt = 0x07;
constexpr uint16_t kUbxNavPvtLen = 92;

inline int hexNibble(char c) noexcept
{
  if (c >= '0' && c <= '9') {return c - '0';}
  if (c >= 'A' && c <= 'F') {return 10 + (c - 'A');}
  if (c >= 'a' && c <= 'f') {return 10 + (c - 'a');}
  return -1;
}

inline bool parseDoubleField(std::string_view sv, double & out) noexcept
{
  if (sv.empty() || sv.size() >= 32) {return false;}
  char buf[32];
  std::memcpy(buf, sv.data(), sv.size());
  buf[sv.size()] = '\0';
  char * end = nullptr;
  const double v = std::strtod(buf, &end);
  if (end == buf || *end != '\0' || !std::isfinite(v)) {return false;}
  out = v;
  return true;
}

inline bool parseIntField(std::string_view sv, int & out) noexcept
{
  if (sv.empty() || sv.size() >= 16) {return false;}
  char buf[16];
  std::memcpy(buf, sv.data(), sv.size());
  buf[sv.size()] = '\0';
  char * end = nullptr;
  const long v = std::strtol(buf, &end, 10);
  if (end == buf || *end != '\0') {return false;}
  out = static_cast<int>(v);
  return true;
}

inline bool parseNmeaCoord(
  std::string_view val, std::string_view hemi, bool is_lon, double & out_deg) noexcept
{
  double raw = 0.0;
  if (!parseDoubleField(val, raw) || raw < 0.0 || hemi.size() != 1) {return false;}
  const double deg_part = std::floor(raw / 100.0);
  const double min_part = raw - deg_part * 100.0;
  if (min_part < 0.0 || min_part >= 60.0) {return false;}
  double deg = deg_part + (min_part / 60.0);
  const char h = static_cast<char>(std::toupper(static_cast<unsigned char>(hemi[0])));
  if (is_lon) {
    if (h == 'W') {deg = -deg;} else if (h != 'E') {return false;}
    if (deg < -180.0 || deg > 180.0) {return false;}
  } else {
    if (h == 'S') {deg = -deg;} else if (h != 'N') {return false;}
    if (deg < -90.0 || deg > 90.0) {return false;}
  }
  out_deg = deg;
  return true;
}

inline bool isValidNonNullLatLon(double lat, double lon) noexcept
{
  constexpr double kNullEps = 1e-6;
  return std::isfinite(lat) && std::isfinite(lon) &&
         lat >= -90.0 && lat <= 90.0 && lon >= -180.0 && lon <= 180.0 &&
         !(std::abs(lat) < kNullEps && std::abs(lon) < kNullEps);
}

inline uint16_t readU16Le(const uint8_t * p) noexcept
{
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t readU32Le(const uint8_t * p) noexcept
{
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

inline int32_t readI32Le(const uint8_t * p) noexcept
{
  return static_cast<int32_t>(readU32Le(p));
}

inline void splitCsv(std::string_view s, std::vector<std::string_view> & fields)
{
  fields.clear();
  size_t pos = 0;
  while (pos <= s.size()) {
    const size_t next = s.find(',', pos);
    if (next == std::string_view::npos) {
      fields.push_back(s.substr(pos));
      break;
    }
    fields.push_back(s.substr(pos, next - pos));
    pos = next + 1;
  }
}

}  // namespace gps_detail

class GpsStreamParser
{
public:
  explicit GpsStreamParser(const GpsFilterConfig & cfg = GpsFilterConfig{})
  : cfg_(cfg)
  {
    nmea_buf_.reserve(gps_detail::kMaxNmeaLen);
    ubx_payload_.reserve(gps_detail::kMaxUbxPayloadLen);
    fields_.reserve(20);
  }

  template<typename Callback>
  void feed(const uint8_t * data, size_t len, Callback && on_fix)
  {
    for (size_t i = 0; i < len; ++i) {
      feedByte(data[i], on_fix);
    }
  }

  const GpsParserStats & stats() const noexcept {return stats_;}

private:
  enum class State : uint8_t
  {
    IDLE = 0,
    NMEA_BODY,
    UBX_SYNC2,
    UBX_CLASS,
    UBX_ID,
    UBX_LEN1,
    UBX_LEN2,
    UBX_PAYLOAD,
    UBX_CK_A,
    UBX_CK_B
  };

  template<typename Callback>
  void feedByte(uint8_t b, Callback && on_fix)
  {
    switch (state_) {
      case State::IDLE:
        if (b == '$') {
          nmea_buf_.clear();
          state_ = State::NMEA_BODY;
        } else if (b == gps_detail::kUbxSync1) {
          state_ = State::UBX_SYNC2;
        }
        break;

      case State::NMEA_BODY:
        if (b == '\n' || b == '\r') {
          if (!nmea_buf_.empty()) {
            processNmeaSentence(nmea_buf_, on_fix);
          }
          nmea_buf_.clear();
          state_ = State::IDLE;
        } else if (b == '$') {
          // New sentence started before CRLF -> previous sentence was truncated.
          ++stats_.rejected_truncated;
          nmea_buf_.clear();
        } else if (b == gps_detail::kUbxSync1) {
          ++stats_.rejected_truncated;
          nmea_buf_.clear();
          state_ = State::UBX_SYNC2;
        } else if (nmea_buf_.size() >= gps_detail::kMaxNmeaLen) {
          ++stats_.rejected_truncated;
          nmea_buf_.clear();
          state_ = State::IDLE;
        } else {
          nmea_buf_.push_back(static_cast<char>(b));
        }
        break;

      case State::UBX_SYNC2:
        if (b == gps_detail::kUbxSync2) {
          ubx_ck_a_ = 0;
          ubx_ck_b_ = 0;
          state_ = State::UBX_CLASS;
        } else {
          state_ = State::IDLE;
          if (b == '$' || b == gps_detail::kUbxSync1) {feedByte(b, on_fix);}
        }
        break;

      case State::UBX_CLASS:
        ubx_cls_ = b;
        accUbxCk(b);
        state_ = State::UBX_ID;
        break;

      case State::UBX_ID:
        ubx_id_ = b;
        accUbxCk(b);
        state_ = State::UBX_LEN1;
        break;

      case State::UBX_LEN1:
        ubx_len_ = b;
        accUbxCk(b);
        state_ = State::UBX_LEN2;
        break;

      case State::UBX_LEN2:
        ubx_len_ |= static_cast<uint16_t>(b) << 8;
        accUbxCk(b);
        if (ubx_len_ > gps_detail::kMaxUbxPayloadLen) {
          ++stats_.rejected_truncated;
          state_ = State::IDLE;
        } else {
          ubx_payload_.clear();
          state_ = (ubx_len_ == 0) ? State::UBX_CK_A : State::UBX_PAYLOAD;
        }
        break;

      case State::UBX_PAYLOAD:
        ubx_payload_.push_back(b);
        accUbxCk(b);
        if (ubx_payload_.size() >= ubx_len_) {
          state_ = State::UBX_CK_A;
        }
        break;

      case State::UBX_CK_A:
        ubx_rx_ck_a_ = b;
        state_ = State::UBX_CK_B;
        break;

      case State::UBX_CK_B:
        state_ = State::IDLE;
        if (ubx_rx_ck_a_ == ubx_ck_a_ && b == ubx_ck_b_) {
          processUbxMessage(on_fix);
        } else {
          ++stats_.rejected_checksum;
        }
        break;
    }
  }

  void accUbxCk(uint8_t b) noexcept
  {
    ubx_ck_a_ = static_cast<uint8_t>(ubx_ck_a_ + b);
    ubx_ck_b_ = static_cast<uint8_t>(ubx_ck_b_ + ubx_ck_a_);
  }

  template<typename Callback>
  void emitIfQualified(const GpsParsedFix & fix, Callback && on_fix)
  {
    const bool ok =
      gps_detail::isValidNonNullLatLon(fix.lat_deg, fix.lon_deg) &&
      fix.fix_quality >= cfg_.min_fix_quality &&
      fix.satellites >= cfg_.min_satellites &&
      std::isfinite(fix.hdop) && fix.hdop > 0.0 && fix.hdop <= cfg_.max_hdop;
    if (!ok) {
      ++stats_.rejected_quality;
      return;
    }
    ++stats_.valid_fixes;
    on_fix(fix);
  }

  template<typename Callback>
  void processNmeaSentence(std::string_view raw, Callback && on_fix)
  {
    const size_t star = raw.find('*');
    if (star == std::string_view::npos || star + 3 != raw.size()) {
      ++stats_.rejected_truncated;
      return;
    }
    const int hi = gps_detail::hexNibble(raw[star + 1]);
    const int lo = gps_detail::hexNibble(raw[star + 2]);
    if (hi < 0 || lo < 0) {
      ++stats_.rejected_checksum;
      return;
    }
    const uint8_t expected_ck = static_cast<uint8_t>((hi << 4) | lo);
    uint8_t calc_ck = 0;
    for (size_t i = 0; i < star; ++i) {
      calc_ck ^= static_cast<uint8_t>(raw[i]);
    }
    if (calc_ck != expected_ck) {
      ++stats_.rejected_checksum;
      return;
    }

    const std::string_view body = raw.substr(0, star);
    gps_detail::splitCsv(body, fields_);
    if (fields_.empty() || fields_[0].size() < 5) {
      ++stats_.rejected_truncated;
      return;
    }

    const std::string_view type = fields_[0].substr(fields_[0].size() - 3);
    if (type == "GSA") {
      if (fields_.size() >= 17) {
        double gsa_hdop = 0.0;
        if (gps_detail::parseDoubleField(fields_[16], gsa_hdop) && gsa_hdop > 0.0) {
          last_gsa_hdop_ = gsa_hdop;
        }
      }
      return;
    }

    if (type != "GGA") {
      return;
    }
    if (fields_.size() < 10) {
      ++stats_.rejected_truncated;
      return;
    }

    int quality = 0;
    int sats = 0;
    if (!gps_detail::parseIntField(fields_[6], quality)) {
      ++stats_.rejected_truncated;
      return;
    }
    gps_detail::parseIntField(fields_[7], sats);

    double lat = 0.0, lon = 0.0, hdop = last_gsa_hdop_, alt = 0.0;
    const bool has_lat = gps_detail::parseNmeaCoord(fields_[2], fields_[3], false, lat);
    const bool has_lon = gps_detail::parseNmeaCoord(fields_[4], fields_[5], true, lon);
    double gga_hdop = 0.0;
    if (gps_detail::parseDoubleField(fields_[8], gga_hdop) && gga_hdop > 0.0) {
      hdop = gga_hdop;
    }
    gps_detail::parseDoubleField(fields_[9], alt);

    if (quality < cfg_.min_fix_quality || !has_lat || !has_lon) {
      ++stats_.rejected_quality;
      return;
    }

    GpsParsedFix fix;
    fix.protocol = GpsProtocol::NMEA;
    fix.lat_deg = lat;
    fix.lon_deg = lon;
    fix.alt_m = std::isfinite(alt) ? alt : 0.0;
    fix.hdop = hdop;
    fix.fix_quality = quality;
    fix.satellites = sats;
    emitIfQualified(fix, on_fix);
  }

  template<typename Callback>
  void processUbxMessage(Callback && on_fix)
  {
    if (ubx_cls_ != gps_detail::kUbxClassNav || ubx_id_ != gps_detail::kUbxIdNavPvt) {
      return;
    }
    if (ubx_payload_.size() != gps_detail::kUbxNavPvtLen) {
      ++stats_.rejected_truncated;
      return;
    }
    const uint8_t * p = ubx_payload_.data();
    const uint8_t fix_type = p[20];
    const uint8_t flags = p[21];
    const bool gnss_fix_ok = (flags & 0x01U) != 0U;
    const int num_sv = static_cast<int>(p[23]);

    const double lon_deg = static_cast<double>(gps_detail::readI32Le(p + 24)) * 1e-7;
    const double lat_deg = static_cast<double>(gps_detail::readI32Le(p + 28)) * 1e-7;
    const double alt_m = static_cast<double>(gps_detail::readI32Le(p + 36)) * 1e-3;  // hMSL
    const double h_acc_m = static_cast<double>(gps_detail::readU32Le(p + 40)) * 1e-3;
    const double v_acc_m = static_cast<double>(gps_detail::readU32Le(p + 44)) * 1e-3;
    const double pdop = static_cast<double>(gps_detail::readU16Le(p + 76)) * 0.01;

    // Map UBX fixType (2=2D, 3=3D) + gnssFixOK to NMEA-compatible fix_quality (0=invalid, 1=GPS).
    const int quality = (gnss_fix_ok && (fix_type == 2 || fix_type == 3)) ? 1 : 0;

    GpsParsedFix fix;
    fix.protocol = GpsProtocol::UBX;
    fix.lat_deg = lat_deg;
    fix.lon_deg = lon_deg;
    fix.alt_m = alt_m;
    fix.h_acc_m = h_acc_m;
    fix.v_acc_m = v_acc_m;
    fix.hdop = (pdop > 0.0) ? pdop : -1.0;
    fix.fix_quality = quality;
    fix.satellites = num_sv;
    emitIfQualified(fix, on_fix);
  }

  GpsFilterConfig cfg_;
  State state_ = State::IDLE;
  std::string nmea_buf_;
  std::vector<std::string_view> fields_;
  double last_gsa_hdop_ = -1.0;

  uint8_t ubx_cls_ = 0, ubx_id_ = 0;
  uint16_t ubx_len_ = 0;
  uint8_t ubx_ck_a_ = 0, ubx_ck_b_ = 0, ubx_rx_ck_a_ = 0;
  std::vector<uint8_t> ubx_payload_;

  GpsParserStats stats_{};
};

}  // namespace patrol_bridge
