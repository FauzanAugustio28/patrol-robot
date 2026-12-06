// Copyright 2026 Patrol Robot Workspace
// Unit tests for lightweight NMEA-0183 + UBX (NAV-PVT) GPS stream parser.

#include <gtest/gtest.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "patrol_bridge/gps_parser.hpp"

namespace
{

using patrol_bridge::GpsFilterConfig;
using patrol_bridge::GpsParsedFix;
using patrol_bridge::GpsProtocol;
using patrol_bridge::GpsStreamParser;

std::string makeNmea(const std::string & body)
{
  uint8_t ck = 0;
  for (char c : body) {
    ck ^= static_cast<uint8_t>(c);
  }
  char suffix[8];
  std::snprintf(suffix, sizeof(suffix), "*%02X\r\n", ck);
  return "$" + body + suffix;
}

std::vector<uint8_t> makeUbxNavPvt(
  uint8_t fix_type, uint8_t flags, uint8_t num_sv,
  double lat_deg, double lon_deg, double alt_m,
  double h_acc_m, double v_acc_m, double pdop, bool corrupt_ck = false)
{
  std::vector<uint8_t> frame(6 + 92 + 2, 0);
  frame[0] = 0xB5;
  frame[1] = 0x62;
  frame[2] = 0x01;  // NAV
  frame[3] = 0x07;  // PVT
  frame[4] = 92;
  frame[5] = 0;

  uint8_t * p = frame.data() + 6;
  p[20] = fix_type;
  p[21] = flags;
  p[23] = num_sv;

  auto putI32 = [](uint8_t * dst, int32_t v) {
      const uint32_t u = static_cast<uint32_t>(v);
      dst[0] = static_cast<uint8_t>(u & 0xFFU);
      dst[1] = static_cast<uint8_t>((u >> 8) & 0xFFU);
      dst[2] = static_cast<uint8_t>((u >> 16) & 0xFFU);
      dst[3] = static_cast<uint8_t>((u >> 24) & 0xFFU);
    };
  auto putU16 = [](uint8_t * dst, uint16_t u) {
      dst[0] = static_cast<uint8_t>(u & 0xFFU);
      dst[1] = static_cast<uint8_t>((u >> 8) & 0xFFU);
    };

  putI32(p + 24, static_cast<int32_t>(lon_deg * 1e7));
  putI32(p + 28, static_cast<int32_t>(lat_deg * 1e7));
  putI32(p + 36, static_cast<int32_t>(alt_m * 1e3));
  putI32(p + 40, static_cast<int32_t>(h_acc_m * 1e3));
  putI32(p + 44, static_cast<int32_t>(v_acc_m * 1e3));
  putU16(p + 76, static_cast<uint16_t>(pdop * 100.0));

  uint8_t ck_a = 0, ck_b = 0;
  for (size_t i = 2; i < 6 + 92; ++i) {
    ck_a = static_cast<uint8_t>(ck_a + frame[i]);
    ck_b = static_cast<uint8_t>(ck_b + ck_a);
  }
  frame[6 + 92] = ck_a;
  frame[6 + 93] = corrupt_ck ? static_cast<uint8_t>(ck_b ^ 0xFFU) : ck_b;
  return frame;
}

TEST(GpsParserTest, ParsesValidNmeaGgaSouthEast)
{
  GpsStreamParser parser;
  std::vector<GpsParsedFix> fixes;
  // 06 deg 12.0000' S = -6.2000 deg, 106 deg 48.0000' E = +106.8000 deg
  const std::string s = makeNmea(
    "GNGGA,053012.00,0612.0000,S,10648.0000,E,1,09,1.25,24.5,M,15.0,M,,");
  parser.feed(
    reinterpret_cast<const uint8_t *>(s.data()), s.size(),
    [&](const GpsParsedFix & f) {fixes.push_back(f);});

  ASSERT_EQ(fixes.size(), 1U);
  EXPECT_EQ(fixes[0].protocol, GpsProtocol::NMEA);
  EXPECT_NEAR(fixes[0].lat_deg, -6.2, 1e-6);
  EXPECT_NEAR(fixes[0].lon_deg, 106.8, 1e-6);
  EXPECT_NEAR(fixes[0].alt_m, 24.5, 1e-3);
  EXPECT_NEAR(fixes[0].hdop, 1.25, 1e-3);
  EXPECT_EQ(fixes[0].fix_quality, 1);
  EXPECT_EQ(fixes[0].satellites, 9);
}

TEST(GpsParserTest, RejectsBadChecksumTruncatedAndInvalidQualityNmea)
{
  GpsStreamParser parser;
  std::vector<GpsParsedFix> fixes;
  auto feedStr = [&](const std::string & str) {
      parser.feed(
        reinterpret_cast<const uint8_t *>(str.data()), str.size(),
        [&](const GpsParsedFix & f) {fixes.push_back(f);});
    };

  // 1) Wrong checksum
  feedStr("$GNGGA,053012.00,0612.0000,S,10648.0000,E,1,09,1.25,24.5,M,,M,,*00\r\n");
  EXPECT_EQ(fixes.size(), 0U);
  EXPECT_EQ(parser.stats().rejected_checksum, 1U);

  // 2) Truncated sentence (interrupted by next '$') + valid sentence after it
  const std::string valid = makeNmea(
    "GPGGA,053013.00,0612.0000,S,10648.0000,E,1,08,1.10,12.0,M,,M,,");
  feedStr("$GNGGA,053012.00,0612.000" + valid);
  ASSERT_EQ(fixes.size(), 1U);
  EXPECT_EQ(parser.stats().rejected_truncated, 1U);

  // 3) Invalid fix_quality == 0
  feedStr(makeNmea("GNGGA,053014.00,0612.0000,S,10648.0000,E,0,08,1.20,12.0,M,,M,,"));
  EXPECT_EQ(fixes.size(), 1U);

  // 4) Low satellite count (5 < 6)
  feedStr(makeNmea("GNGGA,053015.00,0612.0000,S,10648.0000,E,1,05,1.20,12.0,M,,M,,"));
  EXPECT_EQ(fixes.size(), 1U);

  // 5) High HDOP (6.8 > 5.0)
  feedStr(makeNmea("GNGGA,053016.00,0612.0000,S,10648.0000,E,1,09,6.80,12.0,M,,M,,"));
  EXPECT_EQ(fixes.size(), 1U);

  // 6) Null Island (0, 0)
  feedStr(makeNmea("GNGGA,053017.00,0000.0000,N,00000.0000,E,1,09,1.10,12.0,M,,M,,"));
  EXPECT_EQ(fixes.size(), 1U);
  EXPECT_EQ(parser.stats().rejected_quality, 4U);
}

TEST(GpsParserTest, ParsesValidUbxNavPvtAndRejectsBadChecksumOrWeakFix)
{
  GpsStreamParser parser;
  std::vector<GpsParsedFix> fixes;
  auto feedVec = [&](const std::vector<uint8_t> & buf) {
      parser.feed(buf.data(), buf.size(), [&](const GpsParsedFix & f) {fixes.push_back(f);});
    };

  // Corrupted UBX checksum
  feedVec(makeUbxNavPvt(3, 0x01, 10, -6.2, 106.8, 30.0, 2.2, 3.5, 1.4, true));
  EXPECT_EQ(fixes.size(), 0U);
  EXPECT_EQ(parser.stats().rejected_checksum, 1U);

  // Weak satellite count (< 6)
  feedVec(makeUbxNavPvt(3, 0x01, 4, -6.2, 106.8, 30.0, 2.2, 3.5, 1.4));
  EXPECT_EQ(fixes.size(), 0U);

  // Invalid fixType == 0
  feedVec(makeUbxNavPvt(0, 0x00, 10, -6.2, 106.8, 30.0, 2.2, 3.5, 1.4));
  EXPECT_EQ(fixes.size(), 0U);
  EXPECT_EQ(parser.stats().rejected_quality, 2U);

  // Valid UBX-NAV-PVT fed byte-by-byte with garbage prefix
  std::vector<uint8_t> stream = {0xFF, 0x00, 0xAA};
  auto good = makeUbxNavPvt(3, 0x01, 11, -6.2012345, 106.8054321, 18.75, 2.4, 4.1, 1.35);
  stream.insert(stream.end(), good.begin(), good.end());
  for (uint8_t b : stream) {
    parser.feed(&b, 1, [&](const GpsParsedFix & f) {fixes.push_back(f);});
  }

  ASSERT_EQ(fixes.size(), 1U);
  EXPECT_EQ(fixes[0].protocol, GpsProtocol::UBX);
  EXPECT_NEAR(fixes[0].lat_deg, -6.2012345, 1e-6);
  EXPECT_NEAR(fixes[0].lon_deg, 106.8054321, 1e-6);
  EXPECT_NEAR(fixes[0].alt_m, 18.75, 1e-3);
  EXPECT_NEAR(fixes[0].h_acc_m, 2.4, 1e-3);
  EXPECT_NEAR(fixes[0].hdop, 1.35, 1e-2);
  EXPECT_EQ(fixes[0].satellites, 11);
}

TEST(GpsParserTest, HandlesMixedFragmentedNmeaAndUbxStream)
{
  GpsFilterConfig cfg;
  cfg.min_satellites = 7;
  GpsStreamParser parser(cfg);
  std::vector<GpsParsedFix> fixes;

  std::vector<uint8_t> mixed;
  const std::string gga = makeNmea(
    "GNGGA,053020.00,0612.0000,S,10648.0000,E,1,08,1.50,15.0,M,,M,,");
  mixed.insert(mixed.end(), gga.begin(), gga.end());
  auto ubx = makeUbxNavPvt(3, 0x01, 9, -6.21, 106.81, 16.0, 2.0, 3.0, 1.2);
  mixed.insert(mixed.end(), ubx.begin(), ubx.end());

  // Feed in 7-byte chunks to verify streaming reassembly across arbitrary boundaries.
  for (size_t i = 0; i < mixed.size(); i += 7) {
    const size_t chunk = std::min<size_t>(7, mixed.size() - i);
    parser.feed(mixed.data() + i, chunk, [&](const GpsParsedFix & f) {fixes.push_back(f);});
  }

  ASSERT_EQ(fixes.size(), 2U);
  EXPECT_EQ(fixes[0].protocol, GpsProtocol::NMEA);
  EXPECT_EQ(fixes[1].protocol, GpsProtocol::UBX);
}

}  // namespace
