#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "usv_fcu_bridge/ntrip_client.hpp"

namespace usv_fcu_bridge
{
namespace
{

std::vector<std::uint8_t> makeRtcm3Frame(std::uint16_t msg_type, std::size_t payload_len)
{
  std::vector<std::uint8_t> frame;
  frame.reserve(payload_len + 6);
  frame.push_back(0xD3);
  frame.push_back(static_cast<std::uint8_t>((payload_len >> 8) & 0x03U));
  frame.push_back(static_cast<std::uint8_t>(payload_len & 0xFFU));
  for (std::size_t i = 0; i < payload_len; ++i) {
    frame.push_back(static_cast<std::uint8_t>((i * 37U + 11U) & 0xFFU));
  }
  if (payload_len >= 2) {
    frame[3] = static_cast<std::uint8_t>((msg_type >> 4) & 0xFFU);
    frame[4] = static_cast<std::uint8_t>(((msg_type & 0x0FU) << 4) | (frame[4] & 0x0FU));
  }
  const std::uint32_t crc = computeRtcm24qCrc(frame.data(), frame.size());
  frame.push_back(static_cast<std::uint8_t>((crc >> 16) & 0xFFU));
  frame.push_back(static_cast<std::uint8_t>((crc >> 8) & 0xFFU));
  frame.push_back(static_cast<std::uint8_t>(crc & 0xFFU));
  return frame;
}

bool verifyNmeaChecksum(const std::string & sentence)
{
  if (sentence.size() < 6 || sentence.front() != '$') {
    return false;
  }
  const std::size_t star = sentence.find('*');
  if (star == std::string::npos || star + 5 != sentence.size() ||
    sentence[star + 3] != '\r' || sentence[star + 4] != '\n')
  {
    return false;
  }
  std::uint8_t x = 0;
  for (std::size_t i = 1; i < star; ++i) {
    x ^= static_cast<std::uint8_t>(sentence[i]);
  }
  const int expected = std::stoi(sentence.substr(star + 1, 2), nullptr, 16);
  return static_cast<int>(x) == expected;
}

TEST(NtripClientTest, ValidateConfigRejectsInvalidAndPlaceholders)
{
  NtripConfig cfg;
  EXPECT_FALSE(validateNtripConfig(cfg).empty());

  cfg.host = "caster.example.invalid";
  cfg.mountpoint = "RTCM32_GGB";
  EXPECT_FALSE(validateNtripConfig(cfg).empty());

  cfg.host = "127.0.0.1";
  cfg.mountpoint = "<NTRIP_MOUNTPOINT>";
  EXPECT_FALSE(validateNtripConfig(cfg).empty());

  cfg.mountpoint = "RTCM32_GGB";
  cfg.port = 0;
  EXPECT_FALSE(validateNtripConfig(cfg).empty());

  cfg.port = 8002;
  cfg.username = "user";
  cfg.password = "super_secret_pw\r\nInjected: yes";
  const std::string err = validateNtripConfig(cfg);
  EXPECT_FALSE(err.empty());
  EXPECT_EQ(err.find("super_secret_pw"), std::string::npos);

  cfg.password = "<NTRIP_PASSWORD>";
  EXPECT_FALSE(validateNtripConfig(cfg).empty());

  cfg.password = "real_pw";
  cfg.ntrip_version = 3;
  EXPECT_FALSE(validateNtripConfig(cfg).empty());

  cfg.ntrip_version = 2;
  EXPECT_TRUE(validateNtripConfig(cfg).empty());
}

TEST(NtripClientTest, Base64AndHttpRequestFormatting)
{
  EXPECT_EQ(encodeBase64(""), "");
  EXPECT_EQ(encodeBase64("f"), "Zg==");
  EXPECT_EQ(encodeBase64("fo"), "Zm8=");
  EXPECT_EQ(encodeBase64("foo"), "Zm9v");
  EXPECT_EQ(encodeBase64("user:pass"), "dXNlcjpwYXNz");

  NtripConfig cfg;
  cfg.host = "rtk.example.com";
  cfg.port = 8002;
  cfg.mountpoint = "/RTCM32_GGB";
  cfg.username = "user";
  cfg.password = "pass";
  cfg.ntrip_version = 2;

  const std::string gga = "$GPGGA,060000.00,3053.39474,N,12153.57674,E,1,12,0.8,2.500,M,10.000,M,,*4E\r\n";
  const std::string req_v2 = buildNtripRequest(cfg, gga);
  EXPECT_NE(req_v2.find("GET /RTCM32_GGB HTTP/1.1\r\n"), std::string::npos);
  EXPECT_NE(req_v2.find("Host: rtk.example.com:8002\r\n"), std::string::npos);
  EXPECT_NE(req_v2.find("Ntrip-Version: Ntrip/2.0\r\n"), std::string::npos);
  EXPECT_NE(req_v2.find("Authorization: Basic dXNlcjpwYXNz\r\n"), std::string::npos);
  EXPECT_NE(req_v2.find("Ntrip-GGA: $GPGGA,060000.00"), std::string::npos);
  EXPECT_EQ(req_v2.substr(req_v2.size() - 4), "\r\n\r\n");

  cfg.ntrip_version = 1;
  const std::string req_v1 = buildNtripRequest(cfg);
  EXPECT_NE(req_v1.find("GET /RTCM32_GGB HTTP/1.0\r\n"), std::string::npos);
  EXPECT_EQ(req_v1.find("Ntrip-Version:"), std::string::npos);
}

TEST(NtripClientTest, ParseNtripResponses)
{
  {
    const std::string raw = std::string("ICY 200 OK\r\n") + std::string("\xD3\x00\x02", 3);
    const auto res = parseNtripResponseHeader(raw);
    EXPECT_TRUE(res.complete);
    EXPECT_TRUE(res.accepted);
    EXPECT_FALSE(res.chunked);
    EXPECT_EQ(res.status_code, 200);
    EXPECT_EQ(res.body_offset, 12U);
  }
  {
    const std::string raw = "ICY 200 OK\r\n\r\n";
    const auto res = parseNtripResponseHeader(raw);
    EXPECT_TRUE(res.complete);
    EXPECT_TRUE(res.accepted);
    EXPECT_EQ(res.body_offset, raw.size());
  }
  {
    const std::string partial = "HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n";
    EXPECT_FALSE(parseNtripResponseHeader(partial).complete);

    const std::string full = partial + "Content-Type: gnss/data\r\n\r\n1A\r\n";
    const auto res = parseNtripResponseHeader(full);
    EXPECT_TRUE(res.complete);
    EXPECT_TRUE(res.accepted);
    EXPECT_TRUE(res.chunked);
    EXPECT_EQ(res.status_code, 200);
    EXPECT_EQ(full.substr(res.body_offset), "1A\r\n");
  }
  {
    const auto res = parseNtripResponseHeader("SOURCETABLE 200 OK\r\nContent-Type: text/plain\r\n\r\n");
    EXPECT_TRUE(res.complete);
    EXPECT_FALSE(res.accepted);
    EXPECT_NE(res.error.find("SOURCETABLE"), std::string::npos);
  }
  {
    const auto res = parseNtripResponseHeader("HTTP/1.1 401 Unauthorized\r\n\r\n");
    EXPECT_TRUE(res.complete);
    EXPECT_FALSE(res.accepted);
    EXPECT_EQ(res.status_code, 401);
  }
}

TEST(NtripClientTest, FormatGpggaAndFixQualityMapping)
{
  EXPECT_EQ(mavrosFixTypeToGgaQuality(0), 0);
  EXPECT_EQ(mavrosFixTypeToGgaQuality(1), 0);
  EXPECT_EQ(mavrosFixTypeToGgaQuality(2), 1);
  EXPECT_EQ(mavrosFixTypeToGgaQuality(3), 1);
  EXPECT_EQ(mavrosFixTypeToGgaQuality(4), 2);
  EXPECT_EQ(mavrosFixTypeToGgaQuality(5), 5);
  EXPECT_EQ(mavrosFixTypeToGgaQuality(6), 4);

  GnssFix invalid;
  EXPECT_TRUE(formatGpgga(invalid).empty());
  invalid.latitude_deg = 0.0;
  invalid.longitude_deg = 0.0;
  EXPECT_TRUE(formatGpgga(invalid).empty());

  GnssFix shanghai;
  shanghai.latitude_deg = 30.8899123;
  shanghai.longitude_deg = 121.8929456;
  shanghai.altitude_msl_m = 2.45;
  shanghai.geoid_separation_m = 11.2;
  shanghai.gga_quality = 4;
  shanghai.satellites = 18;
  shanghai.hdop = 0.7;
  shanghai.utc_seconds_of_day = 12 * 3600 + 34 * 60 + 56.78;

  const std::string gga = formatGpgga(shanghai);
  EXPECT_TRUE(verifyNmeaChecksum(gga)) << gga;
  EXPECT_NE(gga.find("$GPGGA,123456.78,3053.39474,N,12153.57674,E,4,18,0.7,2.450,M,11.200,M,,*"),
    std::string::npos) << gga;

  GnssFix southern;
  southern.latitude_deg = -33.99999999;  // Tests minute-rounding carry to 34 deg 00.00000 min.
  southern.longitude_deg = -151.25;
  southern.altitude_msl_m = 10.0;
  southern.geoid_separation_m = -5.5;
  southern.gga_quality = 1;
  southern.satellites = 9;
  southern.hdop = 1.2;
  southern.utc_seconds_of_day = 0.0;

  const std::string gga_sw = formatGpgga(southern);
  EXPECT_TRUE(verifyNmeaChecksum(gga_sw)) << gga_sw;
  EXPECT_NE(gga_sw.find(",3400.00000,S,15115.00000,W,1,09,1.2,"), std::string::npos) << gga_sw;
}

TEST(NtripClientTest, Rtcm3ParserResyncsAndSplitsForMavros)
{
  const auto frame_1005 = makeRtcm3Frame(1005, 19);
  const auto frame_1077 = makeRtcm3Frame(1077, 180);
  const auto frame_large = makeRtcm3Frame(1127, 900);  // 906 bytes > 720 Mavros limit.

  ASSERT_TRUE(verifyRtcm3Frame(frame_1005.data(), frame_1005.size()));
  ASSERT_TRUE(verifyRtcm3Frame(frame_1077.data(), frame_1077.size()));
  ASSERT_TRUE(verifyRtcm3Frame(frame_large.data(), frame_large.size()));

  // Build corrupted stream: noise + bad CRC frame embedding frame_1005 + frame_1077 + frame_large.
  std::vector<std::uint8_t> stream = {0x00, 0xFF, 'O', 'K'};
  // Fake header with wrong CRC; inside its body we place a valid frame_1005.
  stream.push_back(0xD3);
  stream.push_back(0x00);
  stream.push_back(0x04);
  stream.insert(stream.end(), frame_1005.begin(), frame_1005.end());
  stream.insert(stream.end(), frame_1077.begin(), frame_1077.end());
  stream.insert(stream.end(), frame_large.begin(), frame_large.end());

  Rtcm3Parser parser;
  std::vector<Rtcm3Frame> parsed;
  // Feed in tiny 7-byte TCP chunks to verify arbitrary fragmentation handling.
  for (std::size_t off = 0; off < stream.size(); off += 7) {
    const std::size_t count = std::min<std::size_t>(7, stream.size() - off);
    auto batch = parser.feed(stream.data() + off, count);
    parsed.insert(parsed.end(), batch.begin(), batch.end());
  }

  ASSERT_EQ(parsed.size(), 3U);
  EXPECT_EQ(parsed[0].message_type, 1005U);
  EXPECT_EQ(parsed[0].bytes, frame_1005);
  EXPECT_EQ(parsed[1].message_type, 1077U);
  EXPECT_EQ(parsed[1].bytes, frame_1077);
  EXPECT_EQ(parsed[2].message_type, 1127U);
  EXPECT_EQ(parsed[2].bytes, frame_large);
  EXPECT_GE(parser.badCrcCount(), 1U);
  EXPECT_EQ(parser.validFrames(), 3U);

  const auto small_chunks = splitRtcmForMavros(frame_1077);
  ASSERT_EQ(small_chunks.size(), 1U);
  EXPECT_EQ(small_chunks[0], frame_1077);

  const auto large_chunks = splitRtcmForMavros(frame_large);
  ASSERT_EQ(large_chunks.size(), 2U);
  EXPECT_EQ(large_chunks[0].size(), kMavrosMaxRtcmBytes);
  EXPECT_EQ(large_chunks[1].size(), frame_large.size() - kMavrosMaxRtcmBytes);
  std::vector<std::uint8_t> reassembled;
  for (const auto & c : large_chunks) {
    EXPECT_LE(c.size(), kMavrosMaxRtcmBytes);
    reassembled.insert(reassembled.end(), c.begin(), c.end());
  }
  EXPECT_EQ(reassembled, frame_large);
}

TEST(NtripClientTest, HttpChunkedDecoderDecodesSplitChunks)
{
  const auto frame = makeRtcm3Frame(1087, 48);
  const std::size_t split = 20;
  std::string body;
  {
    char hdr[32];
    std::snprintf(hdr, sizeof(hdr), "%zx;ext=1\r\n", split);
    body += hdr;
    body.append(reinterpret_cast<const char *>(frame.data()), split);
    body += "\r\n";
    std::snprintf(hdr, sizeof(hdr), "%zX\r\n", frame.size() - split);
    body += hdr;
    body.append(reinterpret_cast<const char *>(frame.data() + split), frame.size() - split);
    body += "\r\n0\r\nX-Trailer: done\r\n\r\n";
  }

  HttpChunkedDecoder decoder;
  Rtcm3Parser parser;
  std::vector<Rtcm3Frame> frames;
  bool eof = false;
  std::string err;
  for (std::size_t i = 0; i < body.size(); i += 5) {
    const std::size_t n = std::min<std::size_t>(5, body.size() - i);
    std::vector<std::uint8_t> out;
    ASSERT_TRUE(decoder.decode(
      reinterpret_cast<const std::uint8_t *>(body.data() + i), n, out, eof, err)) << err;
    auto batch = parser.feed(out.data(), out.size());
    frames.insert(frames.end(), batch.begin(), batch.end());
  }
  EXPECT_TRUE(eof);
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_EQ(frames[0].message_type, 1087U);
  EXPECT_EQ(frames[0].bytes, frame);
}

TEST(NtripClientTest, EffectiveRtcmTimeoutRelaxedBeforeGnssFix)
{
  EXPECT_DOUBLE_EQ(effectiveRtcmTimeoutS(15.0, 120.0, true), 120.0);
  EXPECT_DOUBLE_EQ(effectiveRtcmTimeoutS(15.0, 120.0, false), 15.0);
  // Never shrinks below rtcm_timeout_s even if misconfigured.
  EXPECT_DOUBLE_EQ(effectiveRtcmTimeoutS(15.0, 5.0, true), 15.0);
  EXPECT_DOUBLE_EQ(
    effectiveRtcmTimeoutS(15.0, std::numeric_limits<double>::quiet_NaN(), true), 15.0);
}

}  // namespace
}  // namespace usv_fcu_bridge
