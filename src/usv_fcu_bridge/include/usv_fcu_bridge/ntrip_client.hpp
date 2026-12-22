#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace usv_fcu_bridge
{

constexpr std::size_t kMavrosMaxRtcmBytes = 720;  // MAVLink GPS_RTCM_DATA: 4 * 180 bytes.
constexpr std::size_t kRtcm3MinFrameBytes = 6;    // 3 header + 0 payload + 3 CRC24Q.
constexpr std::size_t kRtcm3MaxFrameBytes = 1029;  // 3 header + 1023 payload + 3 CRC24Q.

struct NtripConfig
{
  std::string host;
  int port{2101};
  std::string mountpoint;
  std::string username;
  std::string password;
  int ntrip_version{2};
  std::string user_agent{"NTRIP usv_fcu_bridge/1.0"};
};

struct GnssFix
{
  double latitude_deg{std::numeric_limits<double>::quiet_NaN()};
  double longitude_deg{std::numeric_limits<double>::quiet_NaN()};
  double altitude_msl_m{0.0};
  double geoid_separation_m{0.0};
  int gga_quality{1};
  int satellites{12};
  double hdop{1.0};
  double utc_seconds_of_day{std::numeric_limits<double>::quiet_NaN()};
};

struct Rtcm3Frame
{
  std::vector<std::uint8_t> bytes;
  std::uint16_t message_type{0};
};

struct NtripResponse
{
  bool complete{false};
  bool accepted{false};
  bool chunked{false};
  int status_code{0};
  std::string status_line;
  std::string error;
  std::size_t body_offset{0};
};

// Returns an empty string on valid config, or a sanitized error description (never containing secrets).
std::string validateNtripConfig(const NtripConfig & config);

std::string encodeBase64(const std::string & input);

std::string buildNtripRequest(
  const NtripConfig & config, const std::string & initial_gga = "");

// Parses HTTP/1.x or ICY response headers. Inspects raw buffer up to header terminator.
NtripResponse parseNtripResponseHeader(const std::string & buffer);

// Maps MAVLink GPS_FIX_TYPE (0..8) to standard NMEA GGA fix quality (0..5).
int mavrosFixTypeToGgaQuality(std::uint8_t mavros_fix_type);

// Formats a valid NMEA-0183 $GPGGA sentence terminated with CRLF, or empty string if fix is invalid.
std::string formatGpgga(const GnssFix & fix);

std::uint32_t computeRtcm24qCrc(const std::uint8_t * data, std::size_t length);

bool verifyRtcm3Frame(const std::uint8_t * data, std::size_t length);

// Splits a validated RTCM3 frame into MAVROS-safe chunks (each <= max_chunk_bytes <= 720).
std::vector<std::vector<std::uint8_t>> splitRtcmForMavros(
  const std::vector<std::uint8_t> & frame,
  std::size_t max_chunk_bytes = kMavrosMaxRtcmBytes);

// Returns the active RTCM idle timeout: relaxes to no_fix_rtcm_timeout_s while
// waiting for the first valid GNSS GGA before any RTCM3 frames arrive.
double effectiveRtcmTimeoutS(
  double rtcm_timeout_s, double no_fix_rtcm_timeout_s, bool waiting_for_gnss_gga);

class HttpChunkedDecoder
{
public:
  void reset();
  // Decodes incremental HTTP/1.1 chunked body bytes into `out`.
  // Returns false on malformed framing or clean EOF (0-length chunk completed).
  bool decode(
    const std::uint8_t * data, std::size_t length,
    std::vector<std::uint8_t> & out, bool & eof, std::string & error);

private:
  enum class State
  {
    SizeLine,
    ChunkData,
    ChunkCr,
    ChunkLf,
    Trailers,
    Done
  };

  State state_{State::SizeLine};
  std::string line_;
  std::size_t remaining_{0};
};

class Rtcm3Parser
{
public:
  void reset();
  std::vector<Rtcm3Frame> feed(const std::uint8_t * data, std::size_t length);

  std::uint64_t validFrames() const {return valid_frames_;}
  std::uint64_t discardedBytes() const {return discarded_bytes_;}
  std::uint64_t badCrcCount() const {return bad_crc_count_;}

private:
  std::vector<std::uint8_t> buffer_;
  std::uint64_t valid_frames_{0};
  std::uint64_t discarded_bytes_{0};
  std::uint64_t bad_crc_count_{0};
};

}  // namespace usv_fcu_bridge
