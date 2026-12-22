#include "usv_fcu_bridge/ntrip_client.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <iomanip>
#include <sstream>

namespace usv_fcu_bridge
{
namespace
{

bool hasControlOrSpace(const std::string & value)
{
  return std::any_of(value.begin(), value.end(), [](unsigned char ch) {
    return ch <= 0x20 || ch == 0x7f;
  });
}

bool hasCrLf(const std::string & value)
{
  return value.find('\r') != std::string::npos || value.find('\n') != std::string::npos;
}

bool isPlaceholder(const std::string & value)
{
  if (value.size() >= 2 && value.front() == '<' && value.back() == '>') {
    return true;
  }
  std::string lower;
  lower.reserve(value.size());
  for (unsigned char ch : value) {
    lower.push_back(static_cast<char>(std::tolower(ch)));
  }
  return lower == "caster.example.invalid" || lower.find(".invalid") != std::string::npos;
}

std::string stripLeadingSlashes(std::string value)
{
  while (!value.empty() && value.front() == '/') {
    value.erase(value.begin());
  }
  return value;
}

std::string toLowerAscii(const std::string & input)
{
  std::string out;
  out.reserve(input.size());
  for (unsigned char ch : input) {
    out.push_back(static_cast<char>(std::tolower(ch)));
  }
  return out;
}

std::string trimCrLf(std::string value)
{
  while (!value.empty() && (value.back() == '\r' || value.back() == '\n')) {
    value.pop_back();
  }
  return value;
}

const std::array<std::uint32_t, 256> & crc24qTable()
{
  static const auto table = []() {
    std::array<std::uint32_t, 256> t{};
    constexpr std::uint32_t kPoly = 0x1864CFB;
    for (std::uint32_t i = 0; i < 256; ++i) {
      std::uint32_t crc = i << 16;
      for (int bit = 0; bit < 8; ++bit) {
        crc <<= 1;
        if ((crc & 0x1000000U) != 0U) {
          crc ^= kPoly;
        }
      }
      t[i] = crc & 0xFFFFFFU;
    }
    return t;
  }();
  return table;
}

std::string formatDegMin(double abs_deg, int deg_width)
{
  int degrees = static_cast<int>(std::floor(abs_deg));
  double minutes = (abs_deg - static_cast<double>(degrees)) * 60.0;
  // Round to 5 decimal places and carry cleanly if minutes reaches 60.00000.
  double rounded = std::round(minutes * 1e5) / 1e5;
  if (rounded >= 60.0) {
    rounded -= 60.0;
    ++degrees;
  }
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%0*d%08.5f", deg_width, degrees, rounded);
  return std::string(buf);
}

std::string formatUtcTime(double utc_seconds_of_day)
{
  double seconds = utc_seconds_of_day;
  if (!std::isfinite(seconds) || seconds < 0.0) {
    std::time_t now = std::time(nullptr);
    std::tm utc_tm{};
    gmtime_r(&now, &utc_tm);
    seconds = static_cast<double>(utc_tm.tm_hour * 3600 + utc_tm.tm_min * 60 + utc_tm.tm_sec);
  }
  constexpr double kSecondsPerDay = 86400.0;
  seconds = std::fmod(seconds, kSecondsPerDay);
  if (seconds < 0.0) {
    seconds += kSecondsPerDay;
  }
  long long centiseconds = static_cast<long long>(std::llround(seconds * 100.0));
  centiseconds %= 8640000LL;
  const int hh = static_cast<int>(centiseconds / 360000LL);
  const int mm = static_cast<int>((centiseconds / 6000LL) % 60LL);
  const int ss = static_cast<int>((centiseconds / 100LL) % 60LL);
  const int cs = static_cast<int>(centiseconds % 100LL);
  char buf[16];
  std::snprintf(buf, sizeof(buf), "%02d%02d%02d.%02d", hh, mm, ss, cs);
  return std::string(buf);
}

}  // namespace

std::string validateNtripConfig(const NtripConfig & config)
{
  if (config.host.empty()) {
    return "NTRIP host is empty (set ntrip_params_file or USV_NTRIP_HOST)";
  }
  if (hasControlOrSpace(config.host)) {
    return "NTRIP host contains whitespace or control characters";
  }
  if (isPlaceholder(config.host)) {
    return "NTRIP host is still a template placeholder";
  }
  if (config.port < 1 || config.port > 65535) {
    return "NTRIP port must be in [1, 65535]";
  }
  const std::string mount = stripLeadingSlashes(config.mountpoint);
  if (mount.empty()) {
    return "NTRIP mountpoint is empty (set ntrip_params_file or USV_NTRIP_MOUNTPOINT)";
  }
  if (hasControlOrSpace(mount)) {
    return "NTRIP mountpoint contains whitespace or control characters";
  }
  if (isPlaceholder(mount)) {
    return "NTRIP mountpoint is still a template placeholder";
  }
  if (hasCrLf(config.username) || hasCrLf(config.password)) {
    return "NTRIP credentials must not contain CR/LF characters";
  }
  if (isPlaceholder(config.username) || isPlaceholder(config.password)) {
    return "NTRIP credentials are still template placeholders";
  }
  if (config.ntrip_version != 1 && config.ntrip_version != 2) {
    return "ntrip_version must be 1 or 2";
  }
  if (config.user_agent.empty() || hasCrLf(config.user_agent)) {
    return "NTRIP user_agent must be non-empty and single-line";
  }
  return {};
}

std::string encodeBase64(const std::string & input)
{
  static constexpr char kAlphabet[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve(((input.size() + 2) / 3) * 4);
  std::size_t i = 0;
  while (i + 3 <= input.size()) {
    const std::uint32_t triple =
      (static_cast<std::uint32_t>(static_cast<unsigned char>(input[i])) << 16) |
      (static_cast<std::uint32_t>(static_cast<unsigned char>(input[i + 1])) << 8) |
      static_cast<std::uint32_t>(static_cast<unsigned char>(input[i + 2]));
    out.push_back(kAlphabet[(triple >> 18) & 0x3FU]);
    out.push_back(kAlphabet[(triple >> 12) & 0x3FU]);
    out.push_back(kAlphabet[(triple >> 6) & 0x3FU]);
    out.push_back(kAlphabet[triple & 0x3FU]);
    i += 3;
  }
  const std::size_t rem = input.size() - i;
  if (rem == 1) {
    const std::uint32_t v =
      static_cast<std::uint32_t>(static_cast<unsigned char>(input[i])) << 16;
    out.push_back(kAlphabet[(v >> 18) & 0x3FU]);
    out.push_back(kAlphabet[(v >> 12) & 0x3FU]);
    out.push_back('=');
    out.push_back('=');
  } else if (rem == 2) {
    const std::uint32_t v =
      (static_cast<std::uint32_t>(static_cast<unsigned char>(input[i])) << 16) |
      (static_cast<std::uint32_t>(static_cast<unsigned char>(input[i + 1])) << 8);
    out.push_back(kAlphabet[(v >> 18) & 0x3FU]);
    out.push_back(kAlphabet[(v >> 12) & 0x3FU]);
    out.push_back(kAlphabet[(v >> 6) & 0x3FU]);
    out.push_back('=');
  }
  return out;
}

std::string buildNtripRequest(const NtripConfig & config, const std::string & initial_gga)
{
  const std::string mount = stripLeadingSlashes(config.mountpoint);
  std::ostringstream req;
  if (config.ntrip_version == 1) {
    req << "GET /" << mount << " HTTP/1.0\r\n";
  } else {
    req << "GET /" << mount << " HTTP/1.1\r\n";
    req << "Host: " << config.host << ":" << config.port << "\r\n";
    req << "Ntrip-Version: Ntrip/2.0\r\n";
    req << "Connection: close\r\n";
  }
  req << "User-Agent: " << config.user_agent << "\r\n";
  req << "Accept: */*\r\n";
  if (!config.username.empty() || !config.password.empty()) {
    req << "Authorization: Basic "
        << encodeBase64(config.username + ":" + config.password) << "\r\n";
  }
  const std::string clean_gga = trimCrLf(initial_gga);
  if (!clean_gga.empty()) {
    req << "Ntrip-GGA: " << clean_gga << "\r\n";
  }
  req << "\r\n";
  return req.str();
}

NtripResponse parseNtripResponseHeader(const std::string & buffer)
{
  NtripResponse res;
  const std::size_t line_end = buffer.find('\n');
  if (line_end == std::string::npos) {
    if (buffer.size() > 4096) {
      res.complete = true;
      res.error = "NTRIP response status line exceeded 4096 bytes";
    }
    return res;
  }

  std::string status_line = buffer.substr(0, line_end);
  if (!status_line.empty() && status_line.back() == '\r') {
    status_line.pop_back();
  }
  res.status_line = status_line;

  const std::string upper_status = [&status_line]() {
    std::string u;
    u.reserve(status_line.size());
    for (unsigned char ch : status_line) {
      u.push_back(static_cast<char>(std::toupper(ch)));
    }
    return u;
  }();

  // NTRIP 1.0 casters often send "ICY 200 OK\r\n" (or "\r\n\r\n") and then wait for GGA
  // before streaming binary RTCM bytes. Accept immediately once the ICY status line arrives.
  if (upper_status.rfind("ICY 200 OK", 0) == 0) {
    res.complete = true;
    res.accepted = true;
    res.status_code = 200;
    std::size_t offset = line_end + 1;
    if (offset + 1 < buffer.size() && buffer[offset] == '\r' && buffer[offset + 1] == '\n') {
      offset += 2;
    } else if (offset < buffer.size() && buffer[offset] == '\n') {
      offset += 1;
    }
    res.body_offset = offset;
    return res;
  }

  if (upper_status.rfind("SOURCETABLE", 0) == 0) {
    res.complete = true;
    res.accepted = false;
    res.status_code = 200;
    res.error = "Caster returned SOURCETABLE instead of RTCM stream (check mountpoint)";
    return res;
  }

  std::size_t header_end = buffer.find("\r\n\r\n");
  std::size_t sep_len = 4;
  if (header_end == std::string::npos) {
    header_end = buffer.find("\n\n");
    sep_len = 2;
  }
  if (header_end == std::string::npos) {
    if (buffer.size() > 8192) {
      res.complete = true;
      res.error = "NTRIP HTTP response header exceeded 8192 bytes";
    }
    return res;
  }

  res.complete = true;
  res.body_offset = header_end + sep_len;

  if (upper_status.rfind("HTTP/", 0) != 0) {
    res.error = "Unexpected NTRIP response: " + status_line;
    return res;
  }

  const std::size_t first_space = status_line.find(' ');
  if (first_space == std::string::npos) {
    res.error = "Malformed HTTP status line: " + status_line;
    return res;
  }
  try {
    res.status_code = std::stoi(status_line.substr(first_space + 1));
  } catch (...) {
    res.error = "Unparseable HTTP status code: " + status_line;
    return res;
  }

  if (res.status_code != 200) {
    res.error = "NTRIP caster rejected request: " + status_line;
    return res;
  }

  const std::string headers = buffer.substr(line_end + 1, header_end - (line_end + 1));
  std::istringstream stream(headers);
  std::string line;
  while (std::getline(stream, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    const std::size_t colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    const std::string name = toLowerAscii(line.substr(0, colon));
    const std::string value = toLowerAscii(line.substr(colon + 1));
    if (name == "transfer-encoding" && value.find("chunked") != std::string::npos) {
      res.chunked = true;
    }
  }

  res.accepted = true;
  return res;
}

int mavrosFixTypeToGgaQuality(std::uint8_t mavros_fix_type)
{
  switch (mavros_fix_type) {
    case 2:  // 2D fix
    case 3:  // 3D fix
      return 1;
    case 4:  // DGPS / SBAS
      return 2;
    case 5:  // RTK Float
      return 5;
    case 6:  // RTK Fixed
      return 4;
    case 7:  // Static / base
    case 8:  // PPP
      return 1;
    default:
      return 0;
  }
}

std::string formatGpgga(const GnssFix & fix)
{
  if (!std::isfinite(fix.latitude_deg) || !std::isfinite(fix.longitude_deg) ||
    !std::isfinite(fix.altitude_msl_m) || !std::isfinite(fix.geoid_separation_m) ||
    fix.latitude_deg < -90.0 || fix.latitude_deg > 90.0 ||
    fix.longitude_deg < -180.0 || fix.longitude_deg > 180.0 ||
    fix.gga_quality <= 0)
  {
    return {};
  }
  if (std::fabs(fix.latitude_deg) < 1e-7 && std::fabs(fix.longitude_deg) < 1e-7) {
    return {};
  }

  const std::string utc = formatUtcTime(fix.utc_seconds_of_day);
  const std::string lat = formatDegMin(std::fabs(fix.latitude_deg), 2);
  const char ns = fix.latitude_deg >= 0.0 ? 'N' : 'S';
  const std::string lon = formatDegMin(std::fabs(fix.longitude_deg), 3);
  const char ew = fix.longitude_deg >= 0.0 ? 'E' : 'W';
  const int quality = std::clamp(fix.gga_quality, 1, 8);
  const int sats = std::clamp(fix.satellites, 0, 99);
  const double hdop = (std::isfinite(fix.hdop) && fix.hdop > 0.0) ?
    std::clamp(fix.hdop, 0.1, 99.9) : 1.0;

  char body[160];
  std::snprintf(
    body, sizeof(body),
    "GPGGA,%s,%s,%c,%s,%c,%d,%02d,%.1f,%.3f,M,%.3f,M,,",
    utc.c_str(), lat.c_str(), ns, lon.c_str(), ew,
    quality, sats, hdop, fix.altitude_msl_m, fix.geoid_separation_m);

  std::uint8_t checksum = 0;
  for (const char * p = body; *p != '\0'; ++p) {
    checksum ^= static_cast<std::uint8_t>(*p);
  }

  char sentence[180];
  std::snprintf(sentence, sizeof(sentence), "$%s*%02X\r\n", body, checksum);
  return std::string(sentence);
}

std::uint32_t computeRtcm24qCrc(const std::uint8_t * data, std::size_t length)
{
  const auto & table = crc24qTable();
  std::uint32_t crc = 0;
  for (std::size_t i = 0; i < length; ++i) {
    const std::uint8_t idx = static_cast<std::uint8_t>(((crc >> 16) ^ data[i]) & 0xFFU);
    crc = ((crc << 8) ^ table[idx]) & 0xFFFFFFU;
  }
  return crc;
}

bool verifyRtcm3Frame(const std::uint8_t * data, std::size_t length)
{
  if (!data || length < kRtcm3MinFrameBytes || length > kRtcm3MaxFrameBytes) {
    return false;
  }
  if (data[0] != 0xD3 || (data[1] & 0xFCU) != 0x00U) {
    return false;
  }
  const std::size_t payload_len =
    (static_cast<std::size_t>(data[1] & 0x03U) << 8) | static_cast<std::size_t>(data[2]);
  if (payload_len + 6 != length) {
    return false;
  }
  const std::uint32_t expected = computeRtcm24qCrc(data, payload_len + 3);
  const std::uint32_t actual =
    (static_cast<std::uint32_t>(data[payload_len + 3]) << 16) |
    (static_cast<std::uint32_t>(data[payload_len + 4]) << 8) |
    static_cast<std::uint32_t>(data[payload_len + 5]);
  return expected == actual;
}

std::vector<std::vector<std::uint8_t>> splitRtcmForMavros(
  const std::vector<std::uint8_t> & frame, std::size_t max_chunk_bytes)
{
  std::vector<std::vector<std::uint8_t>> chunks;
  if (frame.empty()) {
    return chunks;
  }
  const std::size_t limit = std::clamp<std::size_t>(max_chunk_bytes, 1, kMavrosMaxRtcmBytes);
  for (std::size_t offset = 0; offset < frame.size(); offset += limit) {
    const std::size_t count = std::min(limit, frame.size() - offset);
    chunks.emplace_back(frame.begin() + static_cast<std::ptrdiff_t>(offset),
      frame.begin() + static_cast<std::ptrdiff_t>(offset + count));
  }
  return chunks;
}

double effectiveRtcmTimeoutS(
  double rtcm_timeout_s, double no_fix_rtcm_timeout_s, bool waiting_for_gnss_gga)
{
  const double base = (std::isfinite(rtcm_timeout_s) && rtcm_timeout_s > 0.0) ?
    rtcm_timeout_s : 15.0;
  if (!waiting_for_gnss_gga) {
    return base;
  }
  if (!std::isfinite(no_fix_rtcm_timeout_s) || no_fix_rtcm_timeout_s < base) {
    return base;
  }
  return no_fix_rtcm_timeout_s;
}

void HttpChunkedDecoder::reset()
{
  state_ = State::SizeLine;
  line_.clear();
  remaining_ = 0;
}

bool HttpChunkedDecoder::decode(
  const std::uint8_t * data, std::size_t length,
  std::vector<std::uint8_t> & out, bool & eof, std::string & error)
{
  eof = false;
  error.clear();
  std::size_t i = 0;
  while (i < length) {
    switch (state_) {
      case State::SizeLine: {
        const char ch = static_cast<char>(data[i++]);
        if (ch == '\n') {
          if (!line_.empty() && line_.back() == '\r') {
            line_.pop_back();
          }
          const std::size_t semi = line_.find(';');
          std::string hex = semi == std::string::npos ? line_ : line_.substr(0, semi);
          while (!hex.empty() && std::isspace(static_cast<unsigned char>(hex.front()))) {
            hex.erase(hex.begin());
          }
          while (!hex.empty() && std::isspace(static_cast<unsigned char>(hex.back()))) {
            hex.pop_back();
          }
          if (hex.empty()) {
            error = "Empty HTTP chunk size line";
            return false;
          }
          std::size_t chunk_size = 0;
          for (char c : hex) {
            if (!std::isxdigit(static_cast<unsigned char>(c))) {
              error = "Invalid hex character in HTTP chunk size";
              return false;
            }
            if (chunk_size > (std::numeric_limits<std::size_t>::max() >> 4)) {
              error = "HTTP chunk size overflow";
              return false;
            }
            const std::size_t digit =
              (c >= '0' && c <= '9') ? static_cast<std::size_t>(c - '0') :
              (c >= 'a' && c <= 'f') ? static_cast<std::size_t>(c - 'a' + 10) :
              static_cast<std::size_t>(c - 'A' + 10);
            chunk_size = (chunk_size << 4) | digit;
          }
          line_.clear();
          remaining_ = chunk_size;
          state_ = (remaining_ == 0) ? State::Trailers : State::ChunkData;
        } else {
          if (line_.size() > 128) {
            error = "HTTP chunk size line too long";
            return false;
          }
          line_.push_back(ch);
        }
        break;
      }
      case State::ChunkData: {
        const std::size_t take = std::min(remaining_, length - i);
        out.insert(out.end(), data + i, data + i + take);
        i += take;
        remaining_ -= take;
        if (remaining_ == 0) {
          state_ = State::ChunkCr;
        }
        break;
      }
      case State::ChunkCr: {
        const char ch = static_cast<char>(data[i++]);
        if (ch == '\r') {
          state_ = State::ChunkLf;
        } else if (ch == '\n') {
          state_ = State::SizeLine;
        } else {
          error = "Missing CRLF after HTTP chunk payload";
          return false;
        }
        break;
      }
      case State::ChunkLf: {
        const char ch = static_cast<char>(data[i++]);
        if (ch != '\n') {
          error = "Expected LF after CR in HTTP chunk framing";
          return false;
        }
        state_ = State::SizeLine;
        break;
      }
      case State::Trailers: {
        const char ch = static_cast<char>(data[i++]);
        if (ch == '\n') {
          if (!line_.empty() && line_.back() == '\r') {
            line_.pop_back();
          }
          if (line_.empty()) {
            state_ = State::Done;
            eof = true;
            return true;
          }
          line_.clear();
        } else {
          if (line_.size() > 1024) {
            error = "HTTP chunk trailer line too long";
            return false;
          }
          line_.push_back(ch);
        }
        break;
      }
      case State::Done:
        eof = true;
        return true;
    }
  }
  return true;
}

void Rtcm3Parser::reset()
{
  buffer_.clear();
}

std::vector<Rtcm3Frame> Rtcm3Parser::feed(const std::uint8_t * data, std::size_t length)
{
  std::vector<Rtcm3Frame> frames;
  if (data && length > 0) {
    buffer_.insert(buffer_.end(), data, data + length);
  }

  std::size_t pos = 0;
  while (pos < buffer_.size()) {
    if (buffer_[pos] != 0xD3) {
      ++pos;
      ++discarded_bytes_;
      continue;
    }
    if (buffer_.size() - pos < 3) {
      break;
    }
    if ((buffer_[pos + 1] & 0xFCU) != 0x00U) {
      ++pos;
      ++discarded_bytes_;
      continue;
    }
    const std::size_t payload_len =
      (static_cast<std::size_t>(buffer_[pos + 1] & 0x03U) << 8) |
      static_cast<std::size_t>(buffer_[pos + 2]);
    const std::size_t frame_len = payload_len + 6;
    if (buffer_.size() - pos < frame_len) {
      break;
    }
    if (verifyRtcm3Frame(buffer_.data() + pos, frame_len)) {
      Rtcm3Frame frame;
      frame.bytes.assign(
        buffer_.begin() + static_cast<std::ptrdiff_t>(pos),
        buffer_.begin() + static_cast<std::ptrdiff_t>(pos + frame_len));
      if (payload_len >= 2) {
        frame.message_type = static_cast<std::uint16_t>(
          (static_cast<std::uint16_t>(buffer_[pos + 3]) << 4) |
          (static_cast<std::uint16_t>(buffer_[pos + 4]) >> 4));
      }
      frames.push_back(std::move(frame));
      ++valid_frames_;
      pos += frame_len;
    } else {
      ++bad_crc_count_;
      ++pos;
      ++discarded_bytes_;
    }
  }

  if (pos > 0) {
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(pos));
  }
  return frames;
}

}  // namespace usv_fcu_bridge
