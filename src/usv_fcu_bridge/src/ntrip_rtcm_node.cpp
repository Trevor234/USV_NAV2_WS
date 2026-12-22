#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "mavros_msgs/msg/gpsraw.hpp"
#include "mavros_msgs/msg/rtcm.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/string.hpp"
#include "usv_fcu_bridge/ntrip_client.hpp"

namespace usv_fcu_bridge
{
namespace
{

using Steady = std::chrono::steady_clock;
using namespace std::chrono_literals;

std::string readEnv(const std::string & name)
{
  if (name.empty()) {
    return {};
  }
  const char * value = std::getenv(name.c_str());
  return value ? std::string(value) : std::string{};
}

std::string jsonEscape(const std::string & input)
{
  std::string out;
  out.reserve(input.size() + 8);
  for (unsigned char ch : input) {
    switch (ch) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\b':
        out += "\\b";
        break;
      case '\f':
        out += "\\f";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        if (ch < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", ch);
          out += buf;
        } else {
          out.push_back(static_cast<char>(ch));
        }
        break;
    }
  }
  return out;
}

class SocketGuard
{
public:
  SocketGuard() = default;
  explicit SocketGuard(int fd) : fd_(fd) {}
  ~SocketGuard() {reset();}

  SocketGuard(const SocketGuard &) = delete;
  SocketGuard & operator=(const SocketGuard &) = delete;

  int get() const {return fd_;}
  bool valid() const {return fd_ >= 0;}

  int release()
  {
    const int fd = fd_;
    fd_ = -1;
    return fd;
  }

  void reset(int fd = -1)
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
    fd_ = fd;
  }

private:
  int fd_{-1};
};

}  // namespace

class NtripRtcmNode : public rclcpp::Node
{
public:
  NtripRtcmNode()
  : Node("ntrip_rtcm_node")
  {
    config_.host = declare_parameter<std::string>("host", "");
    config_.port = declare_parameter<int>("port", 0);
    config_.mountpoint = declare_parameter<std::string>("mountpoint", "");
    config_.username = declare_parameter<std::string>("username", "");
    config_.password = declare_parameter<std::string>("password", "");
    config_.ntrip_version = declare_parameter<int>("ntrip_version", 2);
    config_.user_agent = declare_parameter<std::string>("user_agent", "NTRIP usv_fcu_bridge/1.0");

    const auto host_env = declare_parameter<std::string>("host_env", "USV_NTRIP_HOST");
    const auto port_env = declare_parameter<std::string>("port_env", "USV_NTRIP_PORT");
    const auto mount_env = declare_parameter<std::string>("mountpoint_env", "USV_NTRIP_MOUNTPOINT");
    const auto user_env = declare_parameter<std::string>("username_env", "USV_NTRIP_USERNAME");
    const auto pass_env = declare_parameter<std::string>("password_env", "USV_NTRIP_PASSWORD");

    if (config_.host.empty()) {
      config_.host = readEnv(host_env);
    }
    if (config_.port <= 0) {
      const std::string port_str = readEnv(port_env);
      if (!port_str.empty()) {
        try {
          config_.port = std::stoi(port_str);
        } catch (...) {
          config_.port = -1;
        }
      } else {
        config_.port = 2101;
      }
    }
    if (config_.mountpoint.empty()) {
      config_.mountpoint = readEnv(mount_env);
    }
    if (config_.username.empty()) {
      config_.username = readEnv(user_env);
    }
    if (config_.password.empty()) {
      config_.password = readEnv(pass_env);
    }

    rtcm_topic_ = declare_parameter<std::string>("rtcm_topic", "/mavros/gps_rtk/send_rtcm");
    navsat_fix_topic_ =
      declare_parameter<std::string>("navsat_fix_topic", "/mavros/global_position/global");
    gps_raw_topic_ =
      declare_parameter<std::string>("gps_raw_topic", "/mavros/gpsstatus/gps1/raw");
    status_topic_ = declare_parameter<std::string>("status_topic", "/usv/ntrip_status");
    rtcm_frame_id_ = declare_parameter<std::string>("rtcm_frame_id", "gnss_link");

    send_gga_ = declare_parameter<bool>("send_gga", true);
    gga_interval_s_ = std::clamp(declare_parameter<double>("gga_interval_s", 5.0), 0.5, 60.0);
    gga_timeout_s_ = std::clamp(declare_parameter<double>("gga_timeout_s", 10.0), 1.0, 120.0);
    connect_timeout_s_ =
      std::clamp(declare_parameter<double>("connect_timeout_s", 5.0), 1.0, 30.0);
    rtcm_timeout_s_ = std::clamp(declare_parameter<double>("rtcm_timeout_s", 15.0), 3.0, 120.0);
    no_fix_rtcm_timeout_s_ = std::clamp(
      declare_parameter<double>("no_fix_rtcm_timeout_s", 120.0), rtcm_timeout_s_, 600.0);
    reconnect_initial_s_ =
      std::clamp(declare_parameter<double>("reconnect_initial_s", 2.0), 0.5, 60.0);
    reconnect_max_s_ = std::clamp(
      declare_parameter<double>("reconnect_max_s", 30.0), reconnect_initial_s_, 300.0);
    no_fix_reconnect_s_ = std::clamp(
      declare_parameter<double>("no_fix_reconnect_s", 10.0), reconnect_initial_s_, 120.0);
    const int chunk_param =
      declare_parameter<int>("max_rtcm_chunk_bytes", static_cast<int>(kMavrosMaxRtcmBytes));
    max_rtcm_chunk_bytes_ = static_cast<std::size_t>(
      std::clamp(chunk_param, 1, static_cast<int>(kMavrosMaxRtcmBytes)));

    fallback_fix_.latitude_deg =
      declare_parameter<double>("fallback_lat", std::numeric_limits<double>::quiet_NaN());
    fallback_fix_.longitude_deg =
      declare_parameter<double>("fallback_lon", std::numeric_limits<double>::quiet_NaN());
    fallback_fix_.altitude_msl_m = declare_parameter<double>("fallback_alt_m", 0.0);
    fallback_fix_.geoid_separation_m = 0.0;
    fallback_fix_.gga_quality = 1;
    fallback_fix_.satellites = 10;
    fallback_fix_.hdop = 1.0;

    // Reliable QoS matches both Reliable and Best-Effort MAVROS gps_rtk subscribers.
    rtcm_pub_ = create_publisher<mavros_msgs::msg::RTCM>(rtcm_topic_, rclcpp::QoS(20).reliable());
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, rclcpp::QoS(1));

    const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(1);
    gps_raw_sub_ = create_subscription<mavros_msgs::msg::GPSRAW>(
      gps_raw_topic_, sensor_qos,
      [this](const mavros_msgs::msg::GPSRAW::SharedPtr msg) {onGpsRaw(*msg);});
    navsat_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      navsat_fix_topic_, sensor_qos,
      [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {onNavSatFix(*msg);});

    status_timer_ = create_wall_timer(1s, [this]() {publishStatus();});

    const std::string config_error = validateNtripConfig(config_);
    if (!config_error.empty()) {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        state_ = "config_error";
        last_error_ = config_error;
      }
      RCLCPP_ERROR(get_logger(), "NTRIP disabled due to invalid configuration: %s",
        config_error.c_str());
      publishStatus();
      return;
    }

    RCLCPP_INFO(
      get_logger(),
      "Starting NTRIP v%d client (%s:%d/%s, auth=%s, send_gga=%s) -> %s",
      config_.ntrip_version, config_.host.c_str(), config_.port, config_.mountpoint.c_str(),
      (!config_.username.empty() || !config_.password.empty()) ? "basic" : "none",
      send_gga_ ? "true" : "false", rtcm_topic_.c_str());

    worker_ = std::thread([this]() {ioLoop();});
  }

  ~NtripRtcmNode() override
  {
    stop_.store(true);
    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  void onGpsRaw(const mavros_msgs::msg::GPSRAW & msg)
  {
    const auto now = Steady::now();
    std::lock_guard<std::mutex> lock(gnss_mutex_);
    latest_fix_type_ = msg.fix_type;
    const int quality = mavrosFixTypeToGgaQuality(msg.fix_type);
    if (quality <= 0) {
      return;
    }
    GnssFix fix;
    fix.latitude_deg = static_cast<double>(msg.lat) * 1e-7;
    fix.longitude_deg = static_cast<double>(msg.lon) * 1e-7;
    fix.altitude_msl_m = static_cast<double>(msg.alt) * 1e-3;
    if (msg.alt_ellipsoid != 0) {
      fix.geoid_separation_m = static_cast<double>(msg.alt_ellipsoid - msg.alt) * 1e-3;
    } else {
      fix.geoid_separation_m = 0.0;
    }
    fix.gga_quality = quality;
    fix.satellites = (msg.satellites_visible != 255) ? static_cast<int>(msg.satellites_visible) : 12;
    fix.hdop = (msg.eph != 65535 && msg.eph > 0) ? (static_cast<double>(msg.eph) * 0.01) : 1.0;
    if (!formatGpgga(fix).empty()) {
      gps_raw_fix_ = fix;
      gps_raw_received_ = now;
      has_gps_raw_fix_ = true;
    }
  }

  void onNavSatFix(const sensor_msgs::msg::NavSatFix & msg)
  {
    if (msg.status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX) {
      return;
    }
    GnssFix fix;
    fix.latitude_deg = msg.latitude;
    fix.longitude_deg = msg.longitude;
    fix.altitude_msl_m = std::isfinite(msg.altitude) ? msg.altitude : 0.0;
    fix.geoid_separation_m = 0.0;
    fix.gga_quality = 1;
    fix.satellites = 10;
    fix.hdop = 1.0;
    if (!formatGpgga(fix).empty()) {
      std::lock_guard<std::mutex> lock(gnss_mutex_);
      navsat_fix_ = fix;
      navsat_received_ = Steady::now();
      has_navsat_fix_ = true;
    }
  }

  std::string currentGgaSentence()
  {
    const auto now = Steady::now();
    std::lock_guard<std::mutex> lock(gnss_mutex_);
    if (has_gps_raw_fix_) {
      const double age = std::chrono::duration<double>(now - gps_raw_received_).count();
      if (age <= gga_timeout_s_) {
        return formatGpgga(gps_raw_fix_);
      }
    }
    if (has_navsat_fix_) {
      const double age = std::chrono::duration<double>(now - navsat_received_).count();
      if (age <= gga_timeout_s_) {
        return formatGpgga(navsat_fix_);
      }
    }
    return formatGpgga(fallback_fix_);
  }

  bool sleepInterruptible(double seconds, bool wake_on_gga = false)
  {
    const auto deadline = Steady::now() + std::chrono::duration<double>(seconds);
    while (!stop_.load() && rclcpp::ok() && Steady::now() < deadline) {
      if (wake_on_gga && send_gga_ && !currentGgaSentence().empty()) {
        return true;
      }
      std::this_thread::sleep_for(50ms);
    }
    return !stop_.load() && rclcpp::ok();
  }

  int connectTcp(std::string & error)
  {
    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo * list = nullptr;
    const std::string port_str = std::to_string(config_.port);
    const int gai = ::getaddrinfo(config_.host.c_str(), port_str.c_str(), &hints, &list);
    if (gai != 0) {
      error = std::string("DNS resolution failed: ") + ::gai_strerror(gai);
      return -1;
    }

    int connected_fd = -1;
    std::string last_err = "Unable to connect";
    for (addrinfo * rp = list; rp != nullptr && !stop_.load(); rp = rp->ai_next) {
      SocketGuard sock(::socket(rp->ai_family, rp->ai_socktype | SOCK_NONBLOCK | SOCK_CLOEXEC,
        rp->ai_protocol));
      if (!sock.valid()) {
        last_err = std::string("socket() failed: ") + std::strerror(errno);
        continue;
      }

      int rc = ::connect(sock.get(), rp->ai_addr, rp->ai_addrlen);
      if (rc == 0) {
        connected_fd = sock.release();
      } else if (errno == EINPROGRESS) {
        const auto deadline = Steady::now() + std::chrono::duration<double>(connect_timeout_s_);
        while (!stop_.load() && rclcpp::ok()) {
          const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - Steady::now()).count();
          if (remaining <= 0) {
            last_err = "TCP connect timed out";
            break;
          }
          pollfd pfd{};
          pfd.fd = sock.get();
          pfd.events = POLLOUT;
          const int prc = ::poll(&pfd, 1, static_cast<int>(std::min<long long>(remaining, 200)));
          if (prc > 0) {
            int so_error = 0;
            socklen_t len = sizeof(so_error);
            if (::getsockopt(sock.get(), SOL_SOCKET, SO_ERROR, &so_error, &len) == 0 &&
              so_error == 0)
            {
              connected_fd = sock.release();
            } else {
              last_err = std::string("TCP connect failed: ") + std::strerror(so_error);
            }
            break;
          } else if (prc < 0 && errno != EINTR) {
            last_err = std::string("poll() during connect failed: ") + std::strerror(errno);
            break;
          }
        }
      } else {
        last_err = std::string("connect() failed: ") + std::strerror(errno);
      }

      if (connected_fd >= 0) {
        int one = 1;
        (void)::setsockopt(connected_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        (void)::setsockopt(connected_fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
        break;
      }
    }

    ::freeaddrinfo(list);
    if (connected_fd < 0) {
      error = last_err;
    }
    return connected_fd;
  }

  bool sendAll(int fd, const void * data, std::size_t length, double timeout_s, std::string & error)
  {
    const auto * bytes = static_cast<const std::uint8_t *>(data);
    std::size_t sent = 0;
    const auto deadline = Steady::now() + std::chrono::duration<double>(timeout_s);
    while (sent < length && !stop_.load() && rclcpp::ok()) {
      const ssize_t n = ::send(fd, bytes + sent, length - sent, MSG_NOSIGNAL);
      if (n > 0) {
        sent += static_cast<std::size_t>(n);
        continue;
      }
      if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
          deadline - Steady::now()).count();
        if (remaining <= 0) {
          error = "TCP send timed out";
          return false;
        }
        pollfd pfd{fd, POLLOUT, 0};
        (void)::poll(&pfd, 1, static_cast<int>(std::min<long long>(remaining, 200)));
        continue;
      }
      error = std::string("TCP send failed: ") + std::strerror(errno);
      return false;
    }
    return sent == length;
  }

  void publishRtcmFrames(const std::vector<Rtcm3Frame> & frames, Steady::time_point now_steady)
  {
    if (frames.empty()) {
      return;
    }
    const auto stamp = now();
    std::uint64_t added_bytes = 0;
    std::uint64_t added_chunks = 0;
    std::uint16_t last_type = 0;
    for (const auto & frame : frames) {
      const auto chunks = splitRtcmForMavros(frame.bytes, max_rtcm_chunk_bytes_);
      for (const auto & chunk : chunks) {
        mavros_msgs::msg::RTCM msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = rtcm_frame_id_;
        msg.data = chunk;
        rtcm_pub_->publish(msg);
        ++added_chunks;
      }
      added_bytes += frame.bytes.size();
      last_type = frame.message_type;
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    rtcm_frames_ += frames.size();
    rtcm_chunks_ += added_chunks;
    rtcm_bytes_ += added_bytes;
    last_rtcm_type_ = last_type;
    last_rtcm_time_ = now_steady;
    has_rtcm_ = true;
  }

  void setState(const std::string & state, bool connected, const std::string & error = "")
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_ = state;
    connected_ = connected;
    if (!error.empty()) {
      last_error_ = error;
    } else if (connected) {
      last_error_.clear();
    }
  }

  void ioLoop()
  {
    double backoff_s = reconnect_initial_s_;
    double next_sleep_s = reconnect_initial_s_;
    bool wake_on_gga_next = false;
    bool first_attempt = true;
    Rtcm3Parser parser;

    while (!stop_.load() && rclcpp::ok()) {
      if (!first_attempt) {
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          ++reconnects_;
        }
        if (!sleepInterruptible(next_sleep_s, wake_on_gga_next)) {
          break;
        }
        backoff_s = std::min(backoff_s * 2.0, reconnect_max_s_);
        next_sleep_s = backoff_s;
        wake_on_gga_next = false;
      }
      first_attempt = false;

      setState("connecting", false);
      std::string err;
      SocketGuard sock(connectTcp(err));
      if (!sock.valid()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "NTRIP connect failed (%s:%d): %s", config_.host.c_str(), config_.port, err.c_str());
        setState("disconnected", false, err);
        continue;
      }

      const std::string initial_gga = send_gga_ ? currentGgaSentence() : std::string{};
      const std::string request = buildNtripRequest(config_, initial_gga);
      if (!sendAll(sock.get(), request.data(), request.size(), connect_timeout_s_, err)) {
        RCLCPP_WARN(get_logger(), "NTRIP request send failed: %s", err.c_str());
        setState("disconnected", false, err);
        continue;
      }

      std::string header_buf;
      header_buf.reserve(512);
      NtripResponse response;
      const auto handshake_deadline =
        Steady::now() + std::chrono::duration<double>(connect_timeout_s_);
      while (!stop_.load() && rclcpp::ok() && !response.complete) {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
          handshake_deadline - Steady::now()).count();
        if (remaining <= 0) {
          err = "NTRIP handshake timed out";
          break;
        }
        pollfd pfd{sock.get(), POLLIN, 0};
        const int prc = ::poll(&pfd, 1, static_cast<int>(std::min<long long>(remaining, 200)));
        if (prc < 0) {
          if (errno == EINTR) {
            continue;
          }
          err = std::string("poll() failed during handshake: ") + std::strerror(errno);
          break;
        }
        if (prc == 0) {
          continue;
        }
        char buf[1024];
        const ssize_t n = ::recv(sock.get(), buf, sizeof(buf), 0);
        if (n <= 0) {
          err = (n == 0) ? "Caster closed connection during handshake" :
            (std::string("recv() failed during handshake: ") + std::strerror(errno));
          break;
        }
        header_buf.append(buf, static_cast<std::size_t>(n));
        response = parseNtripResponseHeader(header_buf);
      }

      if (stop_.load() || !rclcpp::ok()) {
        break;
      }
      if (!response.complete || !response.accepted) {
        const std::string reason = !response.error.empty() ? response.error : err;
        RCLCPP_WARN(get_logger(), "NTRIP handshake rejected (%s:%d/%s): %s",
          config_.host.c_str(), config_.port, config_.mountpoint.c_str(), reason.c_str());
        setState("disconnected", false, reason);
        continue;
      }

      // Connected cleanly.
      backoff_s = reconnect_initial_s_;
      next_sleep_s = reconnect_initial_s_;
      wake_on_gga_next = false;
      setState("streaming", true);
      RCLCPP_INFO(
        get_logger(), "NTRIP connected (%s:%d/%s, status='%s', chunked=%s)",
        config_.host.c_str(), config_.port, config_.mountpoint.c_str(),
        response.status_line.c_str(), response.chunked ? "true" : "false");

      parser.reset();
      HttpChunkedDecoder chunked;
      std::vector<std::uint8_t> decoded;
      decoded.reserve(4096);

      auto last_activity = Steady::now();
      auto last_gga_sent = Steady::time_point{};
      bool ever_sent_gga = false;
      bool received_rtcm_this_conn = false;

      auto feedBodyBytes = [&](const std::uint8_t * bytes, std::size_t len,
        bool & stream_eof, std::string & stream_err) -> bool {
        if (len == 0) {
          return true;
        }
        const auto now_steady = Steady::now();
        if (response.chunked) {
          decoded.clear();
          if (!chunked.decode(bytes, len, decoded, stream_eof, stream_err)) {
            return false;
          }
          if (!decoded.empty()) {
            const auto frames = parser.feed(decoded.data(), decoded.size());
            publishRtcmFrames(frames, now_steady);
            if (!frames.empty()) {
              last_activity = now_steady;
              received_rtcm_this_conn = true;
            }
          }
        } else {
          const auto frames = parser.feed(bytes, len);
          publishRtcmFrames(frames, now_steady);
          if (!frames.empty()) {
            last_activity = now_steady;
            received_rtcm_this_conn = true;
          }
        }
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          bad_crc_count_ = parser.badCrcCount();
          discarded_bytes_ = parser.discardedBytes();
        }
        return true;
      };

      bool stream_ok = true;
      bool stream_eof = false;
      if (response.body_offset < header_buf.size()) {
        const auto * extra =
          reinterpret_cast<const std::uint8_t *>(header_buf.data() + response.body_offset);
        const std::size_t extra_len = header_buf.size() - response.body_offset;
        stream_ok = feedBodyBytes(extra, extra_len, stream_eof, err);
      }

      // Send an initial GGA immediately after handshake if available (essential for VRS casters).
      if (stream_ok && !stream_eof && send_gga_) {
        const std::string gga = !initial_gga.empty() ? initial_gga : currentGgaSentence();
        if (!gga.empty()) {
          if (sendAll(sock.get(), gga.data(), gga.size(), 2.0, err)) {
            last_gga_sent = Steady::now();
            ever_sent_gga = true;
            std::lock_guard<std::mutex> lock(state_mutex_);
            ++gga_sent_;
            last_gga_time_ = last_gga_sent;
            has_gga_sent_ = true;
          } else {
            stream_ok = false;
          }
        }
      }

      std::uint8_t rx_buf[4096];
      while (stream_ok && !stream_eof && !stop_.load() && rclcpp::ok()) {
        const auto now_steady = Steady::now();

        if (send_gga_) {
          const double since_gga = ever_sent_gga ?
            std::chrono::duration<double>(now_steady - last_gga_sent).count() :
            gga_interval_s_ + 1.0;
          if (since_gga >= gga_interval_s_) {
            const std::string gga = currentGgaSentence();
            if (!gga.empty()) {
              if (!sendAll(sock.get(), gga.data(), gga.size(), 2.0, err)) {
                stream_ok = false;
                break;
              }
              if (!ever_sent_gga) {
                // Start the strict RTCM idle clock once the first GGA is sent.
                last_activity = now_steady;
              }
              last_gga_sent = now_steady;
              ever_sent_gga = true;
              std::lock_guard<std::mutex> lock(state_mutex_);
              ++gga_sent_;
              last_gga_time_ = now_steady;
              has_gga_sent_ = true;
            }
          }
        }

        const bool waiting_for_gnss_gga = send_gga_ && !ever_sent_gga && !received_rtcm_this_conn;
        const double active_timeout_s = effectiveRtcmTimeoutS(
          rtcm_timeout_s_, no_fix_rtcm_timeout_s_, waiting_for_gnss_gga);
        const double idle_s = std::chrono::duration<double>(now_steady - last_activity).count();
        if (idle_s > active_timeout_s) {
          err = waiting_for_gnss_gga ?
            "No GNSS fix yet for GGA and no RTCM3 frames received within no_fix_rtcm_timeout_s" :
            "No valid RTCM3 frames received within rtcm_timeout_s";
          stream_ok = false;
          break;
        }

        pollfd pfd{sock.get(), POLLIN, 0};
        const int prc = ::poll(&pfd, 1, 200);
        if (prc < 0) {
          if (errno == EINTR) {
            continue;
          }
          err = std::string("poll() failed: ") + std::strerror(errno);
          stream_ok = false;
          break;
        }
        if (prc == 0) {
          continue;
        }
        const ssize_t n = ::recv(sock.get(), rx_buf, sizeof(rx_buf), 0);
        if (n > 0) {
          stream_ok = feedBodyBytes(rx_buf, static_cast<std::size_t>(n), stream_eof, err);
        } else if (n == 0) {
          err = "NTRIP caster closed TCP connection";
          stream_ok = false;
        } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
          err = std::string("recv() failed: ") + std::strerror(errno);
          stream_ok = false;
        }
      }

      if (!stop_.load() && rclcpp::ok()) {
        const std::string reason = stream_eof ? "NTRIP chunked stream ended (EOF)" : err;
        const bool waiting_for_gnss_gga = send_gga_ && !ever_sent_gga && !received_rtcm_this_conn;
        if (waiting_for_gnss_gga) {
          next_sleep_s = std::max(backoff_s, no_fix_reconnect_s_);
          wake_on_gga_next = true;
          RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 30000,
            "NTRIP waiting for GNSS fix before expecting RTCM3 (%s); retrying in %.1f s "
            "(or immediately once GNSS fixes)",
            reason.c_str(), next_sleep_s);
        } else {
          next_sleep_s = backoff_s;
          wake_on_gga_next = false;
          RCLCPP_WARN(get_logger(), "NTRIP stream interrupted: %s; reconnecting in %.1f s",
            reason.c_str(), next_sleep_s);
        }
        setState("disconnected", false, reason);
      }
    }
    setState("stopped", false);
  }

  void publishStatus()
  {
    const auto now_steady = Steady::now();
    std::uint8_t fix_type = 0;
    {
      std::lock_guard<std::mutex> lock(gnss_mutex_);
      fix_type = latest_fix_type_;
    }

    std::string state;
    bool connected = false;
    std::uint64_t frames = 0;
    std::uint64_t chunks = 0;
    std::uint64_t bytes = 0;
    std::uint64_t bad_crc = 0;
    std::uint64_t discarded = 0;
    std::uint64_t gga_sent = 0;
    std::uint64_t reconnects = 0;
    std::uint16_t last_type = 0;
    double last_rtcm_age = std::numeric_limits<double>::quiet_NaN();
    double last_gga_age = std::numeric_limits<double>::quiet_NaN();
    std::string last_error;
    double rate_bps = 0.0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state = state_;
      connected = connected_;
      frames = rtcm_frames_;
      chunks = rtcm_chunks_;
      bytes = rtcm_bytes_;
      bad_crc = bad_crc_count_;
      discarded = discarded_bytes_;
      gga_sent = gga_sent_;
      reconnects = reconnects_;
      last_type = last_rtcm_type_;
      last_error = last_error_;
      if (has_rtcm_) {
        last_rtcm_age = std::chrono::duration<double>(now_steady - last_rtcm_time_).count();
      }
      if (has_gga_sent_) {
        last_gga_age = std::chrono::duration<double>(now_steady - last_gga_time_).count();
      }
      if (has_prev_status_) {
        const double dt = std::chrono::duration<double>(now_steady - prev_status_time_).count();
        if (dt > 1e-3 && bytes >= prev_status_bytes_) {
          rate_bps = static_cast<double>(bytes - prev_status_bytes_) / dt;
        }
      }
      prev_status_time_ = now_steady;
      prev_status_bytes_ = bytes;
      has_prev_status_ = true;
    }

    std::ostringstream out;
    out << std::fixed << std::setprecision(2);
    out << "{\"state\":\"" << jsonEscape(state) << "\""
        << ",\"connected\":" << (connected ? "true" : "false")
        << ",\"host\":\"" << jsonEscape(config_.host) << "\""
        << ",\"port\":" << config_.port
        << ",\"mountpoint\":\"" << jsonEscape(config_.mountpoint) << "\""
        << ",\"ntrip_version\":" << config_.ntrip_version
        << ",\"rtcm_topic\":\"" << jsonEscape(rtcm_topic_) << "\""
        << ",\"rtcm_frames\":" << frames
        << ",\"rtcm_chunks\":" << chunks
        << ",\"rtcm_bytes\":" << bytes
        << ",\"rtcm_rate_Bps\":" << rate_bps
        << ",\"last_rtcm_type\":" << last_type
        << ",\"bad_crc_count\":" << bad_crc
        << ",\"discarded_bytes\":" << discarded
        << ",\"gga_sent\":" << gga_sent
        << ",\"gnss_fix_type\":" << static_cast<int>(fix_type)
        << ",\"reconnects\":" << reconnects
        << ",\"last_rtcm_age_s\":";
    if (std::isfinite(last_rtcm_age)) {
      out << last_rtcm_age;
    } else {
      out << "null";
    }
    out << ",\"last_gga_age_s\":";
    if (std::isfinite(last_gga_age)) {
      out << last_gga_age;
    } else {
      out << "null";
    }
    out << ",\"last_error\":\"" << jsonEscape(last_error) << "\"}";

    std_msgs::msg::String msg;
    msg.data = out.str();
    status_pub_->publish(msg);
  }

  NtripConfig config_;
  std::string rtcm_topic_;
  std::string navsat_fix_topic_;
  std::string gps_raw_topic_;
  std::string status_topic_;
  std::string rtcm_frame_id_;

  bool send_gga_{true};
  double gga_interval_s_{5.0};
  double gga_timeout_s_{10.0};
  double connect_timeout_s_{5.0};
  double rtcm_timeout_s_{15.0};
  double no_fix_rtcm_timeout_s_{120.0};
  double reconnect_initial_s_{2.0};
  double reconnect_max_s_{30.0};
  double no_fix_reconnect_s_{10.0};
  std::size_t max_rtcm_chunk_bytes_{kMavrosMaxRtcmBytes};
  GnssFix fallback_fix_;

  rclcpp::Publisher<mavros_msgs::msg::RTCM>::SharedPtr rtcm_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<mavros_msgs::msg::GPSRAW>::SharedPtr gps_raw_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr navsat_sub_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::mutex gnss_mutex_;
  GnssFix gps_raw_fix_;
  GnssFix navsat_fix_;
  Steady::time_point gps_raw_received_{};
  Steady::time_point navsat_received_{};
  bool has_gps_raw_fix_{false};
  bool has_navsat_fix_{false};
  std::uint8_t latest_fix_type_{0};

  std::mutex state_mutex_;
  std::string state_{"starting"};
  bool connected_{false};
  std::uint64_t rtcm_frames_{0};
  std::uint64_t rtcm_chunks_{0};
  std::uint64_t rtcm_bytes_{0};
  std::uint64_t bad_crc_count_{0};
  std::uint64_t discarded_bytes_{0};
  std::uint64_t gga_sent_{0};
  std::uint64_t reconnects_{0};
  std::uint16_t last_rtcm_type_{0};
  Steady::time_point last_rtcm_time_{};
  Steady::time_point last_gga_time_{};
  bool has_rtcm_{false};
  bool has_gga_sent_{false};
  std::string last_error_;
  Steady::time_point prev_status_time_{};
  std::uint64_t prev_status_bytes_{0};
  bool has_prev_status_{false};

  std::atomic<bool> stop_{false};
  std::thread worker_;
};

}  // namespace usv_fcu_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<usv_fcu_bridge::NtripRtcmNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
