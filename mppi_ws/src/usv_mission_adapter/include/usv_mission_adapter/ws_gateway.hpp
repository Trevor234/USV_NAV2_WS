#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace usv_mission_adapter
{
struct WsGatewayConfig
{
  std::string bind_address{"0.0.0.0"};
  uint16_t port{8765};
  std::string path{"/ws/mission"};
  std::string auth_token;
  size_t max_message_bytes{65536};
  size_t max_clients{8};
  size_t max_outbound_queue{64};
};

class WsGateway
{
public:
  using MessageCallback = std::function<void(uint64_t client_id, std::string payload)>;
  using LogCallback = std::function<void(const std::string & message)>;

  WsGateway(
    WsGatewayConfig config,
    MessageCallback on_message,
    LogCallback on_log = nullptr);
  ~WsGateway();

  WsGateway(const WsGateway &) = delete;
  WsGateway & operator=(const WsGateway &) = delete;

  void start();
  void stop();

  uint16_t boundPort() const;
  size_t clientCount() const;

  void sendTo(uint64_t client_id, std::string payload);
  void broadcast(std::string payload);
  void broadcastTelemetry(std::string payload);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace usv_mission_adapter
