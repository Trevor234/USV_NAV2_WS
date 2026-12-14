#include <chrono>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <boost/asio/connect.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

#include "gtest/gtest.h"
#include "usv_mission_adapter/ws_gateway.hpp"

using namespace usv_mission_adapter;

namespace
{
namespace net = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
using tcp = net::ip::tcp;
}  // namespace

TEST(WsGateway, EnforcesAuthAndDeliversMessagesAndBroadcasts)
{
  WsGatewayConfig cfg;
  cfg.bind_address = "127.0.0.1";
  cfg.port = 0;
  cfg.path = "/ws/mission";
  cfg.auth_token = "unit-test-token";

  std::mutex rx_mutex;
  std::vector<std::string> received;

  WsGateway * gw_ptr = nullptr;
  WsGateway gw(
    cfg,
    [&](uint64_t client_id, std::string payload) {
      {
        std::lock_guard<std::mutex> lock(rx_mutex);
        received.push_back(payload);
      }
      gw_ptr->sendTo(client_id, "{\"ack\":true}");
    });
  gw_ptr = &gw;
  gw.start();
  const uint16_t port = gw.boundPort();
  ASSERT_GT(port, 0U);

  // 1. Unauthorized handshake must fail
  {
    net::io_context ioc;
    websocket::stream<tcp::socket> ws{ioc};
    ws.next_layer().connect(tcp::endpoint{net::ip::make_address("127.0.0.1"), port});
    beast::error_code ec;
    ws.handshake("127.0.0.1:" + std::to_string(port), "/ws/mission", ec);
    EXPECT_TRUE(ec);
  }

  // 2. Authorized via Bearer header succeeds and receives reply + broadcast
  {
    net::io_context ioc;
    websocket::stream<tcp::socket> ws{ioc};
    ws.next_layer().connect(tcp::endpoint{net::ip::make_address("127.0.0.1"), port});
    ws.set_option(websocket::stream_base::decorator([](websocket::request_type & req) {
        req.set(http::field::authorization, "Bearer unit-test-token");
      }));
    ws.handshake("127.0.0.1:" + std::to_string(port), "/ws/mission");

    ws.write(net::buffer(std::string("{\"type\":\"ping\",\"version\":1,\"seq\":1}")));
    beast::flat_buffer buf;
    ws.read(buf);
    EXPECT_EQ(beast::buffers_to_string(buf.data()), "{\"ack\":true}");
    buf.consume(buf.size());

    gw.broadcast("{\"type\":\"status\",\"state\":\"IDLE\"}");
    ws.read(buf);
    EXPECT_EQ(beast::buffers_to_string(buf.data()), "{\"type\":\"status\",\"state\":\"IDLE\"}");
    ws.close(websocket::close_code::normal);
  }

  // 3. Authorized via query parameter ?token=... also succeeds
  {
    net::io_context ioc;
    websocket::stream<tcp::socket> ws{ioc};
    ws.next_layer().connect(tcp::endpoint{net::ip::make_address("127.0.0.1"), port});
    ws.handshake("127.0.0.1:" + std::to_string(port), "/ws/mission?token=unit-test-token");
    ws.write(net::buffer(std::string("{\"type\":\"ping\",\"version\":1,\"seq\":2}")));
    beast::flat_buffer buf;
    ws.read(buf);
    EXPECT_EQ(beast::buffers_to_string(buf.data()), "{\"ack\":true}");
    ws.close(websocket::close_code::normal);
  }

  gw.stop();

  std::lock_guard<std::mutex> lock(rx_mutex);
  ASSERT_EQ(received.size(), 2U);
}

TEST(WsGateway, TelemetrySlotNeverEvictsControlOrStatusMessages)
{
  WsGatewayConfig cfg;
  cfg.bind_address = "127.0.0.1";
  cfg.port = 0;
  cfg.path = "/ws/mission";
  cfg.max_outbound_queue = 4;

  WsGateway gw(cfg, [](uint64_t, std::string) {});
  gw.start();
  const uint16_t port = gw.boundPort();
  ASSERT_GT(port, 0U);

  net::io_context ioc;
  websocket::stream<tcp::socket> ws{ioc};
  ws.next_layer().connect(tcp::endpoint{net::ip::make_address("127.0.0.1"), port});
  ws.handshake("127.0.0.1:" + std::to_string(port), "/ws/mission");

  // Wait briefly for server session registration
  for (int i = 0; i < 50 && gw.clientCount() == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(gw.clientCount(), 1U);

  // Flood telemetry frames interleaved with control/status frames.
  // Because telemetry uses a single overwrite slot, all 3 status frames must survive.
  for (int i = 0; i < 20; ++i) {
    gw.broadcastTelemetry("{\"type\":\"telemetry\",\"seq\":" + std::to_string(i) + "}");
  }
  gw.broadcast("{\"type\":\"status\",\"seq\":1}");
  gw.broadcast("{\"type\":\"status\",\"seq\":2}");
  gw.broadcast("{\"type\":\"status\",\"seq\":3}");
  gw.broadcastTelemetry("{\"type\":\"telemetry\",\"seq\":999}");

  std::vector<std::string> got_status;
  std::string last_telemetry;
  beast::flat_buffer buf;
  while (got_status.size() < 3 || last_telemetry != "{\"type\":\"telemetry\",\"seq\":999}") {
    ws.read(buf);
    std::string msg = beast::buffers_to_string(buf.data());
    buf.consume(buf.size());
    if (msg.find("\"type\":\"status\"") != std::string::npos) {
      got_status.push_back(std::move(msg));
    } else if (msg.find("\"type\":\"telemetry\"") != std::string::npos) {
      last_telemetry = std::move(msg);
    }
  }

  ASSERT_EQ(got_status.size(), 3U);
  EXPECT_EQ(got_status[0], "{\"type\":\"status\",\"seq\":1}");
  EXPECT_EQ(got_status[1], "{\"type\":\"status\",\"seq\":2}");
  EXPECT_EQ(got_status[2], "{\"type\":\"status\",\"seq\":3}");
  EXPECT_EQ(last_telemetry, "{\"type\":\"telemetry\",\"seq\":999}");

  ws.close(websocket::close_code::normal);
  gw.stop();
}
