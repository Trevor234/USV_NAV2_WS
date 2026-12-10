#include "usv_mission_adapter/ws_gateway.hpp"

#include <atomic>
#include <chrono>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <utility>

#include <boost/asio/dispatch.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/strand.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

namespace usv_mission_adapter
{
namespace
{
namespace net = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
namespace websocket = beast::websocket;
using tcp = net::ip::tcp;

bool constantTimeEqual(const std::string & a, const std::string & b)
{
  if (a.size() != b.size()) {
    return false;
  }
  unsigned char diff = 0;
  for (size_t i = 0; i < a.size(); ++i) {
    diff |= static_cast<unsigned char>(a[i] ^ b[i]);
  }
  return diff == 0;
}

std::string stripQuery(const std::string & target)
{
  const auto q = target.find('?');
  return q == std::string::npos ? target : target.substr(0, q);
}

std::string extractQueryToken(const std::string & target)
{
  const auto q = target.find('?');
  if (q == std::string::npos) {
    return {};
  }
  const std::string query = target.substr(q + 1);
  size_t pos = 0;
  while (pos < query.size()) {
    const auto amp = query.find('&', pos);
    const std::string pair = amp == std::string::npos ?
      query.substr(pos) : query.substr(pos, amp - pos);
    const auto eq = pair.find('=');
    if (eq != std::string::npos && pair.substr(0, eq) == "token") {
      return pair.substr(eq + 1);
    }
    if (amp == std::string::npos) {
      break;
    }
    pos = amp + 1;
  }
  return {};
}

bool checkAuth(
  const http::request<http::string_body> & req,
  const std::string & expected_token)
{
  if (expected_token.empty()) {
    return true;
  }
  const auto auth_it = req.find(http::field::authorization);
  if (auth_it != req.end()) {
    const std::string value(auth_it->value().data(), auth_it->value().size());
    constexpr const char * kBearer = "Bearer ";
    if (value.rfind(kBearer, 0) == 0) {
      if (constantTimeEqual(value.substr(7), expected_token)) {
        return true;
      }
    }
  }
  const std::string target(req.target().data(), req.target().size());
  const std::string qtok = extractQueryToken(target);
  return !qtok.empty() && constantTimeEqual(qtok, expected_token);
}

bool checkPath(
  const http::request<http::string_body> & req,
  const std::string & expected_path)
{
  if (expected_path.empty() || expected_path == "/") {
    return true;
  }
  const std::string target(req.target().data(), req.target().size());
  const std::string clean = stripQuery(target);
  return clean == expected_path || clean == expected_path + "/";
}

}  // namespace

struct WsGateway::Impl
{
  class Session;

  WsGatewayConfig config;
  MessageCallback on_message;
  LogCallback on_log;
  net::io_context ioc{1};
  tcp::acceptor acceptor{ioc};
  std::thread thread;
  std::atomic<bool> running{false};
  std::atomic<uint16_t> bound_port{0};
  std::atomic<uint64_t> next_id{1};

  mutable std::mutex sessions_mutex;
  std::unordered_map<uint64_t, std::weak_ptr<Session>> sessions;

  void log(const std::string & msg)
  {
    if (on_log) {
      on_log(msg);
    }
  }

  size_t registerSession(uint64_t id, const std::shared_ptr<Session> & session)
  {
    std::lock_guard<std::mutex> lock(sessions_mutex);
    sessions[id] = session;
    return sessions.size();
  }

  std::optional<size_t> unregisterSession(uint64_t id)
  {
    std::lock_guard<std::mutex> lock(sessions_mutex);
    if (sessions.erase(id) == 0U) {
      return std::nullopt;
    }
    return sessions.size();
  }

  size_t activeSessionCount() const
  {
    std::lock_guard<std::mutex> lock(sessions_mutex);
    size_t count = 0;
    for (const auto & kv : sessions) {
      if (!kv.second.expired()) {
        ++count;
      }
    }
    return count;
  }

  void doAccept();
};

class WsGateway::Impl::Session : public std::enable_shared_from_this<Session>
{
public:
  Session(tcp::socket && socket, uint64_t id, WsGateway::Impl & parent)
  : stream_(std::move(socket)),
    id_(id),
    parent_(parent)
  {
  }

  void start()
  {
    net::dispatch(
      stream_.get_executor(),
      [self = shared_from_this()]() {self->doReadHttp();});
  }

  void send(std::string payload)
  {
    net::post(
      stream_.get_executor(),
      [self = shared_from_this(), data = std::move(payload)]() mutable {
        if (!self->upgraded_ || self->closing_) {
          return;
        }
        if (self->outbound_.size() >= self->parent_.config.max_outbound_queue) {
          self->outbound_.pop_front();
        }
        self->outbound_.push_back(std::move(data));
        self->startWriteIfIdle();
      });
  }

  void sendTelemetry(std::string payload)
  {
    net::post(
      stream_.get_executor(),
      [self = shared_from_this(), data = std::move(payload)]() mutable {
        if (!self->upgraded_ || self->closing_) {
          return;
        }
        // Single-slot overwrite: telemetry never evicts ack/pong/status frames
        // and recovers immediately to the freshest sample after link stalls.
        self->latest_telemetry_ = std::move(data);
        self->startWriteIfIdle();
      });
  }

  void close()
  {
    net::post(
      stream_.get_executor(),
      [self = shared_from_this()]() {
        self->closing_ = true;
        beast::error_code ec;
        if (self->ws_) {
          beast::get_lowest_layer(*self->ws_).socket().shutdown(tcp::socket::shutdown_both, ec);
          beast::get_lowest_layer(*self->ws_).socket().close(ec);
        } else {
          self->stream_.socket().shutdown(tcp::socket::shutdown_both, ec);
          self->stream_.socket().close(ec);
        }
      });
  }

private:
  void doReadHttp()
  {
    stream_.expires_after(std::chrono::seconds(10));
    http::async_read(
      stream_, buffer_, req_,
      [self = shared_from_this()](beast::error_code ec, std::size_t) {
        if (ec) {
          return;
        }
        self->handleHttpUpgrade();
      });
  }

  void sendHttpError(http::status status, const std::string & body)
  {
    auto res = std::make_shared<http::response<http::string_body>>(status, req_.version());
    res->set(http::field::content_type, "text/plain");
    res->keep_alive(false);
    res->body() = body;
    res->prepare_payload();
    http::async_write(
      stream_, *res,
      [self = shared_from_this(), res](beast::error_code, std::size_t) {
        beast::error_code ec;
        self->stream_.socket().shutdown(tcp::socket::shutdown_send, ec);
      });
  }

  void handleHttpUpgrade()
  {
    if (!websocket::is_upgrade(req_)) {
      sendHttpError(http::status::bad_request, "WebSocket upgrade required");
      return;
    }
    if (!checkPath(req_, parent_.config.path)) {
      sendHttpError(http::status::not_found, "Invalid WebSocket path");
      return;
    }
    if (!checkAuth(req_, parent_.config.auth_token)) {
      parent_.log("Rejected unauthorized WebSocket client");
      sendHttpError(http::status::unauthorized, "Unauthorized");
      return;
    }
    if (parent_.activeSessionCount() >= parent_.config.max_clients) {
      sendHttpError(http::status::service_unavailable, "Too many clients");
      return;
    }

    stream_.expires_never();
    ws_ = std::make_unique<websocket::stream<beast::tcp_stream>>(std::move(stream_));
    ws_->read_message_max(parent_.config.max_message_bytes);
    ws_->set_option(websocket::stream_base::timeout::suggested(beast::role_type::server));
    ws_->text(true);

    ws_->async_accept(
      req_,
      [self = shared_from_this()](beast::error_code ec) {
        if (ec) {
          return;
        }
        self->upgraded_ = true;
        const size_t active = self->parent_.registerSession(self->id_, self);
        self->parent_.log(
          "Client #" + std::to_string(self->id_) + " connected (active=" +
          std::to_string(active) + ")");
        self->doReadWs();
      });
  }

  void doReadWs()
  {
    ws_->async_read(
      ws_buffer_,
      [self = shared_from_this()](beast::error_code ec, std::size_t) {
        if (ec) {
          if (const auto active = self->parent_.unregisterSession(self->id_)) {
            self->parent_.log(
              "Client #" + std::to_string(self->id_) + " disconnected (active=" +
              std::to_string(*active) + ")");
          }
          return;
        }
        std::string payload = beast::buffers_to_string(self->ws_buffer_.data());
        self->ws_buffer_.consume(self->ws_buffer_.size());
        if (self->parent_.on_message) {
          self->parent_.on_message(self->id_, std::move(payload));
        }
        if (!self->closing_) {
          self->doReadWs();
        }
      });
  }

  void startWriteIfIdle()
  {
    if (writing_ || !ws_ || closing_) {
      return;
    }
    if (!outbound_.empty()) {
      active_write_ = std::move(outbound_.front());
      outbound_.pop_front();
    } else if (latest_telemetry_.has_value()) {
      active_write_ = std::move(*latest_telemetry_);
      latest_telemetry_.reset();
    } else {
      return;
    }
    writing_ = true;
    ws_->async_write(
      net::buffer(active_write_),
      [self = shared_from_this()](beast::error_code ec, std::size_t) {
        self->writing_ = false;
        self->active_write_.clear();
        if (ec) {
          if (const auto active = self->parent_.unregisterSession(self->id_)) {
            self->parent_.log(
              "Client #" + std::to_string(self->id_) + " disconnected (active=" +
              std::to_string(*active) + ")");
          }
          return;
        }
        self->startWriteIfIdle();
      });
  }

  beast::tcp_stream stream_;
  std::unique_ptr<websocket::stream<beast::tcp_stream>> ws_;
  beast::flat_buffer buffer_;
  beast::flat_buffer ws_buffer_;
  http::request<http::string_body> req_;
  std::deque<std::string> outbound_;
  std::optional<std::string> latest_telemetry_;
  std::string active_write_;
  uint64_t id_;
  WsGateway::Impl & parent_;
  bool writing_{false};
  bool upgraded_{false};
  bool closing_{false};
};

void WsGateway::Impl::doAccept()
{
  acceptor.async_accept(
    net::make_strand(ioc),
    [this](beast::error_code ec, tcp::socket socket) {
      if (!ec && running.load()) {
        const uint64_t id = next_id.fetch_add(1);
        auto session = std::make_shared<Session>(std::move(socket), id, *this);
        session->start();
      }
      if (running.load() && acceptor.is_open()) {
        doAccept();
      }
    });
}

WsGateway::WsGateway(
  WsGatewayConfig config,
  MessageCallback on_message,
  LogCallback on_log)
: impl_(std::make_unique<Impl>())
{
  impl_->config = std::move(config);
  impl_->on_message = std::move(on_message);
  impl_->on_log = std::move(on_log);
}

WsGateway::~WsGateway()
{
  stop();
}

void WsGateway::start()
{
  if (impl_->running.load()) {
    return;
  }
  const auto address = net::ip::make_address(impl_->config.bind_address);
  const tcp::endpoint endpoint{address, impl_->config.port};
  impl_->acceptor.open(endpoint.protocol());
  impl_->acceptor.set_option(net::socket_base::reuse_address(true));
  impl_->acceptor.bind(endpoint);
  impl_->acceptor.listen(net::socket_base::max_listen_connections);
  impl_->bound_port.store(impl_->acceptor.local_endpoint().port());
  impl_->running.store(true);
  impl_->doAccept();

  impl_->thread = std::thread([this]() {
      impl_->ioc.run();
    });
}

void WsGateway::stop()
{
  if (!impl_ || !impl_->running.exchange(false)) {
    return;
  }
  net::post(impl_->ioc, [this]() {
      beast::error_code ec;
      impl_->acceptor.cancel(ec);
      impl_->acceptor.close(ec);
      std::vector<std::shared_ptr<Impl::Session>> active;
      {
        std::lock_guard<std::mutex> lock(impl_->sessions_mutex);
        for (const auto & kv : impl_->sessions) {
          if (auto s = kv.second.lock()) {
            active.push_back(std::move(s));
          }
        }
        impl_->sessions.clear();
      }
      for (auto & s : active) {
        s->close();
      }
    });
  if (impl_->thread.joinable()) {
    impl_->thread.join();
  }
}

uint16_t WsGateway::boundPort() const
{
  return impl_->bound_port.load();
}

size_t WsGateway::clientCount() const
{
  return impl_->activeSessionCount();
}

void WsGateway::sendTo(uint64_t client_id, std::string payload)
{
  std::shared_ptr<Impl::Session> target;
  {
    std::lock_guard<std::mutex> lock(impl_->sessions_mutex);
    const auto it = impl_->sessions.find(client_id);
    if (it != impl_->sessions.end()) {
      target = it->second.lock();
    }
  }
  if (target) {
    target->send(std::move(payload));
  }
}

void WsGateway::broadcast(std::string payload)
{
  std::vector<std::shared_ptr<Impl::Session>> targets;
  {
    std::lock_guard<std::mutex> lock(impl_->sessions_mutex);
    for (const auto & kv : impl_->sessions) {
      if (auto s = kv.second.lock()) {
        targets.push_back(std::move(s));
      }
    }
  }
  for (auto & s : targets) {
    s->send(payload);
  }
}

void WsGateway::broadcastTelemetry(std::string payload)
{
  std::vector<std::shared_ptr<Impl::Session>> targets;
  {
    std::lock_guard<std::mutex> lock(impl_->sessions_mutex);
    for (const auto & kv : impl_->sessions) {
      if (auto s = kv.second.lock()) {
        targets.push_back(std::move(s));
      }
    }
  }
  for (auto & s : targets) {
    s->sendTelemetry(payload);
  }
}

}  // namespace usv_mission_adapter
