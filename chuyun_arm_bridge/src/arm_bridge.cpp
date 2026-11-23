#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <leap_interfaces/srv/set_arm_pose.hpp>

#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>

namespace asio = boost::asio;
namespace beast = boost::beast;
namespace http = beast::http;
using tcp = asio::ip::tcp;
using Json = nlohmann::json;
using Pose = leap_interfaces::srv::SetArmPose;
using Clock = std::chrono::steady_clock;
using Reply = std::function<void(unsigned, Json)>;

class ArmBridge : public rclcpp::Node
{
public:
  explicit ArmBridge(asio::io_context & io)
  : Node("chuyun_arm_bridge"), io_(io)
  {
    const auto config = declare_parameter<std::string>(
      "config_path", "/root/ros2_web/ros_config.json");
    std::string default_service = "/set_arm_pose";
    std::ifstream input(config);
    if (input) {
      const auto settings = Json::parse(input);
      default_service = settings.value("services", Json::object()).value(
        "set_arm_pose", default_service);
    }
    service_ = declare_parameter<std::string>("service_name", default_service);
    port_ = declare_parameter<int>("http_port", 18081);
    const auto timeout = declare_parameter<double>("response_timeout", 2.0);
    if (!std::isfinite(timeout) || timeout <= 0.0 || timeout > 2.0 ||
      port_ < 1 || port_ > 65535)
    {
      throw std::invalid_argument("Invalid port or response_timeout (must be in (0, 2])");
    }
    timeout_ = std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(timeout));
    client_ = create_client<Pose>(service_);
  }

  int port() const {return port_;}

  // All HTTP state and completions are serialized by the single Asio thread.
  void handle(const http::request<http::string_body> & request, Reply reply)
  {
    if (request.method() == http::verb::get && request.target() == "/health") {
      reply(200, {{"success", true}, {"service", service_},
        {"ready", client_->service_is_ready()}, {"busy", busy_}});
      return;
    }
    if (request.method() != http::verb::post || request.target() != "/pose") {
      reply(404, {{"success", false}, {"error", "Not found"}});
      return;
    }

    auto pose = std::make_shared<Pose::Request>();
    try {
      const auto payload = Json::parse(request.body());
      if (!payload.is_object()) {
        throw std::invalid_argument("not an object");
      }
      auto number = [&payload](const char * field) {
          const auto & value = payload.at(field);
          if (!value.is_number()) {
            throw std::invalid_argument("not a number");
          }
          const double result = value.get<double>();
          if (!std::isfinite(result) ||
            std::abs(result) > static_cast<double>(std::numeric_limits<float>::max()))
          {
            throw std::invalid_argument("outside float32 range");
          }
          return static_cast<float>(result);
        };
      pose->x = number("x");
      pose->y = number("y");
      pose->z = number("z");
      pose->pitch_deg = number("pitch_deg");
      if (payload.contains("service") && payload["service"] != service_) {
        reply(409, {{"success", false},
          {"error", "机械臂服务配置已改变，请重启 chuyun-arm-bridge 服务"}});
        return;
      }
    } catch (const std::exception &) {
      reply(400, {{"success", false},
        {"error", "X、Y、Z 和俯仰角必须是有效的 float32 数字"}});
      return;
    }
    if (busy_) {
      reply(429, {{"success", false},
        {"error", "上一条机械臂指令仍在等待响应，请稍后再试"}});
      return;
    }
    if (!client_->service_is_ready()) {
      reply(503, {{"success", false},
        {"error", "机械臂 ROS 服务尚未就绪，请检查下位机连接"}});
      return;
    }

    auto pending = std::make_shared<Pending>(io_, std::move(reply));
    busy_ = true;
    try {
      const auto result = client_->async_send_request(
        pose, [this, pending](rclcpp::Client<Pose>::SharedFuture future) {
          // ROS executor callbacks never mutate the HTTP state directly.
          asio::post(io_, [this, pending, future]() {
            if (pending->finished) {
              return;
            }
            try {
              const auto response = future.get();
              const auto elapsed = std::chrono::duration<double, std::milli>(
                Clock::now() - pending->started).count();
              finish(pending, response->success ? 200 : 422, {
                {"success", response->success}, {"accepted", response->success},
                {"message", response->success ?
                  "机械臂目标已提交" : "机械臂控制器拒绝了该目标"},
                {"response", {{"x", response->x}, {"y", response->y}, {"z", response->z},
                  {"pitch_deg", response->pitch_deg}}},
                {"elapsed_ms", std::round(elapsed * 100.0) / 100.0}});
            } catch (const std::exception & error) {
              RCLCPP_ERROR(get_logger(), "Arm response failed: %s", error.what());
              finish(pending, 502, {{"success", false}, {"error", "机械臂 ROS 服务调用失败"}});
            }
          });
        });
      pending->request_id = result.request_id;
      pending->timer.expires_after(timeout_);
      pending->timer.async_wait([this, pending](beast::error_code error) {
        if (error || pending->finished) {
          return;
        }
        client_->remove_pending_request(pending->request_id);
        finish(pending, 504, {{"success", false}, {"execution_unknown", true},
          {"error", "等待机械臂响应超时；指令可能已执行，请确认状态后再操作"}});
      });
    } catch (const std::exception & error) {
      if (pending->request_id >= 0) {
        client_->remove_pending_request(pending->request_id);
      }
      RCLCPP_ERROR(get_logger(), "Arm request failed: %s", error.what());
      finish(pending, 502, {{"success", false}, {"error", "机械臂 ROS 服务调用失败"}});
    }
  }

private:
  struct Pending
  {
    Pending(asio::io_context & io, Reply callback)
    : timer(io), reply(std::move(callback)), started(Clock::now()) {}
    asio::steady_timer timer;
    Reply reply;
    Clock::time_point started;
    int64_t request_id{-1};
    bool finished{false};
  };

  void finish(const std::shared_ptr<Pending> & pending, unsigned status, Json body)
  {
    if (pending->finished) {
      return;
    }
    pending->finished = true;
    pending->timer.cancel();
    busy_ = false;
    auto reply = std::move(pending->reply);
    reply(status, std::move(body));
  }

  asio::io_context & io_;
  rclcpp::Client<Pose>::SharedPtr client_;
  std::string service_;
  int port_;
  Clock::duration timeout_;
  bool busy_{false};
};

class HttpSession : public std::enable_shared_from_this<HttpSession>
{
public:
  HttpSession(tcp::socket socket, ArmBridge & bridge)
  : stream_(std::move(socket)), bridge_(bridge)
  {
    parser_.body_limit(4096);
    parser_.header_limit(8192);
  }

  void run()
  {
    beast::error_code error;
    stream_.socket().set_option(tcp::no_delay(true), error);
    stream_.expires_after(std::chrono::seconds(3));
    http::async_read(stream_, buffer_, parser_,
      [self = shared_from_this()](beast::error_code ec, std::size_t) {
        if (ec) {
          if (ec != http::error::end_of_stream && ec != beast::error::timeout) {
            self->respond(400, {{"success", false}, {"error", "请求 HTTP/JSON 无效"}});
          }
          return;
        }
        self->bridge_.handle(self->parser_.get(), [self](unsigned status, Json body) {
          self->respond(status, std::move(body));
        });
      });
  }

private:
  void respond(unsigned status, Json body)
  {
    response_.version(11);
    response_.result(status);
    response_.set(http::field::content_type, "application/json; charset=utf-8");
    response_.keep_alive(false);
    response_.body() = body.dump();
    response_.prepare_payload();
    stream_.expires_after(std::chrono::seconds(3));
    http::async_write(stream_, response_,
      [self = shared_from_this()](beast::error_code, std::size_t) {
        beast::error_code ignored;
        self->stream_.socket().shutdown(tcp::socket::shutdown_both, ignored);
        self->stream_.socket().close(ignored);
      });
  }

  beast::tcp_stream stream_;
  beast::flat_buffer buffer_;
  http::request_parser<http::string_body> parser_;
  http::response<http::string_body> response_;
  ArmBridge & bridge_;
};

class HttpServer
{
public:
  HttpServer(asio::io_context & io, ArmBridge & bridge)
  : acceptor_(io), bridge_(bridge)
  {
    const tcp::endpoint endpoint(asio::ip::make_address("127.0.0.1"), bridge.port());
    acceptor_.open(endpoint.protocol());
    acceptor_.set_option(tcp::acceptor::reuse_address(true));
    acceptor_.bind(endpoint);
    acceptor_.listen();
    accept();
  }

private:
  void accept()
  {
    acceptor_.async_accept([this](beast::error_code error, tcp::socket socket) {
      if (!error) {
        std::make_shared<HttpSession>(std::move(socket), bridge_)->run();
      }
      if (error != asio::error::operation_aborted) {
        accept();
      }
    });
  }
  tcp::acceptor acceptor_;
  ArmBridge & bridge_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    asio::io_context io;
    auto bridge = std::make_shared<ArmBridge>(io);
    HttpServer server(io, *bridge);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(bridge);
    std::thread ros_thread([&]() {
      executor.spin();
      io.stop();
    });
    RCLCPP_INFO(bridge->get_logger(), "C++ arm bridge listening on 127.0.0.1:%d", bridge->port());
    try {
      io.run();
    } catch (...) {
      executor.cancel();
      ros_thread.join();
      throw;
    }
    executor.cancel();
    ros_thread.join();
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("chuyun_arm_bridge"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}
