// Protocol tests for the drive-daemon TCP client (QA audit #92).
//
// These run against an in-process fake daemon: no ROS, no hardware, no real
// CAN bus. They pin the bytes the client puts on the wire and the reply
// shapes it accepts, so a change to the daemon protocol cannot silently pass.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "valtoryn_diff_drive/drive_daemon_client.hpp"

namespace
{

/// Minimal one-connection TCP server speaking JSON lines.
class FakeDaemon
{
public:
  using Handler = std::function<std::string(const std::string &)>;

  explicit FakeDaemon(Handler handler)
  : handler_(std::move(handler))
  {
    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    EXPECT_GE(listen_fd_, 0);
    int one = 1;
    ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    EXPECT_EQ(::bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)), 0);
    EXPECT_EQ(::listen(listen_fd_, 1), 0);
    socklen_t len = sizeof(addr);
    EXPECT_EQ(::getsockname(listen_fd_, reinterpret_cast<sockaddr *>(&addr), &len), 0);
    port_ = ntohs(addr.sin_port);
    thread_ = std::thread([this]() {serve();});
  }

  ~FakeDaemon() {stop();}

  FakeDaemon(const FakeDaemon &) = delete;
  FakeDaemon & operator=(const FakeDaemon &) = delete;

  int port() const {return port_;}
  std::string url() const {return "tcp://127.0.0.1:" + std::to_string(port_);}
  std::vector<std::string> requests()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return requests_;
  }

  void stop()
  {
    if (stop_.exchange(true)) {
      return;
    }
    if (listen_fd_ >= 0) {
      ::shutdown(listen_fd_, SHUT_RDWR);
      ::close(listen_fd_);
      listen_fd_ = -1;
    }
    if (thread_.joinable()) {
      thread_.join();
    }
  }

private:
  void serve()
  {
    int client = ::accept(listen_fd_, nullptr, nullptr);
    if (client < 0) {
      return;
    }
    std::string buffer;
    char chunk[4096];
    while (!stop_) {
      ssize_t n = ::recv(client, chunk, sizeof(chunk), 0);
      if (n <= 0) {
        break;
      }
      buffer.append(chunk, static_cast<size_t>(n));
      size_t newline = std::string::npos;
      while ((newline = buffer.find('\n')) != std::string::npos) {
        std::string line = buffer.substr(0, newline);
        buffer.erase(0, newline + 1);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          requests_.push_back(line);
        }
        std::string reply = handler_(line);
        if (reply.empty()) {
          ::close(client);
          return;
        }
        reply += '\n';
        ::send(client, reply.data(), reply.size(), 0);
      }
    }
    ::close(client);
  }

  Handler handler_;
  int listen_fd_{-1};
  int port_{0};
  std::atomic<bool> stop_{false};
  std::thread thread_;
  std::mutex mutex_;
  std::vector<std::string> requests_;
};

const char * kTwoJointState =
  "{\"type\":\"state\",\"t\":1.5,\"enabled\":true,"
  "\"drives\":{"
  "\"left\":{\"position\":1.5,\"velocity\":2.5,\"state\":\"operation_enabled\",\"fault\":false},"
  "\"right\":{\"position\":-0.5,\"velocity\":-1.0,\"state\":\"operation_enabled\",\"fault\":false}}}";

class DriveDaemonClientTest : public ::testing::Test
{
protected:
  std::vector<std::string> names() const {return {"left", "right"};}
};

TEST_F(DriveDaemonClientTest, enable_returns_true_when_the_daemon_reports_enabled)
{
  FakeDaemon daemon([](const std::string &) {return std::string(kTwoJointState);});
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 500);
  EXPECT_TRUE(client.is_connected());
  EXPECT_TRUE(client.enable());
  ASSERT_EQ(daemon.requests().size(), 1u);
  EXPECT_EQ(daemon.requests()[0], "{\"type\":\"enable\"}");
}

TEST_F(DriveDaemonClientTest, enable_returns_false_when_the_daemon_reports_disabled)
{
  FakeDaemon daemon([](const std::string &) {
      return std::string(
        "{\"type\":\"state\",\"enabled\":false,\"drives\":{"
        "\"left\":{\"position\":0,\"velocity\":0},"
        "\"right\":{\"position\":0,\"velocity\":0}}}");
  });
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 500);
  EXPECT_FALSE(client.enable());
}

TEST_F(DriveDaemonClientTest, command_serializes_velocities_and_parses_feedback)
{
  FakeDaemon daemon([](const std::string &) {return std::string(kTwoJointState);});
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 500);

  std::vector<valtoryn_diff_drive::JointFeedback> feedback;
  ASSERT_TRUE(client.command(names(), {0.5, -0.25}, feedback));
  ASSERT_EQ(daemon.requests().size(), 1u);
  EXPECT_EQ(
    daemon.requests()[0],
    "{\"type\":\"command\",\"commands\":{\"left\":0.500000,\"right\":-0.250000}}");

  ASSERT_EQ(feedback.size(), 2u);
  EXPECT_DOUBLE_EQ(feedback[0].position, 1.5);
  EXPECT_DOUBLE_EQ(feedback[0].velocity, 2.5);
  EXPECT_EQ(feedback[0].state, "operation_enabled");
  EXPECT_FALSE(feedback[0].fault);
  EXPECT_DOUBLE_EQ(feedback[1].position, -0.5);
  EXPECT_DOUBLE_EQ(feedback[1].velocity, -1.0);
}

TEST_F(DriveDaemonClientTest, command_never_puts_a_non_finite_value_on_the_wire)
{
  FakeDaemon daemon([](const std::string &) {return std::string(kTwoJointState);});
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 500);

  std::vector<valtoryn_diff_drive::JointFeedback> feedback;
  const double nan = std::nan("");
  ASSERT_TRUE(client.command(names(), {nan, std::numeric_limits<double>::infinity()}, feedback));
  ASSERT_EQ(daemon.requests().size(), 1u);
  EXPECT_EQ(
    daemon.requests()[0],
    "{\"type\":\"command\",\"commands\":{\"left\":0.000000,\"right\":0.000000}}");
}

TEST_F(DriveDaemonClientTest, command_with_a_length_mismatch_sends_nothing)
{
  FakeDaemon daemon([](const std::string &) {return std::string(kTwoJointState);});
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 500);

  std::vector<valtoryn_diff_drive::JointFeedback> feedback;
  EXPECT_FALSE(client.command(names(), {0.5}, feedback));
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_TRUE(daemon.requests().empty());
}

TEST_F(DriveDaemonClientTest, read_state_requests_a_snapshot)
{
  FakeDaemon daemon([](const std::string &) {return std::string(kTwoJointState);});
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 500);

  std::vector<valtoryn_diff_drive::JointFeedback> feedback;
  ASSERT_TRUE(client.read_state(names(), feedback));
  ASSERT_EQ(daemon.requests().size(), 1u);
  EXPECT_EQ(daemon.requests()[0], "{\"type\":\"state\"}");
  EXPECT_EQ(feedback.size(), 2u);
}

TEST_F(DriveDaemonClientTest, malformed_reply_fails_closed)
{
  FakeDaemon daemon([](const std::string &) {return std::string("not json");});
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 500);
  std::vector<valtoryn_diff_drive::JointFeedback> feedback;
  EXPECT_FALSE(client.read_state(names(), feedback));
}

TEST_F(DriveDaemonClientTest, error_reply_type_fails_closed)
{
  FakeDaemon daemon([](const std::string &) {
      return std::string("{\"type\":\"error\",\"error\":\"unknown joint\"}");
  });
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 500);
  std::vector<valtoryn_diff_drive::JointFeedback> feedback;
  EXPECT_FALSE(client.read_state(names(), feedback));
}

TEST_F(DriveDaemonClientTest, a_missing_joint_in_the_reply_fails_closed)
{
  FakeDaemon daemon([](const std::string &) {
      return std::string(
        "{\"type\":\"state\",\"enabled\":true,\"drives\":{"
        "\"left\":{\"position\":0,\"velocity\":0}}}");
  });
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 500);
  std::vector<valtoryn_diff_drive::JointFeedback> feedback;
  EXPECT_FALSE(client.read_state(names(), feedback));
}

TEST_F(DriveDaemonClientTest, non_finite_feedback_fails_closed)
{
  FakeDaemon daemon([](const std::string &) {
      return std::string(
        "{\"type\":\"state\",\"drives\":{"
        "\"left\":{\"position\":1e999,\"velocity\":0},"
        "\"right\":{\"position\":0,\"velocity\":0}}}");
  });
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 500);
  std::vector<valtoryn_diff_drive::JointFeedback> feedback;
  EXPECT_FALSE(client.read_state(names(), feedback));
}

TEST_F(DriveDaemonClientTest, a_fault_flag_is_reported_to_the_caller)
{
  FakeDaemon daemon([](const std::string &) {
      return std::string(
        "{\"type\":\"state\",\"drives\":{"
        "\"left\":{\"position\":0,\"velocity\":0,\"state\":\"fault\",\"fault\":true},"
        "\"right\":{\"position\":0,\"velocity\":0,\"fault\":false}}}");
  });
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 500);
  std::vector<valtoryn_diff_drive::JointFeedback> feedback;
  ASSERT_TRUE(client.read_state(names(), feedback));
  EXPECT_TRUE(feedback[0].fault);
  EXPECT_FALSE(feedback[1].fault);
}

TEST_F(DriveDaemonClientTest, requests_before_connect_fail_instead_of_throwing)
{
  valtoryn_diff_drive::DriveDaemonClient client;
  EXPECT_FALSE(client.is_connected());
  std::vector<valtoryn_diff_drive::JointFeedback> feedback;
  EXPECT_FALSE(client.read_state(names(), feedback));
  EXPECT_FALSE(client.enable());
}

TEST_F(DriveDaemonClientTest, connecting_to_a_closed_port_throws)
{
  int port = 0;
  {
    FakeDaemon daemon([](const std::string &) {return std::string("");});
    port = daemon.port();
  }
  valtoryn_diff_drive::DriveDaemonClient client;
  EXPECT_THROW(client.connect("tcp://127.0.0.1:" + std::to_string(port), 200), std::exception);
}

TEST_F(DriveDaemonClientTest, a_dropped_connection_fails_the_next_request)
{
  FakeDaemon daemon([](const std::string &) {return std::string("");});
  valtoryn_diff_drive::DriveDaemonClient client;
  client.connect(daemon.url(), 200);
  std::vector<valtoryn_diff_drive::JointFeedback> feedback;
  EXPECT_FALSE(client.read_state(names(), feedback));
}

}  // namespace
