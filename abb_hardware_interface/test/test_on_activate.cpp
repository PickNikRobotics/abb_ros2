#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <future>
#include <stdexcept>
#include <string>
#include <vector>

#include <google/protobuf/text_format.h>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <abb_hardware_interface/abb_hardware_interface.hpp>
#include <abb_libegm/egm.pb.h>

using namespace std::chrono_literals;

namespace abb_hardware_interface
{
/// The robot's side of EGM, reduced to one message at a time. It stands still.
class FakeRobot
{
public:
  FakeRobot() : socket_(socket(AF_INET, SOCK_DGRAM, 0))
  {
    // Borrow a free port for the driver to listen on.
    driver_.sin_family = AF_INET;
    driver_.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t size = sizeof(driver_);
    const int borrowed = socket(AF_INET, SOCK_DGRAM, 0);
    const bool ok = bind(borrowed, reinterpret_cast<sockaddr*>(&driver_), size) == 0 &&
                    getsockname(borrowed, reinterpret_cast<sockaddr*>(&driver_), &size) == 0;
    close(borrowed);
    if (!ok)
    {
      throw std::runtime_error("No free UDP port");
    }
  }

  ~FakeRobot()
  {
    close(socket_);
  }

  unsigned short port() const
  {
    return ntohs(driver_.sin_port);
  }

  /// Sends one message and waits for the answer. Returns false if none comes within 10 s.
  bool send(const unsigned int sequence_number)
  {
    const std::string status = "header { mtype: MSGTYPE_DATA } motorState { state: MOTORS_ON }"
                               "mciState { state: MCI_RUNNING } mciConvergenceMet: false "
                               "rapidExecState { state: RAPID_RUNNING }";
    const std::string pose = "{ joints { joints: [30, 20, -15, 10, 40, 25] }"
                             "  cartesian { pos { x: 0 y: 0 z: 0 } orient { u0: 1 u1: 0 u2: 0 u3: 0 } }"
                             "  time { sec: 0 usec: 0 } }";
    abb::egm::EgmRobot message;
    google::protobuf::TextFormat::ParseFromString(status + "feedBack " + pose + "planned " + pose, &message);
    message.mutable_header()->set_seqno(sequence_number);
    message.mutable_header()->set_tm(4 * sequence_number);

    const std::string data = message.SerializeAsString();
    sendto(socket_, data.data(), data.size(), 0, reinterpret_cast<const sockaddr*>(&driver_), sizeof(driver_));
    pollfd answer{ socket_, POLLIN, 0 };
    char buffer[1024];
    return poll(&answer, 1, 10000) == 1 && recv(socket_, buffer, sizeof(buffer), 0) > 0;
  }

private:
  const int socket_;
  sockaddr_in driver_{};
};

class OnActivateTest : public testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);

    hardware_interface::HardwareInfo info;
    info.hardware_parameters = { { "configure_via_rws", "false" }, { "egm_port", std::to_string(robot_.port()) } };
    hardware_interface::InterfaceInfo position;
    position.name = hardware_interface::HW_IF_POSITION;
    position.min = "-6.28";
    position.max = "6.28";
    hardware_interface::InterfaceInfo velocity;
    velocity.name = hardware_interface::HW_IF_VELOCITY;
    for (int i = 1; i <= 6; ++i)
    {
      hardware_interface::ComponentInfo joint;
      joint.name = "joint_" + std::to_string(i);
      joint.command_interfaces = { position, velocity };
      joint.state_interfaces = { position, velocity };
      info.joints.push_back(joint);
    }
    ASSERT_EQ(hardware_.on_init(info), CallbackReturn::SUCCESS);
    commands_ = hardware_.export_command_interfaces();
  }

  void TearDown() override
  {
    // Also ends an on_activate() that a failed test left waiting.
    if (rclcpp::ok())
    {
      rclcpp::shutdown();
    }
  }

  void activate()
  {
    activated_ = std::async(std::launch::async, [this] { return hardware_.on_activate(rclcpp_lifecycle::State()); });
  }

  bool isActivationOver(const std::chrono::milliseconds timeout = 0ms) const
  {
    return activated_.wait_for(timeout) == std::future_status::ready;
  }

  /// Sends messages until on_activate() returns. With step 0 they all carry the same number.
  void sendUntilActivationIsOver(const unsigned int first_number, const unsigned int step)
  {
    for (unsigned int i = 0; !isActivationOver(); ++i)
    {
      ASSERT_TRUE(robot_.send(first_number + i * step)) << "The driver doesn't answer";
      ASSERT_LT(i, 1000u) << "The driver neither starts nor gives up";
    }
  }

  void expectCommandsWhereRobotStands() const
  {
    const std::vector<double> joints{ 30, 20, -15, 10, 40, 25 };
    for (size_t i = 0; i < joints.size(); ++i)
    {
      // Each joint has a position and a velocity command.
      EXPECT_NEAR(commands_.at(2 * i).get_optional().value(), joints[i] * M_PI / 180.0, 1e-9) << "joint " << i + 1;
      EXPECT_EQ(commands_.at(2 * i + 1).get_optional().value(), 0.0) << "joint " << i + 1;
    }
  }

  FakeRobot robot_;
  ABBSystemHardware hardware_;
  std::vector<hardware_interface::CommandInterface> commands_;
  std::future<CallbackReturn> activated_;
};

TEST_F(OnActivateTest, WaitsForNextMessageAfterNumberZero)
{
  activate();
  // Repeat message 0 for long enough that on_activate() has heard it, but less often than it tries to connect.
  for (int i = 0; i < 50; ++i)
  {
    ASSERT_TRUE(robot_.send(0)) << "The driver doesn't answer";
    ASSERT_FALSE(isActivationOver()) << "The driver started on message 0";
  }

  ASSERT_NO_FATAL_FAILURE(sendUntilActivationIsOver(1, 1));
  EXPECT_EQ(activated_.get(), CallbackReturn::SUCCESS);
  expectCommandsWhereRobotStands();
}

TEST_F(OnActivateTest, StartsWhenFirstNumberIsNotZero)
{
  activate();
  ASSERT_NO_FATAL_FAILURE(sendUntilActivationIsOver(1, 1));
  EXPECT_EQ(activated_.get(), CallbackReturn::SUCCESS);
  expectCommandsWhereRobotStands();
}

TEST_F(OnActivateTest, FailsWithoutReading)
{
  activate();
  ASSERT_NO_FATAL_FAILURE(sendUntilActivationIsOver(0, 0));
  EXPECT_EQ(activated_.get(), CallbackReturn::ERROR);
}

TEST_F(OnActivateTest, FailsWhenShutDownWhileWaiting)
{
  activate();
  EXPECT_FALSE(isActivationOver(100ms));
  rclcpp::shutdown();
  ASSERT_TRUE(isActivationOver(10s)) << "The driver still waits after a shutdown";
  EXPECT_EQ(activated_.get(), CallbackReturn::ERROR);
}
}  // namespace abb_hardware_interface
