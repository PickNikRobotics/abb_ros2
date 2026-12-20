#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <future>
#include <limits>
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
constexpr double RAD = M_PI / 180.0;

/// The robot's side of EGM, reduced to one message at a time. It doesn't move by itself, and keeps the last answer.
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

  /// Sends the next message and waits for the answer. Returns false if none comes within 10 s.
  bool exchange()
  {
    const std::string status = "header { mtype: MSGTYPE_DATA } motorState { state: MOTORS_ON }"
                               "mciState { state: MCI_RUNNING } mciConvergenceMet: false "
                               "rapidExecState { state: RAPID_RUNNING }";
    const std::string pose = "{ joints { joints: [" + std::to_string(joint_1_) +
                             ", 20, -15, 10, 40, 25] }"
                             "  cartesian { pos { x: 0 y: 0 z: 0 } orient { u0: 1 u1: 0 u2: 0 u3: 0 } }"
                             "  time { sec: 0 usec: 0 } }";
    abb::egm::EgmRobot message;
    google::protobuf::TextFormat::ParseFromString(status + "feedBack " + pose + "planned " + pose, &message);
    message.mutable_header()->set_seqno(sequence_number_);
    message.mutable_header()->set_tm(4 * sequence_number_);
    ++sequence_number_;

    const std::string data = message.SerializeAsString();
    sendto(socket_, data.data(), data.size(), 0, reinterpret_cast<const sockaddr*>(&driver_), sizeof(driver_));
    pollfd answer{ socket_, POLLIN, 0 };
    char buffer[1024];
    if (poll(&answer, 1, 10000) != 1)
    {
      return false;
    }
    const auto size = recv(socket_, buffer, sizeof(buffer), 0);
    return size > 0 && answer_.ParseFromArray(buffer, size);
  }

  /// The robot's program starts again, after joint 1 was moved by hand.
  void startAgainAt(const double joint_1)
  {
    joint_1_ = joint_1;
    sequence_number_ = 0;
  }

  /// The position [deg] and the speed [deg/s] last asked of a joint.
  double position(const int joint) const
  {
    return answer_.planned().joints().joints(joint);
  }
  double speed(const int joint) const
  {
    return answer_.speedref().joints().joints(joint);
  }

private:
  const int socket_;
  sockaddr_in driver_{};
  unsigned int sequence_number_ = 1;
  double joint_1_ = 30.0;
  abb::egm::EgmSensor answer_;
};

class StopMotionTest : public testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);

    hardware_interface::HardwareInfo info;
    info.hardware_parameters = { { "configure_via_rws", "false" }, { "egm_port", std::to_string(robot_.port()) } };
    hardware_interface::InterfaceInfo position;
    position.name = hardware_interface::HW_IF_POSITION;
    position.min = "-3";
    position.max = "3";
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
    ASSERT_NO_FATAL_FAILURE(activate());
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
    for (int i = 0; activated_.wait_for(0s) != std::future_status::ready; ++i)
    {
      ASSERT_LT(i, 1000) << "The driver doesn't start";
      ASSERT_TRUE(robot_.exchange()) << "The driver doesn't answer";
    }
    ASSERT_EQ(activated_.get(), CallbackReturn::SUCCESS);
  }

  /// Commands joint 1 [deg, deg/s]. Each joint has a position and a velocity command.
  void command(const double position, const double speed)
  {
    ASSERT_TRUE(commands_.at(0).set_value(position * RAD));
    ASSERT_TRUE(commands_.at(1).set_value(speed * RAD));
  }

  /// One cycle of ros2_control, then the robot asks for its next command.
  void cycle()
  {
    hardware_.read(rclcpp::Time(), rclcpp::Duration(0, 4000000));
    hardware_.write(rclcpp::Time(), rclcpp::Duration(0, 4000000));
    ASSERT_TRUE(robot_.exchange()) << "The driver doesn't answer";
  }

  /// The robot keeps asking, while ros2_control writes nothing.
  void expectStandstillAt(const double position)
  {
    for (int i = 0; i < 5; ++i)
    {
      ASSERT_TRUE(robot_.exchange()) << "The driver doesn't answer";
      EXPECT_NEAR(robot_.position(0), position, 1e-9) << "answer " << i + 1;
      for (int joint = 0; joint < 6; ++joint)
      {
        EXPECT_EQ(robot_.speed(joint), 0.0) << "joint " << joint + 1 << ", answer " << i + 1;
      }
    }
  }

  FakeRobot robot_;
  ABBSystemHardware hardware_;
  std::vector<hardware_interface::CommandInterface> commands_;
  std::future<CallbackReturn> activated_;
};

TEST_F(StopMotionTest, SpeedIsZeroAfterDeactivation)
{
  command(30.0, 5.0);
  ASSERT_NO_FATAL_FAILURE(cycle());
  ASSERT_NEAR(robot_.speed(0), 5.0, 1e-9);

  EXPECT_EQ(hardware_.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  expectStandstillAt(30.0);
}

TEST_F(StopMotionTest, SpeedIsZeroAfterRefusedSpeed)
{
  command(30.0, 5.0);
  ASSERT_NO_FATAL_FAILURE(cycle());
  ASSERT_NEAR(robot_.speed(0), 5.0, 1e-9);

  command(30.0, std::numeric_limits<double>::quiet_NaN());
  EXPECT_THROW(hardware_.write(rclcpp::Time(), rclcpp::Duration(0, 4000000)), std::invalid_argument);
  EXPECT_EQ(hardware_.on_error(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  expectStandstillAt(30.0);
}

TEST_F(StopMotionTest, SpeedIsZeroAfterPositionBeyondLimit)
{
  command(31.0, 5.0);
  ASSERT_NO_FATAL_FAILURE(cycle());
  ASSERT_NEAR(robot_.speed(0), 5.0, 1e-9);

  command(180.0, 5.0);
  EXPECT_THROW(hardware_.write(rclcpp::Time(), rclcpp::Duration(0, 4000000)), std::out_of_range);
  EXPECT_EQ(hardware_.on_error(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  expectStandstillAt(31.0);
}

TEST_F(StopMotionTest, PositionStaysAsLastSentAfterDeactivation)
{
  command(31.0, 0.0);
  ASSERT_NO_FATAL_FAILURE(cycle());
  ASSERT_NEAR(robot_.position(0), 31.0, 1e-9);

  EXPECT_EQ(hardware_.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  expectStandstillAt(31.0);
}

TEST_F(StopMotionTest, StartsAgainWithoutOldSpeed)
{
  command(30.0, 5.0);
  ASSERT_NO_FATAL_FAILURE(cycle());
  EXPECT_EQ(hardware_.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  expectStandstillAt(30.0);

  ASSERT_NO_FATAL_FAILURE(activate());
  ASSERT_NO_FATAL_FAILURE(cycle());
  EXPECT_EQ(robot_.speed(0), 0.0);

  command(30.0, -5.0);
  ASSERT_NO_FATAL_FAILURE(cycle());
  EXPECT_NEAR(robot_.speed(0), -5.0, 1e-9);
}

TEST_F(StopMotionTest, OldPositionIsNotSentAfterNewStart)
{
  command(31.0, 5.0);
  ASSERT_NO_FATAL_FAILURE(cycle());
  EXPECT_EQ(hardware_.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  expectStandstillAt(31.0);

  robot_.startAgainAt(50.0);
  ASSERT_NO_FATAL_FAILURE(activate());
  // Off again before ros2_control wrote anything.
  EXPECT_EQ(hardware_.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  expectStandstillAt(50.0);
}
}  // namespace abb_hardware_interface
