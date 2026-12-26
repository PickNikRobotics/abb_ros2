#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <google/protobuf/text_format.h>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <abb_hardware_interface/abb_hardware_interface.hpp>
#include <abb_libegm/egm.pb.h>

using namespace std::chrono_literals;

namespace abb_hardware_interface
{
/// The robot's side of EGM: one message every 4 ms, whoever listens. It moves only when told to with moveJoint1To().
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
    stop();
    close(socket_);
  }

  unsigned short port() const
  {
    return ntohs(driver_.sin_port);
  }

  /// Sends from now on. The message numbers go up by `step` from `first_number`.
  void start(const unsigned int first_number, const unsigned int step = 1)
  {
    number_ = first_number;
    sending_ = true;
    thread_ = std::thread([this, step] {
      for (auto next = std::chrono::steady_clock::now(); sending_; number_ += step)
      {
        post();
        listenUntil(next += 4ms);
      }
    });
  }

  /// Falls silent. Returns the number of the message that would have come next.
  unsigned int stop()
  {
    sending_ = false;
    if (thread_.joinable())
    {
      thread_.join();
    }
    listenUntil(std::chrono::steady_clock::now() + 50ms);  // abb_libegm can take 24 ms to answer a message
    return number_;
  }

  void moveJoint1To(const double position)
  {
    joint_1_ = position;
  }

  /// Everything it was asked since the last call.
  std::vector<abb::egm::EgmSensor> takeAnswers()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    return std::exchange(answers_, {});
  }

private:
  void post()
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
    message.mutable_header()->set_seqno(number_);
    message.mutable_header()->set_tm(4 * number_);

    const std::string data = message.SerializeAsString();
    sendto(socket_, data.data(), data.size(), 0, reinterpret_cast<const sockaddr*>(&driver_), sizeof(driver_));
  }

  void listenUntil(const std::chrono::steady_clock::time_point end)
  {
    using std::chrono::ceil;
    using std::chrono::milliseconds;
    pollfd waiting{ socket_, POLLIN, 0 };
    char buffer[1024];
    for (auto left = 1ms; left > 0ms; left = ceil<milliseconds>(end - std::chrono::steady_clock::now()))
    {
      abb::egm::EgmSensor answer;
      if (poll(&waiting, 1, static_cast<int>(left.count())) == 1 &&
          answer.ParseFromArray(buffer, recv(socket_, buffer, sizeof(buffer), 0)))
      {
        const std::lock_guard<std::mutex> lock(mutex_);
        answers_.push_back(answer);
      }
    }
  }

  const int socket_;
  sockaddr_in driver_{};
  std::atomic<double> joint_1_{ 30.0 };
  std::atomic<unsigned int> number_{ 0 };
  std::atomic<bool> sending_{ false };
  std::thread thread_;
  std::mutex mutex_;
  std::vector<abb::egm::EgmSensor> answers_;
};

class TestHardware : public ABBSystemHardware
{
public:
  using ABBSystemHardware::connection_timeout_;

  /// Adds a second robot like the first. The driver itself learns of one only from the robot's web service.
  void addRobot(const std::string& name, const unsigned short port)
  {
    auto group = robot_controller_description_.mechanical_units_groups(0);
    group.set_name(name);
    *robot_controller_description_.add_mechanical_units_groups() = group;
    motion_data_ = abb::robot::MotionData();
    abb::robot::initializeMotionData(motion_data_, robot_controller_description_);
    channel_configurations_.push_back({ port, group });
  }
};

class StartAndStopTest : public testing::Test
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
  }

  void TearDown() override
  {
    // Also ends an on_activate() that a failed test left waiting.
    if (rclcpp::ok())
    {
      rclcpp::shutdown();
    }
  }

  CallbackReturn activate()
  {
    return hardware_.on_activate(rclcpp_lifecycle::State());
  }

  CallbackReturn deactivate()
  {
    return hardware_.on_deactivate(rclcpp_lifecycle::State());
  }

  /// Commands joint 1 [deg, deg/s]. Each joint has a position and a velocity command.
  void command(const double position, const double speed)
  {
    ASSERT_TRUE(commands_.at(0).set_value(position * RAD));
    ASSERT_TRUE(commands_.at(1).set_value(speed * RAD));
  }

  return_type read()
  {
    return hardware_.read(rclcpp::Time(), PERIOD);
  }

  /// ros2_control's loop for an active driver.
  void loopFor(const std::chrono::milliseconds time)
  {
    for (const auto end = std::chrono::steady_clock::now() + time; std::chrono::steady_clock::now() < end;)
    {
      ASSERT_EQ(read(), return_type::OK);
      ASSERT_EQ(hardware_.write(rclcpp::Time(), PERIOD), return_type::OK);
      std::this_thread::sleep_for(4ms);
    }
  }

  /// Runs the loop until a command is refused. While the robot isn't heard, commands are neither sent nor checked.
  template <class Exception>
  bool isRefused()
  {
    for (int i = 0; i < 500; ++i)
    {
      try
      {
        read();
        hardware_.write(rclcpp::Time(), PERIOD);
      }
      catch (const Exception&)
      {
        return true;
      }
      std::this_thread::sleep_for(4ms);
    }
    return false;
  }

  /// Runs the loop's reads until the driver says that the robot is silent.
  bool isLost()
  {
    for (int i = 0; i < 500; ++i)
    {
      if (read() == return_type::ERROR)
      {
        return true;
      }
      std::this_thread::sleep_for(4ms);
    }
    return false;
  }

  void expectCommandsAt(const double joint_1, const size_t robot = 0) const
  {
    const std::vector<double> joints{ joint_1, 20, -15, 10, 40, 25 };
    for (size_t i = 0; i < joints.size(); ++i)
    {
      const size_t first = 2 * (joints.size() * robot + i);
      EXPECT_NEAR(commands_.at(first).get_optional().value(), joints[i] * RAD, 1e-9) << "joint " << i + 1;
      EXPECT_EQ(commands_.at(first + 1).get_optional().value(), 0.0) << "joint " << i + 1;
    }
  }

  /// Starts the driver and moves joint 1 with 5 deg/s, so that the robot has heard a speed.
  void startAndMoveTo(const double position)
  {
    robot_.start(1);
    ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
    ASSERT_NO_FATAL_FAILURE(command(position, 5.0));
    double speed = 0.0;
    for (int i = 0; i < 20 && speed == 0.0; ++i)
    {
      ASSERT_NO_FATAL_FAILURE(loopFor(100ms));
      const auto answers = robot_.takeAnswers();
      speed = answers.empty() ? 0.0 : answers.back().speedref().joints().joints(0);
    }
    ASSERT_NEAR(speed, 5.0, 1e-9);
  }

  /// After the driver was switched off: speed zero at `position`, then silence.
  void expectStopThenSilence(const double position)
  {
    expectStopThenSilence(position, robot_);
  }

  void expectStopThenSilence(const double position, FakeRobot& robot)
  {
    std::this_thread::sleep_for(LATE);
    const auto answers = robot.takeAnswers();
    size_t stops = 0;
    for (const auto& answer : answers)
    {
      const bool stop = answer.speedref().joints().joints(0) == 0.0;
      ASSERT_TRUE(stop || stops == 0) << "A speed after the stop";
      if (stop)
      {
        ++stops;
        EXPECT_NEAR(answer.planned().joints().joints(0), position, 1e-9);
      }
    }
    EXPECT_GT(stops, 0u) << "It was not told to stop";

    for (int i = 0; i < 50; ++i)
    {
      EXPECT_EQ(read(), return_type::OK);
      std::this_thread::sleep_for(4ms);
    }
    EXPECT_TRUE(robot.takeAnswers().empty()) << "The driver answers while it is off";
  }

  /// Everything a robot was told since the last call: to stay at `position`.
  static void expectToldToStayAt(const double position, FakeRobot& robot)
  {
    const auto answers = robot.takeAnswers();
    EXPECT_FALSE(answers.empty());
    for (const auto& answer : answers)
    {
      ASSERT_NEAR(answer.planned().joints().joints(0), position, 1e-9);
      ASSERT_EQ(answer.speedref().joints().joints(0), 0.0);
    }
  }

  static constexpr double RAD = M_PI / 180.0;
  static constexpr auto LATE = 100ms;  // for messages that are still on their way
  const rclcpp::Duration PERIOD{ 0, 4000000 };

  FakeRobot robot_;
  TestHardware hardware_;
  std::vector<hardware_interface::CommandInterface> commands_;
};

TEST_F(StartAndStopTest, StartsAtTheReadingWhenTheFirstNumberIsZero)
{
  auto activated = std::async(std::launch::async, [this] { return activate(); });
  EXPECT_EQ(activated.wait_for(600ms), std::future_status::timeout);
  robot_.start(0);
  EXPECT_EQ(activated.get(), CallbackReturn::SUCCESS);
  expectCommandsAt(30.0);
}

TEST_F(StartAndStopTest, FailsWhenEveryMessageHasNumberZero)
{
  hardware_.connection_timeout_ = 2s;
  robot_.start(0, 0);
  EXPECT_EQ(activate(), CallbackReturn::ERROR);
}

TEST_F(StartAndStopTest, FailsWhenShutDownWhileWaiting)
{
  auto activated = std::async(std::launch::async, [this] { return activate(); });
  EXPECT_EQ(activated.wait_for(100ms), std::future_status::timeout);
  rclcpp::shutdown();
  ASSERT_EQ(activated.wait_for(10s), std::future_status::ready) << "The driver still waits after a shutdown";
  EXPECT_EQ(activated.get(), CallbackReturn::ERROR);
}

TEST_F(StartAndStopTest, DoesNotAnswerBeforeTheFirstStart)
{
  robot_.start(1);
  EXPECT_EQ(read(), return_type::OK);
  EXPECT_EQ(hardware_.write(rclcpp::Time(), PERIOD), return_type::OK);
  std::this_thread::sleep_for(100ms);
  EXPECT_TRUE(robot_.takeAnswers().empty());
}

TEST_F(StartAndStopTest, StopsAndFallsSilentWhenDeactivated)
{
  ASSERT_NO_FATAL_FAILURE(startAndMoveTo(35.0));
  EXPECT_EQ(deactivate(), CallbackReturn::SUCCESS);
  expectStopThenSilence(35.0);
}

TEST_F(StartAndStopTest, StopsWhileAControllerGoesOnCommanding)
{
  ASSERT_NO_FATAL_FAILURE(startAndMoveTo(35.0));
  std::atomic<bool> on{ true };
  std::thread controller([&] {
    while (on)
    {
      command(35.0, 5.0);
      std::this_thread::sleep_for(1ms);
    }
  });
  EXPECT_EQ(deactivate(), CallbackReturn::SUCCESS);
  on = false;
  controller.join();
  expectStopThenSilence(35.0);
}

TEST_F(StartAndStopTest, StopsAndFallsSilentAfterRefusedSpeed)
{
  ASSERT_NO_FATAL_FAILURE(startAndMoveTo(35.0));
  command(35.0, std::numeric_limits<double>::quiet_NaN());
  EXPECT_TRUE(isRefused<std::invalid_argument>());
  EXPECT_EQ(hardware_.on_error(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  expectStopThenSilence(35.0);
}

TEST_F(StartAndStopTest, StopsWhereTheArmStandsAfterRefusedPosition)
{
  for (const double refused : { 180.0, std::numeric_limits<double>::quiet_NaN() })
  {
    ASSERT_NO_FATAL_FAILURE(startAndMoveTo(35.0));
    command(refused, 5.0);
    EXPECT_TRUE(isRefused<std::logic_error>());
    EXPECT_EQ(hardware_.on_error(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    expectStopThenSilence(30.0);
    robot_.stop();
  }
}

TEST_F(StartAndStopTest, FallsSilentWhenTheArmIsOutsideItsLimits)
{
  robot_.moveJoint1To(200.0);
  robot_.start(1);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  EXPECT_TRUE(isRefused<std::out_of_range>());
  EXPECT_EQ(hardware_.on_error(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  std::this_thread::sleep_for(LATE);
  robot_.takeAnswers();
  std::this_thread::sleep_for(100ms);
  EXPECT_TRUE(robot_.takeAnswers().empty()) << "The driver answers while it is off";

  // Back within its limits, it starts like any other.
  robot_.moveJoint1To(40.0);
  std::this_thread::sleep_for(LATE);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  expectCommandsAt(40.0);
  EXPECT_NO_FATAL_FAILURE(loopFor(50ms));
}

TEST_F(StartAndStopTest, SecondStartUsesNewReading)
{
  ASSERT_NO_FATAL_FAILURE(startAndMoveTo(35.0));
  EXPECT_EQ(deactivate(), CallbackReturn::SUCCESS);
  // The robot goes on sending, and the arm is moved just before the second start.
  std::this_thread::sleep_for(1s);
  robot_.moveJoint1To(50.0);
  std::this_thread::sleep_for(LATE);
  robot_.takeAnswers();

  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  expectCommandsAt(50.0);
  ASSERT_NO_FATAL_FAILURE(loopFor(100ms));
  expectToldToStayAt(50.0, robot_);
}

TEST_F(StartAndStopTest, SwitchedOffRightAfterSecondStart)
{
  ASSERT_NO_FATAL_FAILURE(startAndMoveTo(35.0));
  EXPECT_EQ(deactivate(), CallbackReturn::SUCCESS);
  robot_.stop();
  robot_.takeAnswers();
  robot_.moveJoint1To(50.0);
  robot_.start(0);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  EXPECT_EQ(deactivate(), CallbackReturn::SUCCESS);
  expectStopThenSilence(50.0);
}

TEST_F(StartAndStopTest, SilentRobotIsNotSentBack)
{
  // The robot's message numbers go on, or start over.
  for (const bool goes_on : { true, false })
  {
    ASSERT_NO_FATAL_FAILURE(startAndMoveTo(35.0));
    const unsigned int next = robot_.stop();
    robot_.takeAnswers();
    EXPECT_NO_FATAL_FAILURE(loopFor(300ms)) << "A short pause is allowed";
    EXPECT_TRUE(isLost());
    EXPECT_EQ(hardware_.on_error(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);

    robot_.stop();  // hears what was still on its way
    robot_.takeAnswers();
    robot_.moveJoint1To(50.0);
    robot_.start(goes_on ? next : 0);
    std::this_thread::sleep_for(100ms);
    EXPECT_TRUE(robot_.takeAnswers().empty()) << "The driver answers while it is off";

    ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
    expectCommandsAt(50.0);
    EXPECT_EQ(deactivate(), CallbackReturn::SUCCESS);
    expectStopThenSilence(50.0);
    robot_.stop();
    robot_.moveJoint1To(30.0);
  }
}

TEST_F(StartAndStopTest, RobotThatReturnsDuringTheStopIsNotSentBack)
{
  // Several tries: on a busy computer the robot can come back before the driver gives up on it, or later than a stop takes.
  bool answered = true;
  for (int i = 0; answered && i < 5; ++i)
  {
    ASSERT_NO_FATAL_FAILURE(startAndMoveTo(35.0));
    const unsigned int next = robot_.stop();
    EXPECT_TRUE(isLost());
    robot_.stop();  // hears what was still on its way
    robot_.takeAnswers();
    robot_.moveJoint1To(50.0);

    const auto lost = std::chrono::steady_clock::now();
    auto stopped = std::async(std::launch::async, [this] { return hardware_.on_error(rclcpp_lifecycle::State()); });
    std::this_thread::sleep_for(10ms);
    robot_.start(next);
    const bool in_time = std::chrono::steady_clock::now() - lost < 50ms;
    EXPECT_EQ(stopped.get(), CallbackReturn::SUCCESS);
    std::this_thread::sleep_for(LATE);
    answered = !in_time || !robot_.takeAnswers().empty();
    robot_.stop();
    robot_.moveJoint1To(30.0);
  }
  EXPECT_FALSE(answered) << "The driver answers a robot that it has given up on";
}

TEST_F(StartAndStopTest, StopsARobotThatMovesWhileTheLoopStandsStill)
{
  // The loop heard the robot to the end, or the robot was just making a short pause.
  for (const bool pause : { false, true })
  {
    ASSERT_NO_FATAL_FAILURE(startAndMoveTo(35.0));
    const unsigned int next = pause ? robot_.stop() : 0;
    ASSERT_NO_FATAL_FAILURE(loopFor(100ms));
    robot_.moveJoint1To(40.0);
    if (pause)
    {
      robot_.start(next);
    }
    std::this_thread::sleep_for(700ms);
    robot_.takeAnswers();
    EXPECT_EQ(deactivate(), CallbackReturn::SUCCESS);
    robot_.stop();
    // Only the speed: the driver's reading can be an old one, since the messages piled up meanwhile.
    const auto answers = robot_.takeAnswers();
    ASSERT_FALSE(answers.empty()) << "It was not told to stop";
    EXPECT_EQ(answers.back().speedref().joints().joints(0), 0.0);
    robot_.moveJoint1To(30.0);
  }
}

/// Two robots on one driver, each with a link of its own.
class TwoRobotsTest : public StartAndStopTest
{
protected:
  void SetUp() override
  {
    ASSERT_NO_FATAL_FAILURE(StartAndStopTest::SetUp());
    hardware_.addRobot("second", second_.port());
    commands_ = hardware_.export_command_interfaces();
    second_.moveJoint1To(10.0);
  }

  std::future<CallbackReturn> activateMeanwhile()
  {
    return std::async(std::launch::async, [this] { return activate(); });
  }

  FakeRobot second_;
};

TEST_F(TwoRobotsTest, WaitsForTheSecondRobotAndSendsNeitherBack)
{
  robot_.start(1);
  auto activated = activateMeanwhile();
  EXPECT_EQ(activated.wait_for(5s), std::future_status::timeout);

  second_.start(1);
  ASSERT_EQ(activated.get(), CallbackReturn::SUCCESS);
  expectCommandsAt(30.0, 0);
  expectCommandsAt(10.0, 1);
  ASSERT_NO_FATAL_FAILURE(loopFor(100ms));
  expectToldToStayAt(30.0, robot_);
  expectToldToStayAt(10.0, second_);

  EXPECT_EQ(deactivate(), CallbackReturn::SUCCESS);
  expectStopThenSilence(30.0, robot_);
  expectStopThenSilence(10.0, second_);
}

TEST_F(TwoRobotsTest, RobotThatReturnsDuringTheWaitIsNotSentBack)
{
  robot_.start(1);
  auto activated = activateMeanwhile();
  std::this_thread::sleep_for(LATE);

  // Several tries: when the computer is too busy to answer within 24 ms, abb_libegm answers with the old command.
  bool sent_back = true;
  for (double place = 40.0; sent_back && place < 90.0; place += 10.0)
  {
    const unsigned int next = robot_.stop();
    robot_.takeAnswers();
    robot_.moveJoint1To(place);
    std::this_thread::sleep_for(700ms);
    robot_.start(next);
    std::this_thread::sleep_for(LATE);
    const auto answers = robot_.takeAnswers();
    sent_back = answers.empty() || std::any_of(answers.begin(), answers.end(), [place](const auto& answer) {
                  return std::abs(answer.planned().joints().joints(0) - place) > 1e-9;
                });
  }
  EXPECT_FALSE(sent_back);

  second_.start(1);
  EXPECT_EQ(activated.get(), CallbackReturn::SUCCESS);
}

TEST_F(TwoRobotsTest, StartsAtNewReadingsOfBoth)
{
  robot_.start(1);
  auto activated = activateMeanwhile();
  std::this_thread::sleep_for(1s);
  robot_.moveJoint1To(50.0);
  std::this_thread::sleep_for(LATE);
  second_.start(1);
  ASSERT_EQ(activated.get(), CallbackReturn::SUCCESS);
  expectCommandsAt(50.0, 0);
  expectCommandsAt(10.0, 1);
}

TEST_F(TwoRobotsTest, FailsWhenTheSecondRobotNeverComes)
{
  // An earlier session, which left a command behind.
  robot_.start(1);
  second_.start(1);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  EXPECT_EQ(deactivate(), CallbackReturn::SUCCESS);
  second_.stop();
  robot_.moveJoint1To(40.0);
  std::this_thread::sleep_for(LATE);
  robot_.takeAnswers();

  hardware_.connection_timeout_ = 1s;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(activate(), CallbackReturn::ERROR);
  EXPECT_GE(std::chrono::steady_clock::now() - start, 1s);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 3s);
  std::this_thread::sleep_for(LATE);
  expectToldToStayAt(40.0, robot_);
  std::this_thread::sleep_for(LATE);
  EXPECT_TRUE(robot_.takeAnswers().empty()) << "The driver answers while it is off";

  robot_.moveJoint1To(50.0);
  second_.start(1);
  std::this_thread::sleep_for(LATE);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  expectCommandsAt(50.0, 0);
  expectCommandsAt(10.0, 1);
}

TEST_F(TwoRobotsTest, WaitsWhileAControllerGoesOnCommanding)
{
  std::atomic<bool> on{ true };
  std::thread controller([&] {
    while (on)
    {
      command(35.0, 5.0);
      std::this_thread::sleep_for(1ms);
    }
  });
  hardware_.connection_timeout_ = 500ms;
  robot_.start(1);
  EXPECT_EQ(activate(), CallbackReturn::ERROR);
  on = false;
  controller.join();
  std::this_thread::sleep_for(LATE);
  expectToldToStayAt(30.0, robot_);
}

TEST_F(TwoRobotsTest, FallsSilentWhenAnArmIsOutsideItsLimitsDuringTheWait)
{
  robot_.moveJoint1To(200.0);
  robot_.start(1);
  EXPECT_EQ(activate(), CallbackReturn::ERROR);
  std::this_thread::sleep_for(LATE);
  robot_.takeAnswers();
  std::this_thread::sleep_for(LATE);
  EXPECT_TRUE(robot_.takeAnswers().empty()) << "The driver answers while it is off";
}

TEST_F(TwoRobotsTest, OneSilentRobotStopsBoth)
{
  robot_.start(1);
  second_.start(1);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  ASSERT_NO_FATAL_FAILURE(command(35.0, 5.0));
  ASSERT_NO_FATAL_FAILURE(loopFor(100ms));
  second_.stop();
  EXPECT_TRUE(isLost());
  EXPECT_EQ(hardware_.on_error(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  std::this_thread::sleep_for(LATE);
  const auto answers = robot_.takeAnswers();
  ASSERT_FALSE(answers.empty());
  EXPECT_EQ(answers.back().speedref().joints().joints(0), 0.0);
  std::this_thread::sleep_for(LATE);
  EXPECT_TRUE(robot_.takeAnswers().empty()) << "The driver answers while it is off";
}
}  // namespace abb_hardware_interface
