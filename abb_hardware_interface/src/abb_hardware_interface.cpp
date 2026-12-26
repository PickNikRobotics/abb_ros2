// Copyright 2020 ROS2-Control Development Team
// Modifications Copyright 2022 PickNik Inc
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <abb_hardware_interface/abb_hardware_interface.hpp>
#include <abb_hardware_interface/utilities.hpp>

#include <algorithm>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;

namespace abb_hardware_interface
{
// A robot that is silent for this long may have been moved meanwhile, so the driver has to be started again. Shorter,
// and the pause between two EGMRunJoint instructions could count as a lost link.
static constexpr auto MAX_SILENCE = 500ms;
// About twelve messages of the robot. Each gets speed zero as the answer, in case one gets lost.
static constexpr auto TIME_TO_SEND_STOP = 50ms;
static const rclcpp::Logger LOGGER = rclcpp::get_logger("ABBSystemHardware");

// Commands the robot to stay where it says it is.
static void command_standstill(abb::robot::MotionData::MechanicalUnitGroup& group)
{
  for (auto& unit : group.units)
  {
    for (auto& joint : unit.joints)
    {
      joint.command.position = joint.state.position;
      joint.command.velocity = 0.0;
    }
  }
}

CallbackReturn ABBSystemHardware::on_init(const hardware_interface::HardwareInfo& info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  // Validate interfaces configured in ros2_control xacro.
  for (const hardware_interface::ComponentInfo& joint : info_.joints)
  {
    if (joint.command_interfaces.size() != 2)
    {
      RCLCPP_FATAL(LOGGER, "Joint '%s' has %zu command interfaces found. 2 expected.", joint.name.c_str(),
                   joint.command_interfaces.size());
      return CallbackReturn::ERROR;
    }

    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(LOGGER, "Joint '%s' have %s command interfaces found as first command interface. '%s' expected.",
                   joint.name.c_str(), joint.command_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION);
      return CallbackReturn::ERROR;
    }

    if (joint.command_interfaces[1].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(LOGGER, "Joint '%s' have %s command interfaces found as second command interface. '%s' expected.",
                   joint.name.c_str(), joint.command_interfaces[1].name.c_str(), hardware_interface::HW_IF_VELOCITY);
      return CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 2)
    {
      RCLCPP_FATAL(LOGGER, "Joint '%s' has %zu state interface. 2 expected.", joint.name.c_str(),
                   joint.state_interfaces.size());
      return CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(LOGGER, "Joint '%s' have %s state interface as first state interface. '%s' expected.",
                   joint.name.c_str(), joint.state_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION);
      return CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(LOGGER, "Joint '%s' have %s state interface as first state interface. '%s' expected.",
                   joint.name.c_str(), joint.state_interfaces[1].name.c_str(), hardware_interface::HW_IF_VELOCITY);
      return CallbackReturn::ERROR;
    }
  }

  // By default, construct the robot_controller_description_ by connecting to RWS.
  // If configure_via_rws is set to false, configure the robot_controller_description_
  // relying on joint information in the ros2_control xacro.
  const auto configure_it = info_.hardware_parameters.find("configure_via_rws");
  const bool configure_via_rws = configure_it == info_.hardware_parameters.end()                    ? true :
                                 configure_it->second == "false" || configure_it->second == "False" ? false :
                                                                                                      true;

  if (configure_via_rws)
  {
    RCLCPP_INFO_STREAM(LOGGER, "Generating robot controller description from RWS.");
    const auto rws_port = stoi(info_.hardware_parameters["rws_port"]);
    const auto rws_ip = info_.hardware_parameters["rws_ip"];

    if (rws_ip == "None")
    {
      RCLCPP_FATAL(LOGGER, "RWS IP not specified");
      return CallbackReturn::ERROR;
    }

    // Get robot controller description from RWS
    abb::robot::RWSManager rws_manager(rws_ip, rws_port, "Default User", "robotics");
    robot_controller_description_ = abb::robot::utilities::establishRWSConnection(rws_manager, "IRB1200", true);
  }
  else
  {
    RCLCPP_INFO_STREAM(LOGGER, "Generating robot controller description from HardwareInfo.");

    // Add header.
    auto header{ robot_controller_description_.mutable_header() };
    // Omnicore controllers have RobotWare version >=7.0.0.
    header->mutable_robot_ware_version()->set_major_number(7);
    header->mutable_robot_ware_version()->set_minor_number(3);
    header->mutable_robot_ware_version()->set_patch_number(2);

    // Add system indicators.
    auto system_indicators{ robot_controller_description_.mutable_system_indicators() };
    system_indicators->mutable_options()->set_egm(true);

    // Add single mechanical units group.
    auto mug{ robot_controller_description_.add_mechanical_units_groups() };
    mug->set_name("");

    // Add single robot to mechanical units group.
    auto robot{ mug->mutable_robot() };
    robot->set_type(abb::robot::MechanicalUnit_Type_TCP_ROBOT);
    robot->set_axes_total(info_.joints.size());
    robot->set_mode(abb::robot::MechanicalUnit_Mode_ACTIVATED);

    // Add joints to robot.
    for (std::size_t i = 0; i < info_.joints.size(); ++i)
    {
      const hardware_interface::ComponentInfo& joint = info_.joints[i];
      // We assume it's a revolute joint unless explicitly specified.
      // Check if a "type" key is present in joint.parameters with value other than "revolute"
      // as per sdformat conventions http://sdformat.org/spec?elem=joint.
      const auto type_it = joint.parameters.find("type");
      const bool is_revolute = type_it != joint.parameters.end() && type_it->second != "revolute" ? false : true;

      // Get the range of the joint from its command interfaces.
      for (const hardware_interface::InterfaceInfo& joint_info : joint.command_interfaces)
      {
        if (joint_info.name == hardware_interface::HW_IF_POSITION)
        {
          const double min = std::stod(joint_info.min);
          const double max = std::stod(joint_info.max);

          abb::robot::StandardizedJoint* p_joint = robot->add_standardized_joints();
          p_joint->set_standardized_name(joint.name);
          p_joint->set_rotating_move(is_revolute);
          p_joint->set_lower_joint_bound(min);
          p_joint->set_upper_joint_bound(max);

          RCLCPP_INFO(LOGGER, "Configured component %s of type %s with range [%.3f, %.3f]", joint.name.c_str(),
                      joint.type.c_str(), min, max);
          break;
        }
      }
    }
  }

  RCLCPP_INFO_STREAM(LOGGER, "Robot controller description:\n"
                                 << abb::robot::summaryText(robot_controller_description_));

  // Configure EGM
  RCLCPP_INFO(LOGGER, "Configuring EGM interface...");

  // Initialize motion data from robot controller description
  try
  {
    abb::robot::initializeMotionData(motion_data_, robot_controller_description_);
  }
  catch (...)
  {
    RCLCPP_ERROR_STREAM(LOGGER, "Failed to initialize motion data from robot controller description");
    return CallbackReturn::ERROR;
  }

  // Create channel configuration for each mechanical unit group
  for (const auto& group : robot_controller_description_.mechanical_units_groups())
  {
    try
    {
      const auto egm_port = stoi(info_.hardware_parameters[group.name() + "egm_port"]);
      const auto channel_configuration =
          abb::robot::EGMManager::ChannelConfiguration{ static_cast<uint16_t>(egm_port), group };
      channel_configurations_.emplace_back(channel_configuration);
      RCLCPP_INFO_STREAM(LOGGER,
                         "Configuring EGM for mechanical unit group " << group.name() << " on port " << egm_port);
    }
    catch (std::invalid_argument& e)
    {
      RCLCPP_FATAL_STREAM(LOGGER, "EGM port for mechanical unit group \"" << group.name()
                                                                          << "\" not specified in hardware parameters");
      return CallbackReturn::ERROR;
    }
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ABBSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (auto& group : motion_data_.groups)
  {
    for (auto& unit : group.units)
    {
      for (auto& joint : unit.joints)
      {
        // TODO(seng): Consider changing joint names in robot description to match what comes
        // from the ABB robot description to avoid needing to strip the prefix here
        const auto pos = joint.name.find("joint");
        const auto joint_name = joint.name.substr(pos);
        state_interfaces.emplace_back(
            hardware_interface::StateInterface(joint_name, hardware_interface::HW_IF_POSITION, &joint.state.position));
        state_interfaces.emplace_back(
            hardware_interface::StateInterface(joint_name, hardware_interface::HW_IF_VELOCITY, &joint.state.velocity));
      }
    }
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> ABBSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (auto& group : motion_data_.groups)
  {
    for (auto& unit : group.units)
    {
      for (auto& joint : unit.joints)
      {
        // TODO(seng): Consider changing joint names in robot description to match what comes
        // from the ABB robot description to avoid needing to strip the prefix here
        const auto pos = joint.name.find("joint");
        const auto joint_name = joint.name.substr(pos);
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            joint_name, hardware_interface::HW_IF_POSITION, &joint.command.position));
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            joint_name, hardware_interface::HW_IF_VELOCITY, &joint.command.velocity));
      }
    }
  }

  return command_interfaces;
}

CallbackReturn ABBSystemHardware::on_activate(const rclcpp_lifecycle::State& /* previous_state */)
{
  // A new link has no messages waiting from before, and no old command to answer with.
  egm_manager_.reset();
  last_heard_.assign(motion_data_.groups.size(), std::chrono::steady_clock::time_point());
  bool connected = false;
  RCLCPP_INFO(LOGGER, "Connecting to robot...");
  try
  {
    egm_manager_ = std::make_unique<abb::robot::EGMManager>(channel_configurations_);

    // While the driver waits for the others, each robot that sends is told to stay where it was first heard. Without an
    // answer, its messages would pile up. A copy, since a controller that was left on goes on writing its commands.
    auto stay = motion_data_;
    rclcpp::Clock clock(RCL_STEADY_TIME);
    const auto end = std::chrono::steady_clock::now() + connection_timeout_;
    while (!connected && rclcpp::ok() && std::chrono::steady_clock::now() < end)
    {
      RCLCPP_INFO_THROTTLE(LOGGER, clock, 1000, "Not connected to robot...");
      egm_manager_->waitForMessage(2);  // not a fixed pause, or a busy computer falls behind the robot
      egm_manager_->read(motion_data_);
      connected = true;
      bool any_new_message = false;
      for (std::size_t i = 0; i < motion_data_.groups.size(); ++i)
      {
        const auto& channel = motion_data_.groups[i].egm_channel_data;
        auto& last_channel = stay.groups[i].egm_channel_data;
        connected = connected && channel.is_active;
        if (channel.is_active &&
            channel.input.header().sequence_number() != last_channel.input.header().sequence_number())
        {
          const auto now = std::chrono::steady_clock::now();
          if (now - last_heard_[i] > MAX_SILENCE)
          {
            stay.groups[i] = motion_data_.groups[i];
            command_standstill(stay.groups[i]);
          }
          last_channel = channel;
          last_heard_[i] = now;
          any_new_message = true;
        }
      }
      // One answer per message: abb_libegm keeps a spare one, and a robot that comes back would get it.
      if (any_new_message && !connected)
      {
        egm_manager_->write(stay);
      }
    }
  }
  catch (const std::exception& e)  // for example, the port is taken, or an arm stands outside its joint limits
  {
    RCLCPP_ERROR(LOGGER, "EGM connection failed: %s", e.what());
  }

  if (!connected)
  {
    RCLCPP_ERROR(LOGGER, "Failed to connect to robot");
    egm_manager_.reset();
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(LOGGER, "Connected to robot");

  std::for_each(motion_data_.groups.begin(), motion_data_.groups.end(), command_standstill);
  last_heard_.assign(motion_data_.groups.size(), std::chrono::steady_clock::now());

  RCLCPP_INFO(LOGGER, "ros2_control hardware interface was successfully started!");

  return CallbackReturn::SUCCESS;
}

CallbackReturn ABBSystemHardware::on_deactivate(const rclcpp_lifecycle::State& /* previous_state */)
{
  stop_and_close_link();
  return CallbackReturn::SUCCESS;
}

CallbackReturn ABBSystemHardware::on_error(const rclcpp_lifecycle::State& /* previous_state */)
{
  stop_and_close_link();
  return CallbackReturn::SUCCESS;
}

void ABBSystemHardware::stop_and_close_link()
{
  if (!egm_manager_)
  {
    return;
  }

  // A copy, since a controller that was left on goes on writing its commands to motion_data_ meanwhile.
  auto stop = motion_data_;
  for (auto& group : stop.groups)
  {
    for (auto& unit : group.units)
    {
      for (auto& joint : unit.joints)
      {
        joint.command.velocity = 0.0;
        // After an error this can be the command that was refused. Written this way round, NaN counts as refused too.
        if (!(joint.command.position >= joint.lower_limit && joint.command.position <= joint.upper_limit))
        {
          joint.command.position = joint.state.position;
        }
      }
    }
  }

  // Once is not enough: EGMManager sends nothing if it got no new message in its last few reads.
  std::vector<bool> stop_sent(stop.groups.size(), false);
  try
  {
    const auto start = std::chrono::steady_clock::now();
    egm_manager_->read(stop);
    bool all_silent = true;
    for (std::size_t i = 0; i < stop.groups.size(); ++i)
    {
      all_silent = all_silent && !stop.groups[i].egm_channel_data.is_active && start - last_heard_[i] > MAX_SILENCE;
    }
    // If nobody is there to stop, the link closes at once: a robot that came back now would get the old command first.
    const auto end = all_silent ? start : start + TIME_TO_SEND_STOP;
    while (std::chrono::steady_clock::now() < end)
    {
      egm_manager_->read(stop);
      for (std::size_t i = 0; i < stop.groups.size(); ++i)
      {
        if (stop.groups[i].egm_channel_data.is_active && !stop_sent[i])
        {
          stop_sent[i] = true;
          if (start - last_heard_[i] > MAX_SILENCE)
          {
            command_standstill(stop.groups[i]);  // The robot is back, and may have been moved meanwhile.
          }
        }
      }
      egm_manager_->write(stop);
      std::this_thread::sleep_for(2ms);
    }
  }
  catch (const std::exception& e)  // for example, the arm stands outside its joint limits
  {
    RCLCPP_ERROR(LOGGER, "Cannot send speed zero: %s", e.what());
  }
  for (std::size_t i = 0; i < stop_sent.size(); ++i)
  {
    if (!stop_sent[i])
    {
      RCLCPP_WARN(LOGGER, "Speed zero was not sent to group '%s'", stop.groups[i].name.c_str());
    }
  }
  egm_manager_.reset();
}

return_type ABBSystemHardware::read(const rclcpp::Time& time, const rclcpp::Duration& period)
{
  if (!egm_manager_)
  {
    return return_type::OK;  // The driver is off. The joint states stay as last read.
  }
  egm_manager_->read(motion_data_);

  const auto now = std::chrono::steady_clock::now();
  for (std::size_t i = 0; i < motion_data_.groups.size(); ++i)
  {
    const auto& group = motion_data_.groups[i];
    if (group.egm_channel_data.is_active)
    {
      last_heard_[i] = now;
    }
    else if (now - last_heard_[i] > MAX_SILENCE)
    {
      RCLCPP_ERROR(LOGGER, "The robot stopped sending EGM messages (group '%s')", group.name.c_str());
      return return_type::ERROR;  // ros2_control then stops the controllers and calls on_error()
    }
  }
  return return_type::OK;
}

return_type ABBSystemHardware::write(const rclcpp::Time& time, const rclcpp::Duration& period)
{
  if (egm_manager_)
  {
    egm_manager_->write(motion_data_);
  }
  return return_type::OK;
}

}  // namespace abb_hardware_interface

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(abb_hardware_interface::ABBSystemHardware, hardware_interface::SystemInterface)
