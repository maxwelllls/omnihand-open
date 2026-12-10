#include "omnihand_driver_ros2/omnihand_canfd_hardware.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cctype>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include "hardware_interface/handle.hpp"
#include "kinematics_solver/kinematics_solver.h"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

constexpr std::size_t kActiveJointCount = 10U;
constexpr std::size_t kTotalJointCount = 16U;
constexpr std::size_t FRAME_BUFFER_SIZE = 32U;

constexpr uint8_t kCmdEnable = 0x01U;
constexpr uint8_t kCmdGetEnable = 0x02U;
constexpr uint8_t kCmdSetAllPosition = 0x08U;
constexpr uint8_t kCmdGetAllPosition = 0x09U;
constexpr uint8_t kCmdGetCurrent = 0x0AU;
constexpr uint8_t kCmdGetVelocity = 0x0BU;
constexpr uint8_t kCmdGetTemperature = 0x0CU;
constexpr uint8_t kCmdGetError = 0x0DU;
constexpr uint8_t kCmdClearError = 0x0EU;
constexpr uint8_t kCmdSetAllMixed = 0x32U;
constexpr uint8_t kCmdSetControlSource = 0x80U;
constexpr uint8_t kCmdSetPureForce = 0x89U;

constexpr uint8_t kOperationModeInit = 0U;
constexpr uint8_t kOperationModePosition = 8U;
constexpr uint8_t kOperationModeVelocity = 9U;
constexpr uint8_t kOperationModeTorque = 10U;

constexpr uint16_t kStatusWordFault = 0x0008U;
constexpr uint16_t kStatusWordReady = 0x0021U;
constexpr uint16_t kStatusWordOperationEnabled = 0x0027U;

constexpr uint8_t kSdkMsgControlMode = 0x10U;
constexpr uint8_t kSdkMsgTorque = 0x11U;
constexpr uint8_t kSdkMsgVelocity = 0x12U;
constexpr uint8_t kSdkMsgPosition = 0x13U;
constexpr uint8_t kSdkMsgMixed = 0x14U;
constexpr uint8_t kSdkMsgError = 0x20U;
constexpr uint8_t kSdkMsgTemperature = 0x21U;
constexpr uint8_t kSdkMsgCurrent = 0x22U;

constexpr uint8_t kSdkControlPosition = 0U;
constexpr uint8_t kSdkControlVelocity = 2U;
constexpr uint8_t kSdkControlTorque = 3U;

const std::array<uint8_t, kActiveJointCount> kActiveAxisToAllJoint = {
  1U, 2U, 3U, 6U, 7U, 9U, 11U, 12U, 14U, 15U};

std::string to_lower(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

template<typename T>
T clamp_numeric(T value, T low, T high)
{
  return std::min(std::max(value, low), high);
}

}  // namespace

namespace omnihand_driver_ros2
{

OmniHandCanfdHardware::OmniHandCanfdHardware() = default;

OmniHandCanfdHardware::~OmniHandCanfdHardware()
{
  close_socket();
}

hardware_interface::CallbackReturn OmniHandCanfdHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (!parse_parameters()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  try {
    kinematics_ = std::make_unique<OmnihandCtrl>(left_hand_);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_), "Failed to initialize OmniHand kinematics: %s",
      ex.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (!configure_joints()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  initialize_commands_from_state();
  refresh_status_words();
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool OmniHandCanfdHardware::parse_parameters()
{
  try {
    const auto & params = info_.hardware_parameters;

    if (params.count("protocol") > 0U) {
      const auto protocol = to_lower(params.at("protocol"));
      if (protocol == "native" || protocol == "cmd" || protocol == "manual") {
        protocol_ = Protocol::kNativeCmd;
      } else if (protocol == "sdk" || protocol == "official" || protocol == "agibot") {
        protocol_ = Protocol::kSdkCanId;
      } else {
        RCLCPP_ERROR(
          rclcpp::get_logger(logger_name_), "Unsupported protocol '%s'", protocol.c_str());
        return false;
      }
    }

    if (params.count("can_interface") > 0U) {
      can_interface_ = params.at("can_interface");
    }
    const bool node_id_provided = params.count("node_id") > 0U;
    if (node_id_provided) {
      node_id_ = static_cast<uint32_t>(std::stoul(params.at("node_id"), nullptr, 0));
    }
    if (params.count("broadcast_id") > 0U) {
      broadcast_id_ = static_cast<uint32_t>(std::stoul(params.at("broadcast_id"), nullptr, 0));
    }
    if (params.count("device_id") > 0U) {
      sdk_device_id_ = static_cast<uint8_t>(std::stoul(params.at("device_id"), nullptr, 0));
      if (!node_id_provided && protocol_ == Protocol::kNativeCmd) {
        node_id_ = sdk_device_id_;
      }
    }
    if (params.count("sdk_product_id") > 0U) {
      sdk_product_id_ = static_cast<uint8_t>(
        std::stoul(params.at("sdk_product_id"), nullptr, 0));
    }
    if (params.count("state_poll_divider") > 0U) {
      state_poll_divider_ = std::max(0, std::stoi(params.at("state_poll_divider")));
    }
    if (params.count("sdk_read_dlc") > 0U) {
      sdk_read_dlc_ = clamp_numeric(std::stoi(params.at("sdk_read_dlc")), 0, 64);
    }
    if (params.count("hand_type") > 0U) {
      const auto hand_type = to_lower(params.at("hand_type"));
      left_hand_ = hand_type == "left" || hand_type == "l" || hand_type == "0";
    }
    if (params.count("left_hand") > 0U) {
      left_hand_ = parse_bool(params.at("left_hand"));
    }
    if (params.count("use_kinematics") > 0U) {
      use_kinematics_ = parse_bool(params.at("use_kinematics"));
    }
    if (params.count("send_control_source_on_activate") > 0U) {
      send_control_source_on_activate_ = parse_bool(params.at("send_control_source_on_activate"));
    }
    if (params.count("control_source") > 0U) {
      control_source_ = static_cast<uint8_t>(std::stoul(params.at("control_source"), nullptr, 0));
    }
    if (params.count("read_aux_state") > 0U) {
      read_aux_state_ = parse_bool(params.at("read_aux_state"));
    }
    if (params.count("effort_state_from_current") > 0U) {
      effort_state_from_current_ = parse_bool(params.at("effort_state_from_current"));
    }
    if (params.count("use_velocity_cmd_as_max_velocity") > 0U) {
      use_velocity_cmd_as_max_velocity_ = parse_bool(params.at("use_velocity_cmd_as_max_velocity"));
    }
    if (params.count("use_effort_cmd_as_max_torque") > 0U) {
      use_effort_cmd_as_max_torque_ = parse_bool(params.at("use_effort_cmd_as_max_torque"));
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_), "Invalid OmniHand hardware parameter: %s", ex.what());
    return false;
  }

  return true;
}

bool OmniHandCanfdHardware::configure_joints()
{
  joints_.assign(info_.joints.size(), JointData{});
  active_joint_indices_.clear();

  if (info_.joints.size() != kActiveJointCount) {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_),
      "OmniHand driver expects exactly %zu ros2_control joints, got %zu",
      kActiveJointCount, info_.joints.size());
    return false;
  }

  for (std::size_t i = 0; i < info_.joints.size(); ++i) {
    auto & joint = joints_[i];
    const auto & params = info_.joints[i].parameters;

    try {
      if (params.count("velocity_command_scale") > 0U) {
        joint.velocity_command_scale = std::stod(params.at("velocity_command_scale"));
      }
      if (params.count("velocity_state_scale") > 0U) {
        joint.velocity_state_scale = std::stod(params.at("velocity_state_scale"));
      }
      if (params.count("effort_command_scale") > 0U) {
        joint.effort_command_scale = std::stod(params.at("effort_command_scale"));
      }
      if (params.count("effort_state_scale") > 0U) {
        joint.effort_state_scale = std::stod(params.at("effort_state_scale"));
      }
      if (params.count("current_state_scale") > 0U) {
        joint.current_state_scale = std::stod(params.at("current_state_scale"));
      }
      if (params.count("raw_min") > 0U) {
        joint.raw_min = std::stod(params.at("raw_min"));
      }
      if (params.count("raw_max") > 0U) {
        joint.raw_max = std::stod(params.at("raw_max"));
      }
      if (params.count("position_min") > 0U) {
        joint.position_min = std::stod(params.at("position_min"));
      }
      if (params.count("position_max") > 0U) {
        joint.position_max = std::stod(params.at("position_max"));
      }
      if (params.count("max_velocity_raw") > 0U) {
        joint.max_velocity_raw = static_cast<int16_t>(
          clamp_numeric(std::stoi(params.at("max_velocity_raw")), 0, 4096));
      }
      if (params.count("torque_limit_raw") > 0U) {
        joint.torque_limit_raw = static_cast<uint8_t>(
          clamp_numeric(std::stoi(params.at("torque_limit_raw")), 1, 255));
      }
      if (params.count("max_torque_raw") > 0U) {
        joint.torque_limit_raw = static_cast<uint8_t>(
          clamp_numeric(std::stoi(params.at("max_torque_raw")), 1, 255));
      }

      joint.axis = static_cast<uint8_t>(active_joint_indices_.size() + 1U);
      if (params.count("axis") > 0U) {
        joint.axis = static_cast<uint8_t>(std::stoul(params.at("axis"), nullptr, 0));
      }
      if (params.count("active_index") > 0U) {
        joint.axis = static_cast<uint8_t>(std::stoul(params.at("active_index"), nullptr, 0));
      }
      if (joint.axis < 1U || joint.axis > kActiveJointCount) {
        RCLCPP_ERROR(
          rclcpp::get_logger(logger_name_), "Joint %s has invalid axis %u",
          info_.joints[i].name.c_str(), static_cast<unsigned>(joint.axis));
        return false;
      }
      joint.joint_index = kActiveAxisToAllJoint[joint.axis - 1U];
      if (params.count("joint_index") > 0U) {
        joint.joint_index = static_cast<uint8_t>(
          std::stoul(params.at("joint_index"), nullptr, 0));
      }
      joint.cmd_set_operation_mode = static_cast<double>(kOperationModeInit);
      joint.operation_mode = static_cast<double>(kOperationModeInit);
      active_joint_indices_.push_back(i);
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(
        rclcpp::get_logger(logger_name_), "Invalid joint parameter for %s: %s",
        info_.joints[i].name.c_str(), ex.what());
      return false;
    }

    if (joint.joint_index < 1U || joint.joint_index > kTotalJointCount) {
      RCLCPP_ERROR(
        rclcpp::get_logger(logger_name_), "Joint %s has invalid joint_index %u",
        info_.joints[i].name.c_str(), static_cast<unsigned>(joint.joint_index));
      return false;
    }
  }

  if (active_joint_indices_.size() != kActiveJointCount) {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_),
      "OmniHand O10 expects exactly %zu active joints, got %zu",
      kActiveJointCount, active_joint_indices_.size());
    return false;
  }

  std::array<bool, kActiveJointCount + 1U> used_axis{};
  std::array<bool, kTotalJointCount + 1U> used_joint_index{};
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto & joint = joints_[i];
    if (used_axis[joint.axis]) {
      RCLCPP_ERROR(
        rclcpp::get_logger(logger_name_), "Duplicate OmniHand active axis %u",
        static_cast<unsigned>(joint.axis));
      return false;
    }
    used_axis[joint.axis] = true;
    if (used_joint_index[joint.joint_index]) {
      RCLCPP_ERROR(
        rclcpp::get_logger(logger_name_), "Duplicate OmniHand joint_index %u",
        static_cast<unsigned>(joint.joint_index));
      return false;
    }
    used_joint_index[joint.joint_index] = true;
  }

  return true;
}

std::vector<hardware_interface::StateInterface>
OmniHandCanfdHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(joints_.size() * 8U);

  for (std::size_t i = 0; i < joints_.size(); ++i) {
    interfaces.emplace_back(info_.joints[i].name, "position", &joints_[i].position);
    interfaces.emplace_back(info_.joints[i].name, "velocity", &joints_[i].velocity);
    interfaces.emplace_back(info_.joints[i].name, "effort", &joints_[i].effort);
    interfaces.emplace_back(info_.joints[i].name, "status_word", &joints_[i].status_word);
    interfaces.emplace_back(info_.joints[i].name, "operation_mode", &joints_[i].operation_mode);
    interfaces.emplace_back(info_.joints[i].name, "error_code", &joints_[i].error_code);
    interfaces.emplace_back(info_.joints[i].name, "current", &joints_[i].current);
    interfaces.emplace_back(info_.joints[i].name, "temperature", &joints_[i].temperature);
  }

  return interfaces;
}

std::vector<hardware_interface::CommandInterface>
OmniHandCanfdHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(active_joint_indices_.size() * 7U);

  for (const auto idx : active_joint_indices_) {
    interfaces.emplace_back(info_.joints[idx].name, "position", &joints_[idx].cmd_position);
    interfaces.emplace_back(info_.joints[idx].name, "velocity", &joints_[idx].cmd_velocity);
    interfaces.emplace_back(info_.joints[idx].name, "effort", &joints_[idx].cmd_effort);
    interfaces.emplace_back(info_.joints[idx].name, "set_enable", &joints_[idx].cmd_set_enable);
    interfaces.emplace_back(info_.joints[idx].name, "set_disable", &joints_[idx].cmd_set_disable);
    interfaces.emplace_back(info_.joints[idx].name, "reset_fault", &joints_[idx].cmd_reset_fault);
    interfaces.emplace_back(
      info_.joints[idx].name, "set_operation_mode", &joints_[idx].cmd_set_operation_mode);
  }

  return interfaces;
}

hardware_interface::CallbackReturn OmniHandCanfdHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  hardware_actived_ = false;
  if (!ensure_socket()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  discard_available_frames();
  control_cycle_ = 0;
  enabled_ = false;
  if (protocol_ == Protocol::kNativeCmd && send_control_source_on_activate_) {
    const uint8_t payload[1] = {control_source_};
    (void)send_native(kCmdSetControlSource, payload, sizeof(payload));
  }

  initialize_commands_from_state();
  RCLCPP_INFO(
    rclcpp::get_logger(logger_name_),
    "Activated OmniHand CAN-FD hardware on %s (%s protocol, id=0x%03X)",
    can_interface_.c_str(),
    protocol_ == Protocol::kNativeCmd ? "native" : "sdk",
    protocol_ == Protocol::kNativeCmd ? node_id_ : sdk_device_id_);

  hardware_actived_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OmniHandCanfdHardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  hardware_actived_ = false;
  close_socket();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type OmniHandCanfdHardware::read(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  if (!hardware_actived_) {
    return hardware_interface::return_type::OK;
  }
  if (!ensure_socket()) {
    return hardware_interface::return_type::ERROR;
  }

  receive_available_frames();

  refresh_status_words();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type OmniHandCanfdHardware::write(
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  if (!hardware_actived_) {
    return hardware_interface::return_type::OK;
  }
  if (!ensure_socket()) {
    return hardware_interface::return_type::ERROR;
  }

  bool enable_requested = false;
  bool disable_requested = false;
  bool reset_requested = false;
  bool control_ok = true;
  uint8_t requested_mode = current_mode_;

  if (!active_joint_indices_.empty()) {
    auto & whole_hand_joint = joints_[active_joint_indices_.front()];
    enable_requested = rising_edge(
      whole_hand_joint.cmd_set_enable, whole_hand_joint.prev_set_enable);
    disable_requested = rising_edge(
      whole_hand_joint.cmd_set_disable, whole_hand_joint.prev_set_disable);
    reset_requested = rising_edge(
      whole_hand_joint.cmd_reset_fault, whole_hand_joint.prev_reset_fault);
    if (whole_hand_joint.cmd_set_operation_mode != whole_hand_joint.prev_set_operation_mode &&
      std::isfinite(whole_hand_joint.cmd_set_operation_mode))
    {
      requested_mode = static_cast<uint8_t>(std::lround(whole_hand_joint.cmd_set_operation_mode));
    }

    whole_hand_joint.prev_set_enable = whole_hand_joint.cmd_set_enable;
    whole_hand_joint.prev_set_disable = whole_hand_joint.cmd_set_disable;
    whole_hand_joint.prev_reset_fault = whole_hand_joint.cmd_reset_fault;
    whole_hand_joint.prev_set_operation_mode = whole_hand_joint.cmd_set_operation_mode;
  }

  if (enable_requested) {
    if (protocol_ == Protocol::kNativeCmd) {
      const uint8_t payload[1] = {1U};
      const bool sent = send_native(kCmdEnable, payload, sizeof(payload));
      control_ok = sent && control_ok;
      if (sent) {
        enabled_ = true;
      }
    } else {
      enabled_ = true;
    }
  }
  if (disable_requested) {
    if (protocol_ == Protocol::kNativeCmd) {
      const uint8_t payload[1] = {0U};
      const bool sent = send_native(kCmdEnable, payload, sizeof(payload));
      control_ok = sent && control_ok;
      if (sent) {
        enabled_ = false;
        current_mode_ = kOperationModeInit;
        requested_mode = kOperationModeInit;
      }
    } else {
      enabled_ = false;
      current_mode_ = kOperationModeInit;
      requested_mode = kOperationModeInit;
    }
  }
  if (reset_requested) {
    if (protocol_ == Protocol::kNativeCmd) {
      const bool sent = send_native(kCmdClearError, nullptr, 0U);
      control_ok = sent && control_ok;
      if (sent) {
        pending_clear_error_ = true;
      }
    } else {
      global_error_code_ = 0U;
      for (auto & joint : joints_) {
        joint.fault_byte = 0U;
        joint.axis_error_code = 0U;
        joint.error_code = 0.0;
      }
    }
  }

  if (requested_mode == kOperationModeInit) {
    if (requested_mode != current_mode_) {
      if (protocol_ == Protocol::kNativeCmd && current_mode_ == kOperationModeTorque && enabled_) {
        const std::array<int16_t, kActiveJointCount> zero_efforts{};
        const auto payload = pack_native_force_payload(zero_efforts);
        control_ok = send_native(kCmdSetPureForce, payload.data(), payload.size()) && control_ok;
      }
      current_mode_ = requested_mode;
    }
  } else if (requested_mode == kOperationModePosition) {
    if (requested_mode != current_mode_) {
      if (protocol_ == Protocol::kSdkCanId) {
        std::array<uint8_t, kActiveJointCount> modes{};
        modes.fill(kSdkControlPosition);
        const bool sent = send_sdk(true, kSdkMsgControlMode, 0U, modes.data(), modes.size());
        control_ok = sent && control_ok;
        if (sent) {
          current_mode_ = requested_mode;
        }
      } else {
        current_mode_ = requested_mode;
      }
    }
  } else if (requested_mode == kOperationModeTorque) {
    if (requested_mode != current_mode_) {
      if (protocol_ == Protocol::kSdkCanId) {
        std::array<uint8_t, kActiveJointCount> modes{};
        modes.fill(kSdkControlTorque);
        const bool sent = send_sdk(true, kSdkMsgControlMode, 0U, modes.data(), modes.size());
        control_ok = sent && control_ok;
        if (sent) {
          current_mode_ = requested_mode;
        }
      } else {
        current_mode_ = requested_mode;
      }
    }
  } else if (requested_mode == kOperationModeVelocity) {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_),
      "OmniHand only supports operation_mode 0/8/10 at present; requested unsupported mode %u",
      static_cast<unsigned>(requested_mode));
  } else if (requested_mode != current_mode_) {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_),
      "OmniHand received invalid operation_mode %u", static_cast<unsigned>(requested_mode));
  }

  for (auto & joint : joints_) {
    joint.operation_mode = static_cast<double>(current_mode_);
  }

  bool ok = false;
  if (protocol_ == Protocol::kNativeCmd) {
    ok = write_native_commands();
  } else {
    ok = write_sdk_commands();
  }
  ok = ok && control_ok;

  refresh_status_words();
  ++control_cycle_;
  return ok ? hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

bool OmniHandCanfdHardware::open_socket()
{
  socket_fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_fd_ < 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_), "Failed to open CAN socket: %s", std::strerror(errno));
    return false;
  }

  const int enable_canfd = 1;
  if (::setsockopt(socket_fd_, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enable_canfd,
      sizeof(enable_canfd)) < 0)
  {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_), "Failed to enable CAN-FD frames: %s",
      std::strerror(errno));
    close_socket();
    return false;
  }

  struct ifreq ifr;
  std::memset(&ifr, 0, sizeof(ifr));
  std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", can_interface_.c_str());
  if (::ioctl(socket_fd_, SIOCGIFINDEX, &ifr) < 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_), "Unknown CAN interface %s: %s",
      can_interface_.c_str(), std::strerror(errno));
    close_socket();
    return false;
  }

  struct sockaddr_can addr;
  std::memset(&addr, 0, sizeof(addr));
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(socket_fd_, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_), "Failed to bind CAN socket: %s", std::strerror(errno));
    close_socket();
    return false;
  }

  const int flags = ::fcntl(socket_fd_, F_GETFL, 0);
  if (flags >= 0) {
    (void)::fcntl(socket_fd_, F_SETFL, flags | O_NONBLOCK);
  }

  return true;
}

void OmniHandCanfdHardware::close_socket()
{
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
}

bool OmniHandCanfdHardware::ensure_socket()
{
  return socket_fd_ >= 0 || open_socket();
}

void OmniHandCanfdHardware::discard_available_frames()
{
  if (socket_fd_ < 0) {
    return;
  }

  while (true) {
    struct canfd_frame frame;
    const auto got = ::read(socket_fd_, &frame, sizeof(frame));
    if (got < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        return;
      }
      return;
    }
    if (got == 0) {
      return;
    }
  }
}

void OmniHandCanfdHardware::receive_available_frames()
{
  if (socket_fd_ < 0) {
    return;
  }

  std::array<struct canfd_frame, FRAME_BUFFER_SIZE> frame_buffer{};
  std::size_t stored_count = 0U;
  std::size_t total_valid_count = 0U;

  while (true) {
    struct canfd_frame frame;
    std::memset(&frame, 0, sizeof(frame));
    const auto got = ::read(socket_fd_, &frame, sizeof(frame));
    if (got < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        break;
      }
      break;
    }
    if (got < static_cast<ssize_t>(CAN_MTU) || frame.len > 64U) {
      continue;
    }

    if (stored_count < frame_buffer.size()) {
      frame_buffer[stored_count] = frame;
      ++stored_count;
    } else {
      frame_buffer[total_valid_count % frame_buffer.size()] = frame;
    }
    ++total_valid_count;
  }

  const std::size_t process_count =
    std::min<std::size_t>(total_valid_count, frame_buffer.size());
  const std::size_t first_index =
    total_valid_count > frame_buffer.size() ? (total_valid_count % frame_buffer.size()) : 0U;

  for (std::size_t i = 0; i < process_count; ++i) {
    const auto & frame = frame_buffer[(first_index + i) % frame_buffer.size()];
    if (protocol_ == Protocol::kNativeCmd) {
      process_native_frame(frame);
    } else {
      process_sdk_frame(frame);
    }
  }
}

bool OmniHandCanfdHardware::send_canfd_frame(
  uint32_t can_id, bool extended, const uint8_t * data, std::size_t size)
{
  if (socket_fd_ < 0 || size > 64U) {
    return false;
  }

  const auto canfd_wire_size = [](std::size_t payload_size) -> std::size_t {
    static constexpr std::array<std::size_t, 16U> valid_sizes = {
      0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};
    for (const auto valid_size : valid_sizes) {
      if (payload_size <= valid_size) {
        return valid_size;
      }
    }
    return 64U;
  };

  struct canfd_frame frame;
  std::memset(&frame, 0, sizeof(frame));
  frame.can_id = extended ? ((can_id & CAN_EFF_MASK) | CAN_EFF_FLAG) : (can_id & CAN_SFF_MASK);
  frame.len = static_cast<__u8>(canfd_wire_size(size));
  frame.flags = CANFD_BRS | CANFD_FDF;
  if (data != nullptr && size > 0U) {
    std::memcpy(frame.data, data, size);
  }

  const auto wrote = ::write(socket_fd_, &frame, sizeof(frame));
  if (wrote != static_cast<ssize_t>(sizeof(frame))) {
    return false;
  }

  return true;
}

bool OmniHandCanfdHardware::send_native(
  uint8_t cmd, const uint8_t * payload, std::size_t payload_size)
{
  if (payload_size > 63U) {
    return false;
  }

  std::array<uint8_t, 64> data{};
  data[0] = cmd;
  if (payload != nullptr && payload_size > 0U) {
    std::memcpy(&data[1], payload, payload_size);
  }

  return send_canfd_frame(node_id_, false, data.data(), payload_size + 1U);
}

void OmniHandCanfdHardware::process_native_frame(const struct canfd_frame & frame)
{
  if ((frame.can_id & CAN_EFF_FLAG) != 0U || frame.len < 1U) {
    return;
  }

  const uint32_t frame_id = frame.can_id & CAN_SFF_MASK;
  if (frame_id != (node_id_ & CAN_SFF_MASK) && frame_id != (broadcast_id_ & CAN_SFF_MASK)) {
    if ((node_id_ & CAN_SFF_MASK) == (broadcast_id_ & CAN_SFF_MASK)) {
      node_id_ = frame_id;
    } else {
      return;
    }
  }

  process_native_reply(
    frame.data[0], &frame.data[1], static_cast<std::size_t>(frame.len - 1U));
}

void OmniHandCanfdHardware::process_native_reply(
  uint8_t cmd, const uint8_t * payload, std::size_t payload_size)
{
  FrameReply reply;
  reply.payload_size = std::min<std::size_t>(payload_size, reply.payload.size());
  if (reply.payload_size > 0U) {
    std::memcpy(reply.payload.data(), payload, reply.payload_size);
  }

  switch (cmd) {
    case kCmdEnable:
    case kCmdGetEnable:
      break;
    case kCmdSetAllPosition:
    case kCmdSetAllMixed:
    case kCmdSetPureForce:
      update_full_state_native(reply);
      break;
    case kCmdGetAllPosition:
      if (reply.payload_size >= kActiveJointCount * 2U) {
        std::array<uint16_t, kActiveJointCount> raw_positions{};
        for (std::size_t axis = 0; axis < kActiveJointCount; ++axis) {
          raw_positions[axis] = read_u16_le(&reply.payload[axis * 2U]);
        }
        update_positions_from_raw(raw_positions);
      }
      break;
    case kCmdGetCurrent:
      update_current_state(reply);
      break;
    case kCmdGetVelocity:
      update_velocity_state(reply);
      break;
    case kCmdGetTemperature:
      update_temperature_state(reply);
      break;
    case kCmdGetError:
      update_error_state(reply);
      break;
    case kCmdClearError:
      if (payload_size >= 1U && pending_clear_error_) {
        if (payload[0] != 0U) {
          global_error_code_ = 0U;
          for (auto & joint : joints_) {
            joint.fault_byte = 0U;
            joint.axis_error_code = 0U;
            joint.error_code = 0.0;
          }
        }
        pending_clear_error_ = false;
      }
      break;
    default:
      break;
  }
}

uint32_t OmniHandCanfdHardware::make_sdk_can_id(
  bool write, uint8_t msg_type, uint8_t msg_id) const
{
  const uint32_t device = static_cast<uint32_t>(sdk_device_id_ & 0x7FU) |
    (write ? 0x80U : 0x00U);
  return device |
         (static_cast<uint32_t>(sdk_product_id_ & 0x7FU) << 8U) |
         (static_cast<uint32_t>(msg_type) << 16U) |
         (static_cast<uint32_t>(msg_id) << 24U);
}

bool OmniHandCanfdHardware::send_sdk(
  bool write, uint8_t msg_type, uint8_t msg_id, const uint8_t * payload,
  std::size_t payload_size)
{
  std::array<uint8_t, 64> zeros{};
  const uint32_t request_id = make_sdk_can_id(write, msg_type, msg_id);
  const uint8_t * data = payload;
  std::size_t size = payload_size;

  if (!write && data == nullptr && size == 0U) {
    data = zeros.data();
    size = static_cast<std::size_t>(sdk_read_dlc_);
  }

  return send_canfd_frame(request_id, true, data, size);
}

void OmniHandCanfdHardware::process_sdk_frame(const struct canfd_frame & frame)
{
  if ((frame.can_id & CAN_EFF_FLAG) == 0U) {
    return;
  }

  const uint32_t frame_id = frame.can_id & CAN_EFF_MASK;
  const uint8_t device = static_cast<uint8_t>(frame_id & 0xFFU);
  if ((device & 0x7FU) != (sdk_device_id_ & 0x7FU)) {
    return;
  }

  const uint8_t product_id = static_cast<uint8_t>((frame_id >> 8U) & 0x7FU);
  if (product_id != (sdk_product_id_ & 0x7FU)) {
    return;
  }

  const uint8_t msg_type = static_cast<uint8_t>((frame_id >> 16U) & 0xFFU);
  process_sdk_reply(msg_type, frame.data, static_cast<std::size_t>(frame.len));
}

void OmniHandCanfdHardware::process_sdk_reply(
  uint8_t msg_type, const uint8_t * payload, std::size_t payload_size)
{
  FrameReply reply;
  reply.payload_size = std::min<std::size_t>(payload_size, reply.payload.size());
  if (reply.payload_size > 0U) {
    std::memcpy(reply.payload.data(), payload, reply.payload_size);
  }

  switch (msg_type) {
    case kSdkMsgTorque:
      update_torque_state(reply);
      break;
    case kSdkMsgPosition:
    case kSdkMsgMixed:
      if (reply.payload_size >= kActiveJointCount * 2U) {
        std::array<uint16_t, kActiveJointCount> raw_positions{};
        for (std::size_t axis = 0; axis < kActiveJointCount; ++axis) {
          raw_positions[axis] = read_u16_le(&reply.payload[axis * 2U]);
        }
        update_positions_from_raw(raw_positions);
      }
      break;
    case kSdkMsgVelocity:
      update_velocity_state(reply);
      break;
    case kSdkMsgCurrent:
      update_current_state(reply);
      break;
    case kSdkMsgTemperature:
      update_temperature_state(reply);
      break;
    case kSdkMsgError:
      update_error_state(reply);
      break;
    case kSdkMsgControlMode:
      break;
    default:
      break;
  }
}

bool OmniHandCanfdHardware::write_native_commands()
{
  bool ok = true;
  bool motion_feedback_expected = false;
  if (current_mode_ != kOperationModeInit && enabled_) {
    motion_feedback_expected = send_native_motion_command();
    ok = motion_feedback_expected && ok;
  } else {
    ok = send_native(kCmdGetAllPosition, nullptr, 0U) && ok;
  }

  ok = send_native_poll_requests(motion_feedback_expected) && ok;
  return ok;
}

bool OmniHandCanfdHardware::write_sdk_commands()
{
  bool ok = true;
  if (current_mode_ != kOperationModeInit && enabled_) {
    ok = send_sdk_motion_command() && ok;
  } else {
    ok = send_sdk(false, kSdkMsgPosition, 0U, nullptr, 0U) && ok;
  }

  ok = send_sdk_poll_requests() && ok;
  return ok;
}

bool OmniHandCanfdHardware::send_native_motion_command()
{
  if (current_mode_ == kOperationModePosition) {
    const auto raw_positions = command_positions_to_raw();
    const auto raw_velocities = position_mode_velocities_to_raw();
    const auto raw_torque_limits = torque_limits_to_native_raw();
    const auto payload = pack_native_mixed_payload(raw_positions, raw_velocities, raw_torque_limits);
    return send_native(kCmdSetAllMixed, payload.data(), payload.size());
  }

  if (current_mode_ == kOperationModeTorque) {
    const auto raw_efforts = command_efforts_to_native_force_raw();
    const auto payload = pack_native_force_payload(raw_efforts);
    return send_native(kCmdSetPureForce, payload.data(), payload.size());
  }

  if (current_mode_ == kOperationModeVelocity) {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_),
      "OmniHand native write received unsupported operation_mode %u",
      static_cast<unsigned>(current_mode_));
    return false;
  }

  return true;
}

bool OmniHandCanfdHardware::send_sdk_motion_command()
{
  if (current_mode_ == kOperationModePosition) {
    const auto raw_positions = command_positions_to_raw();
    std::array<uint8_t, kActiveJointCount * 2U> position_payload{};
    for (std::size_t axis = 0; axis < kActiveJointCount; ++axis) {
      write_u16_le(&position_payload[axis * 2U], raw_positions[axis]);
    }
    return send_sdk(true, kSdkMsgPosition, 0U, position_payload.data(), position_payload.size());
  }

  if (current_mode_ == kOperationModeTorque) {
    const auto raw_efforts = command_efforts_to_sdk_raw();
    const auto payload = pack_sdk_torque_payload(raw_efforts);
    return send_sdk(true, kSdkMsgTorque, 0U, payload.data(), payload.size());
  }

  if (current_mode_ == kOperationModeVelocity) {
    RCLCPP_ERROR(
      rclcpp::get_logger(logger_name_),
      "OmniHand SDK write received unsupported operation_mode %u",
      static_cast<unsigned>(current_mode_));
    return false;
  }

  return true;
}

std::array<uint8_t, kActiveJointCount>
OmniHandCanfdHardware::command_efforts_to_native_raw() const
{
  std::array<uint8_t, kActiveJointCount> raw_efforts{};
  for (const auto idx : active_joint_indices_) {
    const auto & joint = joints_[idx];
    const long raw = std::lround(joint.cmd_effort * joint.effort_command_scale);
    raw_efforts[joint.axis - 1U] = static_cast<uint8_t>(clamp_numeric<long>(raw, 0L, 255L));
  }
  return raw_efforts;
}

std::array<int16_t, kActiveJointCount>
OmniHandCanfdHardware::command_efforts_to_native_force_raw() const
{
  std::array<int16_t, kActiveJointCount> raw_efforts{};
  for (const auto idx : active_joint_indices_) {
    const auto & joint = joints_[idx];
    const long raw = std::lround(joint.cmd_effort * joint.effort_command_scale);
    raw_efforts[joint.axis - 1U] =
      static_cast<int16_t>(clamp_numeric<long>(raw, -2047L, 2047L));
  }
  return raw_efforts;
}

std::array<int16_t, kActiveJointCount>
OmniHandCanfdHardware::command_efforts_to_sdk_raw() const
{
  std::array<int16_t, kActiveJointCount> raw_efforts{};
  for (const auto idx : active_joint_indices_) {
    const auto & joint = joints_[idx];
    const long raw = std::lround(joint.cmd_effort * joint.effort_command_scale);
    raw_efforts[joint.axis - 1U] =
      static_cast<int16_t>(clamp_numeric<long>(raw, -32768L, 32767L));
  }
  return raw_efforts;
}

bool OmniHandCanfdHardware::send_native_poll_requests(bool motion_feedback_expected)
{
  if (!read_aux_state_ ||
    state_poll_divider_ <= 0 ||
    (control_cycle_ % static_cast<std::size_t>(state_poll_divider_)) != 0U)
  {
    return true;
  }

  bool ok = true;
  if (!motion_feedback_expected) {
    ok = send_native(kCmdGetVelocity, nullptr, 0U) && ok;
  }
  ok = send_native(kCmdGetCurrent, nullptr, 0U) && ok;
  ok = send_native(kCmdGetTemperature, nullptr, 0U) && ok;
  ok = send_native(kCmdGetError, nullptr, 0U) && ok;
  return ok;
}

bool OmniHandCanfdHardware::send_sdk_poll_requests()
{
  if (!read_aux_state_ ||
    state_poll_divider_ <= 0 ||
    (control_cycle_ % static_cast<std::size_t>(state_poll_divider_)) != 0U)
  {
    return true;
  }

  bool ok = true;
  ok = send_sdk(false, kSdkMsgVelocity, 0U, nullptr, 0U) && ok;
  ok = send_sdk(false, kSdkMsgCurrent, 0U, nullptr, 0U) && ok;
  ok = send_sdk(false, kSdkMsgTemperature, 0U, nullptr, 0U) && ok;
  ok = send_sdk(false, kSdkMsgError, 0U, nullptr, 0U) && ok;
  return ok;
}

void OmniHandCanfdHardware::update_positions_from_raw(
  const std::array<uint16_t, kActiveJointCount> & raw_positions)
{
  std::vector<double> active_positions(kActiveJointCount, 0.0);

  if (use_kinematics_ && kinematics_) {
    std::vector<int> raw_input(kActiveJointCount, 0);
    for (std::size_t axis = 0; axis < kActiveJointCount; ++axis) {
      raw_input[axis] = static_cast<int>(std::min<uint16_t>(raw_positions[axis], 4096U));
    }
    active_positions = kinematics_->ActuatorInput2ActiveJointPos(raw_input);
  } else {
    for (const auto idx : active_joint_indices_) {
      const auto & joint = joints_[idx];
      active_positions[joint.axis - 1U] =
        raw_to_position_linear(raw_positions[joint.axis - 1U], joint);
    }
  }

  for (const auto idx : active_joint_indices_) {
    auto & joint = joints_[idx];
    const std::size_t axis = static_cast<std::size_t>(joint.axis - 1U);
    joint.raw_position_u16 = raw_positions[axis];
    joint.raw_position = static_cast<double>(raw_positions[axis]);
    joint.position = active_positions[axis];
  }
}

void OmniHandCanfdHardware::update_full_state_native(const FrameReply & reply)
{
  if (reply.payload_size >= kActiveJointCount * 2U) {
    std::array<uint16_t, kActiveJointCount> raw_positions{};
    for (std::size_t axis = 0; axis < kActiveJointCount; ++axis) {
      raw_positions[axis] = read_u16_le(&reply.payload[axis * 2U]);
    }
    update_positions_from_raw(raw_positions);
  }

  if (reply.payload_size >= 40U) {
    FrameReply velocity_reply;
    velocity_reply.payload_size = 20U;
    std::memcpy(velocity_reply.payload.data(), &reply.payload[20], 20U);
    update_velocity_state(velocity_reply);
  }

  if (reply.payload_size >= 50U) {
    for (const auto idx : active_joint_indices_) {
      auto & joint = joints_[idx];
      const std::size_t axis = static_cast<std::size_t>(joint.axis - 1U);
      joint.raw_effort_u8 = reply.payload[40U + axis];
      joint.effort = static_cast<double>(joint.raw_effort_u8) * joint.effort_state_scale;
    }
  }

  if (reply.payload_size >= 60U) {
    for (const auto idx : active_joint_indices_) {
      auto & joint = joints_[idx];
      const std::size_t axis = static_cast<std::size_t>(joint.axis - 1U);
      joint.fault_byte = reply.payload[50U + axis];
      joint.axis_error_code = axis_fault_to_error_code(joint.axis, joint.fault_byte);
    }
  }
}

void OmniHandCanfdHardware::update_velocity_state(const FrameReply & reply)
{
  if (reply.payload_size < kActiveJointCount * 2U) {
    return;
  }

  for (const auto idx : active_joint_indices_) {
    auto & joint = joints_[idx];
    const std::size_t axis = static_cast<std::size_t>(joint.axis - 1U);
    joint.raw_velocity_i16 = read_i16_le(&reply.payload[axis * 2U]);
    joint.velocity = static_cast<double>(joint.raw_velocity_i16) * joint.velocity_state_scale;
  }
}

void OmniHandCanfdHardware::update_torque_state(const FrameReply & reply)
{
  if (reply.payload_size < kActiveJointCount * 2U) {
    return;
  }

  for (const auto idx : active_joint_indices_) {
    auto & joint = joints_[idx];
    const std::size_t axis = static_cast<std::size_t>(joint.axis - 1U);
    joint.effort =
      static_cast<double>(read_i16_le(&reply.payload[axis * 2U])) * joint.effort_state_scale;
  }
}

void OmniHandCanfdHardware::update_current_state(const FrameReply & reply)
{
  if (reply.payload_size < kActiveJointCount * 2U) {
    return;
  }

  for (const auto idx : active_joint_indices_) {
    auto & joint = joints_[idx];
    const std::size_t axis = static_cast<std::size_t>(joint.axis - 1U);
    joint.raw_current_u16 = read_u16_le(&reply.payload[axis * 2U]);
    joint.current = static_cast<double>(joint.raw_current_u16) * joint.current_state_scale;
    if (effort_state_from_current_) {
      joint.effort = joint.current * joint.effort_state_scale;
    }
  }
}

void OmniHandCanfdHardware::update_temperature_state(const FrameReply & reply)
{
  if (reply.payload_size < kActiveJointCount) {
    return;
  }

  for (const auto idx : active_joint_indices_) {
    auto & joint = joints_[idx];
    const std::size_t axis = static_cast<std::size_t>(joint.axis - 1U);
    joint.temperature = static_cast<double>(static_cast<int8_t>(reply.payload[axis]));
  }
}

void OmniHandCanfdHardware::update_error_state(const FrameReply & reply)
{
  if (reply.payload_size >= 2U && reply.payload_size < kActiveJointCount * 2U) {
    global_error_code_ = read_u16_le(reply.payload.data());
    return;
  }

  if (reply.payload_size >= kActiveJointCount * 2U) {
    global_error_code_ = 0U;
    for (const auto idx : active_joint_indices_) {
      auto & joint = joints_[idx];
      const std::size_t axis = static_cast<std::size_t>(joint.axis - 1U);
      joint.fault_byte = reply.payload[axis * 2U];
      joint.axis_error_code = axis_fault_to_error_code(joint.axis, joint.fault_byte);
    }
  }
}

uint16_t OmniHandCanfdHardware::axis_fault_to_error_code(
  uint8_t axis, uint8_t fault_byte) const
{
  if (axis < 1U || axis > kActiveJointCount || fault_byte == 0U) {
    return 0U;
  }

  if ((fault_byte & 0x01U) != 0U) {
    return axis;
  }
  if ((fault_byte & 0x02U) != 0U) {
    return static_cast<uint16_t>(20U + axis);
  }
  if ((fault_byte & 0x04U) != 0U) {
    return static_cast<uint16_t>(40U + axis);
  }
  if ((fault_byte & 0x08U) != 0U) {
    return static_cast<uint16_t>(60U + axis);
  }
  if ((fault_byte & 0x10U) != 0U) {
    return static_cast<uint16_t>(80U + axis);
  }

  return static_cast<uint16_t>(1000U + axis);
}

void OmniHandCanfdHardware::refresh_status_words()
{
  for (auto & joint : joints_) {
    const uint16_t effective_error_code =
      joint.axis_error_code != 0U ? joint.axis_error_code : global_error_code_;

    uint16_t status_word = enabled_ ? kStatusWordOperationEnabled : kStatusWordReady;
    if (effective_error_code != 0U) {
      status_word = kStatusWordFault;
    }

    joint.status_word = status_word;
    joint.operation_mode = static_cast<double>(current_mode_);
    joint.error_code = static_cast<double>(effective_error_code);
  }
}

void OmniHandCanfdHardware::initialize_commands_from_state()
{
  for (auto & joint : joints_) {
    joint.cmd_position = joint.position;
    joint.cmd_velocity = 0.0;
    joint.cmd_effort = 0.0;
    joint.cmd_set_enable = 0.0;
    joint.cmd_set_disable = 0.0;
    joint.cmd_reset_fault = 0.0;
    joint.cmd_set_calibration = 0.0;
    joint.cmd_set_operation_mode = static_cast<double>(current_mode_);
    joint.prev_set_enable = 0.0;
    joint.prev_set_disable = 0.0;
    joint.prev_reset_fault = 0.0;
    joint.prev_set_calibration = 0.0;
    joint.prev_set_operation_mode = joint.cmd_set_operation_mode;
  }
}

std::array<uint16_t, kActiveJointCount> OmniHandCanfdHardware::command_positions_to_raw() const
{
  std::array<uint16_t, kActiveJointCount> raw_positions{};

  if (use_kinematics_ && kinematics_) {
    std::vector<double> active_positions(kActiveJointCount, 0.0);
    for (const auto idx : active_joint_indices_) {
      const auto & joint = joints_[idx];
      active_positions[joint.axis - 1U] = joint.cmd_position;
    }

    const auto raw = kinematics_->ActiveJointPos2ActuatorInput(active_positions);
    for (std::size_t axis = 0; axis < kActiveJointCount; ++axis) {
      const int value = axis < raw.size() ? raw[axis] : 0;
      raw_positions[axis] = static_cast<uint16_t>(clamp_numeric(value, 0, 4096));
    }
  } else {
    for (const auto idx : active_joint_indices_) {
      const auto & joint = joints_[idx];
      raw_positions[joint.axis - 1U] = position_to_raw_linear(joint.cmd_position, joint);
    }
  }

  return raw_positions;
}

std::array<int16_t, kActiveJointCount> OmniHandCanfdHardware::position_mode_velocities_to_raw() const
{
  std::array<int16_t, kActiveJointCount> raw_velocities{};
  for (const auto idx : active_joint_indices_) {
    const auto & joint = joints_[idx];
    int16_t raw_velocity = joint.max_velocity_raw;
    if (use_velocity_cmd_as_max_velocity_) {
      const long raw = std::lround(std::abs(joint.cmd_velocity) * joint.velocity_command_scale);
      raw_velocity = static_cast<int16_t>(clamp_numeric<long>(raw, 0L, 4096L));
    }
    raw_velocities[joint.axis - 1U] = raw_velocity;
  }
  return raw_velocities;
}

std::array<uint8_t, kActiveJointCount> OmniHandCanfdHardware::torque_limits_to_native_raw() const
{
  std::array<uint8_t, kActiveJointCount> raw_torque_limits{};
  for (const auto idx : active_joint_indices_) {
    const auto & joint = joints_[idx];
    uint8_t raw_torque_limit = joint.torque_limit_raw;
    if (use_effort_cmd_as_max_torque_) {
      const long raw = std::lround(std::abs(joint.cmd_effort) * joint.effort_command_scale);
      raw_torque_limit = static_cast<uint8_t>(clamp_numeric<long>(raw, 1L, 255L));
    }
    raw_torque_limits[joint.axis - 1U] = raw_torque_limit;
  }
  return raw_torque_limits;
}

uint16_t OmniHandCanfdHardware::position_to_raw_linear(
  double position, const JointData & joint) const
{
  const double span = joint.position_max - joint.position_min;
  if (std::abs(span) < std::numeric_limits<double>::epsilon()) {
    return static_cast<uint16_t>(std::lround(joint.raw_min));
  }
  const double ratio = (position - joint.position_min) / span;
  const double raw = joint.raw_min + ratio * (joint.raw_max - joint.raw_min);
  return static_cast<uint16_t>(clamp_numeric<long>(
    std::lround(raw), static_cast<long>(std::lround(joint.raw_min)),
    static_cast<long>(std::lround(joint.raw_max))));
}

double OmniHandCanfdHardware::raw_to_position_linear(
  uint16_t raw, const JointData & joint) const
{
  const double raw_span = joint.raw_max - joint.raw_min;
  if (std::abs(raw_span) < std::numeric_limits<double>::epsilon()) {
    return joint.position_min;
  }
  const double ratio = (static_cast<double>(raw) - joint.raw_min) / raw_span;
  return joint.position_min + ratio * (joint.position_max - joint.position_min);
}

bool OmniHandCanfdHardware::rising_edge(double current, double previous) const
{
  return previous < 0.5 && current >= 0.5;
}

std::array<uint8_t, kActiveJointCount * 2U> OmniHandCanfdHardware::pack_native_position_payload(
  const std::array<uint16_t, kActiveJointCount> & positions) const
{
  std::array<uint8_t, kActiveJointCount * 2U> payload{};
  for (std::size_t axis = 0; axis < kActiveJointCount; ++axis) {
    write_u16_le(&payload[axis * 2U], positions[axis]);
  }
  return payload;
}

std::array<uint8_t, 50U> OmniHandCanfdHardware::pack_native_mixed_payload(
  const std::array<uint16_t, kActiveJointCount> & positions,
  const std::array<int16_t, kActiveJointCount> & velocities,
  const std::array<uint8_t, kActiveJointCount> & efforts) const
{
  std::array<uint8_t, 50U> payload{};
  for (std::size_t axis = 0; axis < kActiveJointCount; ++axis) {
    write_u16_le(&payload[axis * 2U], positions[axis]);
    write_i16_le(&payload[20U + axis * 2U], velocities[axis]);
    payload[40U + axis] = efforts[axis];
  }
  return payload;
}

std::array<uint8_t, kActiveJointCount * 2U> OmniHandCanfdHardware::pack_native_force_payload(
  const std::array<int16_t, kActiveJointCount> & efforts) const
{
  std::array<uint8_t, kActiveJointCount * 2U> payload{};
  for (std::size_t axis = 0; axis < kActiveJointCount; ++axis) {
    write_i16_le(&payload[axis * 2U], efforts[axis]);
  }
  return payload;
}

std::array<uint8_t, 64U> OmniHandCanfdHardware::pack_sdk_torque_payload(
  const std::array<int16_t, kActiveJointCount> & efforts) const
{
  std::array<uint8_t, 64U> payload{};
  for (std::size_t axis = 0; axis < kActiveJointCount; ++axis) {
    write_i16_le(&payload[axis * 2U], efforts[axis]);
  }
  return payload;
}

std::array<uint8_t, 64U> OmniHandCanfdHardware::pack_sdk_velocity_payload(
  const std::array<int16_t, kActiveJointCount> & velocities) const
{
  std::array<uint8_t, 64U> payload{};
  for (std::size_t axis = 0; axis < kActiveJointCount; ++axis) {
    write_i16_le(&payload[axis * 2U], velocities[axis]);
  }
  return payload;
}

bool OmniHandCanfdHardware::parse_bool(const std::string & value)
{
  const auto lower = to_lower(value);
  return lower == "1" || lower == "true" || lower == "yes" || lower == "on";
}

uint16_t OmniHandCanfdHardware::read_u16_le(const uint8_t * data)
{
  return static_cast<uint16_t>(data[0]) |
         (static_cast<uint16_t>(data[1]) << 8U);
}

int16_t OmniHandCanfdHardware::read_i16_le(const uint8_t * data)
{
  return static_cast<int16_t>(read_u16_le(data));
}

void OmniHandCanfdHardware::write_u16_le(uint8_t * data, uint16_t value)
{
  data[0] = static_cast<uint8_t>(value & 0xFFU);
  data[1] = static_cast<uint8_t>((value >> 8U) & 0xFFU);
}

void OmniHandCanfdHardware::write_i16_le(uint8_t * data, int16_t value)
{
  write_u16_le(data, static_cast<uint16_t>(value));
}

}  // namespace omnihand_driver_ros2

PLUGINLIB_EXPORT_CLASS(
  omnihand_driver_ros2::OmniHandCanfdHardware,
  hardware_interface::SystemInterface)
