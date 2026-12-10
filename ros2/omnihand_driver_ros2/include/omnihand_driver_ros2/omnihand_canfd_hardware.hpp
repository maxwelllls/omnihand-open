#ifndef OMNIHAND_DRIVER_ROS2__OMNIHAND_CANFD_HARDWARE_HPP_
#define OMNIHAND_DRIVER_ROS2__OMNIHAND_CANFD_HARDWARE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "omnihand_driver_ros2/visibility_control.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

class OmnihandCtrl;
struct canfd_frame;

namespace omnihand_driver_ros2
{

class OmniHandCanfdHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(OmniHandCanfdHardware)

  OMNIHAND_DRIVER_ROS2_PUBLIC
  OmniHandCanfdHardware();

  OMNIHAND_DRIVER_ROS2_PUBLIC
  ~OmniHandCanfdHardware() override;

  OMNIHAND_DRIVER_ROS2_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  OMNIHAND_DRIVER_ROS2_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  OMNIHAND_DRIVER_ROS2_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  OMNIHAND_DRIVER_ROS2_PUBLIC
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  OMNIHAND_DRIVER_ROS2_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  OMNIHAND_DRIVER_ROS2_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  OMNIHAND_DRIVER_ROS2_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  enum class Protocol
  {
    kNativeCmd,
    kSdkCanId
  };

  struct JointData
  {
    uint8_t axis = 0;
    uint8_t joint_index = 0;

    double position = 0.0;
    double velocity = 0.0;
    double effort = 0.0;
    double status_word = 0.0;
    double operation_mode = 0.0;
    double error_code = 0.0;
    double current = 0.0;
    double temperature = 0.0;
    double raw_position = 0.0;

    double cmd_position = 0.0;
    double cmd_velocity = 0.0;
    double cmd_effort = 0.0;
    double cmd_set_enable = 0.0;
    double cmd_set_disable = 0.0;
    double cmd_reset_fault = 0.0;
    double cmd_set_operation_mode = 0.0;
    double cmd_set_calibration = 0.0;

    double prev_set_enable = 0.0;
    double prev_set_disable = 0.0;
    double prev_reset_fault = 0.0;
    double prev_set_operation_mode = 0.0;
    double prev_set_calibration = 0.0;

    double velocity_command_scale = 1.0;
    double velocity_state_scale = 1.0;
    double effort_command_scale = 1.0;
    double effort_state_scale = 1.0;
    double current_state_scale = 0.01;
    double raw_min = 0.0;
    double raw_max = 4096.0;
    double position_min = 0.0;
    double position_max = 1.5707963267948966;
    int16_t max_velocity_raw = 4096;
    uint8_t torque_limit_raw = 255;

    uint16_t raw_position_u16 = 0;
    int16_t raw_velocity_i16 = 0;
    uint16_t raw_current_u16 = 0;
    uint16_t axis_error_code = 0;
    uint8_t raw_effort_u8 = 0;
    uint8_t fault_byte = 0;
  };

  struct FrameReply
  {
    uint32_t can_id = 0;
    std::array<uint8_t, 64> payload{};
    std::size_t payload_size = 0;
  };

  bool parse_parameters();
  bool configure_joints();
  bool open_socket();
  void close_socket();
  bool ensure_socket();
  void discard_available_frames();
  void receive_available_frames();
  bool send_canfd_frame(uint32_t can_id, bool extended, const uint8_t * data, std::size_t size);

  bool send_native(uint8_t cmd, const uint8_t * payload, std::size_t payload_size);
  void process_native_frame(const struct canfd_frame & frame);
  void process_native_reply(uint8_t cmd, const uint8_t * payload, std::size_t payload_size);

  uint32_t make_sdk_can_id(bool write, uint8_t msg_type, uint8_t msg_id) const;
  bool send_sdk(bool write, uint8_t msg_type, uint8_t msg_id, const uint8_t * payload,
    std::size_t payload_size);
  void process_sdk_frame(const struct canfd_frame & frame);
  void process_sdk_reply(uint8_t msg_type, const uint8_t * payload, std::size_t payload_size);

  bool write_native_commands();
  bool write_sdk_commands();
  bool send_native_motion_command();
  bool send_sdk_motion_command();
  bool send_native_poll_requests(bool motion_feedback_expected);
  bool send_sdk_poll_requests();

  void update_positions_from_raw(const std::array<uint16_t, 10> & raw_positions);
  void update_full_state_native(const FrameReply & reply);
  void update_velocity_state(const FrameReply & reply);
  void update_torque_state(const FrameReply & reply);
  void update_current_state(const FrameReply & reply);
  void update_temperature_state(const FrameReply & reply);
  void update_error_state(const FrameReply & reply);
  uint16_t axis_fault_to_error_code(uint8_t axis, uint8_t fault_byte) const;
  void refresh_status_words();
  void initialize_commands_from_state();

  std::array<uint16_t, 10> command_positions_to_raw() const;
  std::array<int16_t, 10> position_mode_velocities_to_raw() const;
  std::array<uint8_t, 10> torque_limits_to_native_raw() const;
  std::array<uint8_t, 10> command_efforts_to_native_raw() const;
  std::array<int16_t, 10> command_efforts_to_native_force_raw() const;
  std::array<int16_t, 10> command_efforts_to_sdk_raw() const;
  uint16_t position_to_raw_linear(double position, const JointData & joint) const;
  double raw_to_position_linear(uint16_t raw, const JointData & joint) const;

  bool rising_edge(double current, double previous) const;
  std::array<uint8_t, 20> pack_native_position_payload(const std::array<uint16_t, 10> & positions)
    const;
  std::array<uint8_t, 50> pack_native_mixed_payload(
    const std::array<uint16_t, 10> & positions,
    const std::array<int16_t, 10> & velocities,
    const std::array<uint8_t, 10> & efforts) const;
  std::array<uint8_t, 20> pack_native_force_payload(
    const std::array<int16_t, 10> & efforts) const;
  std::array<uint8_t, 64> pack_sdk_velocity_payload(
    const std::array<int16_t, 10> & velocities) const;
  std::array<uint8_t, 64> pack_sdk_torque_payload(
    const std::array<int16_t, 10> & efforts) const;

  static bool parse_bool(const std::string & value);
  static uint16_t read_u16_le(const uint8_t * data);
  static int16_t read_i16_le(const uint8_t * data);
  static void write_u16_le(uint8_t * data, uint16_t value);
  static void write_i16_le(uint8_t * data, int16_t value);

  std::vector<JointData> joints_;
  std::vector<std::size_t> active_joint_indices_;
  std::unique_ptr<OmnihandCtrl> kinematics_;

  int socket_fd_ = -1;
  Protocol protocol_ = Protocol::kNativeCmd;
  std::string can_interface_ = "can0";
  uint32_t node_id_ = 0x009;
  uint32_t broadcast_id_ = 0x7FF;
  uint8_t sdk_device_id_ = 0x01;
  uint8_t sdk_product_id_ = 0x01;
  std::string logger_name_ = "OmniHandCanfdHardware";
  bool left_hand_ = true;
  bool use_kinematics_ = true;
  bool enabled_ = false;
  bool send_control_source_on_activate_ = true;
  uint8_t control_source_ = 0;
  bool read_aux_state_ = false;
  bool effort_state_from_current_ = false;
  bool use_velocity_cmd_as_max_velocity_ = false;
  bool use_effort_cmd_as_max_torque_ = false;
  int state_poll_divider_ = 0;
  int sdk_read_dlc_ = 64;
  uint8_t current_mode_ = 0;
  uint16_t global_error_code_ = 0;
  std::size_t control_cycle_ = 0;
  bool pending_clear_error_ = false;
  bool hardware_actived_ = false;
};

}  // namespace omnihand_driver_ros2

#endif  // OMNIHAND_DRIVER_ROS2__OMNIHAND_CANFD_HARDWARE_HPP_
