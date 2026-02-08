/**
 *    @file  three_dof_robot_hw.hpp
 *    @brief Brief description
 *
 *    @author  Carlos Suarez Zapico, carlossuarezzapico@gmail.com
 *
 *    @internal
 *    Created  CURRENT_DAY-02-2026
 *    Modification CURRENT_DAY-02-2026
 *    Project: HUMANOID
 *    Revision  ---
 * ==========
 */


#pragma once

#include <array>
#include <string>
#include <vector>
#include <memory>
#include <cstdint>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"

#include "serial_to_can/serial_to_can.hpp"
#include "can_motor_handler/can_motor_handler.hpp"

namespace three_dof_ros2_control_hw
{

class three_dof_HW : public hardware_interface::SystemInterface
{
    public:
      RCLCPP_SHARED_PTR_DEFINITIONS(three_dof_HW)

      hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
      std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
      std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

      hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
      hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
      hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

      hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
      hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

      ~three_dof_HW() override = default;

    private:
      // Serial / adapter
      int fd_{-1};
      std::string device_;
      int baudrate_{0};

      // Joints / IO
      static constexpr size_t N = 3;
      std::array<double, N> hw_fdb_pos_{0.0, 0.0, 0.0};
      std::array<double, N> hw_fdb_vel_{0.0, 0.0, 0.0};
      std::array<double, N> hw_fdb_eff_{0.0, 0.0, 0.0};     // measured (e.g., current amps)
      std::array<double, N> hw_cmd_eff_{0.0, 0.0, 0.0}; // commanded torque/current

      // Calibration / joint mapping
      std::array<double, N> initial_urdf_joint_pos_{0.0, 3.141592653589793, 3.141592653589793};
      std::array<double, N> bias_joint_pos_{0.0, 0.0, 0.0};
      std::array<int, N> dir_{-1, -1, -1};
      bool calibrated_{false};

      // Motor config
      std::array<int, N> motor_ids_{0x41, 0x42, 0x43};
      int16_t max_current_{100}; // matches your saturation usage

      // Motor handlers
      std::unique_ptr<can_motor::motor_io_can> m1_;
      std::unique_ptr<can_motor::motor_io_can> m2_;
      std::unique_ptr<can_motor::motor_io_can> m3_;

      // RX buffers
      std::vector<uint8_t> buffer_;
      std::vector<std::vector<uint8_t>> packets_;

      // Helper
      void close_device_();
      bool all_received_(const can_motor::timestamp_fdb & a,
                        const can_motor::timestamp_fdb & b,
                        const can_motor::timestamp_fdb & c) const;

      static double wrap_to_2pi_(double x);

      

};

}  // namespace three_dof_ros2_control_hw
