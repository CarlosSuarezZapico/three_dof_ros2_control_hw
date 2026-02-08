/**
 *    @file  three_dof_robot_hw.hxx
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


#include "three_dof_hw/three_dof_robot_hw.hpp"

#include "hardware_interface/types/hardware_interface_type_values.hpp"

#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <chrono>
#include <cctype> 

using serial_to_can::adapter_init;
using serial_to_can::send_data_frame;
using serial_to_can::extract_packets;


namespace three_dof_ros2_control_hw
{
    static constexpr size_t N = 3;

    static int parse_int_auto_base(const std::string & token)
    {
        // base=0 => accepts "0x.." (hex), "0.." (octal), or decimal
        std::size_t idx = 0;
        int value = std::stoi(token, &idx, 0);
        if (idx != token.size()) {
            throw std::runtime_error("Invalid integer token: " + token);
        }
        return value;
    }

    static std::string sanitize_list_string(std::string s)
    {
        // Accept strings like:
        //  "[0x41, 0x42, 0x43]" or "['0x41','0x42','0x43']" or "\"0x41,0x42,0x43\""
        s.erase(std::remove(s.begin(), s.end(), '['), s.end());
        s.erase(std::remove(s.begin(), s.end(), ']'), s.end());
        s.erase(std::remove(s.begin(), s.end(), '\''), s.end());
        s.erase(std::remove(s.begin(), s.end(), '\"'), s.end());
        s.erase(std::remove_if(s.begin(), s.end(),
                               [](unsigned char c){ return static_cast<bool>(std::isspace(c)); }),
                s.end());
        return s;
    }

    static void parse_int_array_auto_base(const std::string & s, std::array<int, N> & out)
    {
        if (s.empty()) return;

        std::string t = sanitize_list_string(s);

        size_t start = 0;
        for (size_t i = 0; i < N; ++i) {
            auto comma = t.find(',', start);
            auto token = (comma == std::string::npos) ? t.substr(start) : t.substr(start, comma - start);

            if (token.empty()) {
                throw std::runtime_error("Expected " + std::to_string(N) + " elements, got fewer");
            }

            out[i] = parse_int_auto_base(token);

            if (comma == std::string::npos) break;
            start = comma + 1;
        }
    }

    // Optional: strict validation for CAN IDs (0..255) + uniqueness
    static void validate_motor_ids(const std::array<int, N> & ids)
    {
        for (auto id : ids) {
            if (id < 0 || id > 255) {
                throw std::runtime_error("motor_id out of uint8 range: " + std::to_string(id));
            }
        }
        for (size_t i = 0; i < N; ++i) {
            for (size_t j = i + 1; j < N; ++j) {
                if (ids[i] == ids[j]) {
                    throw std::runtime_error("Duplicate motor_id: " + std::to_string(ids[i]));
                }
            }
        }
    }


    double three_dof_HW::wrap_to_2pi_(double x)
    {
              // Equivalent to your general_utils::wrapTo2Pi
              const double two_pi = 2.0 * M_PI;
              x = std::fmod(x, two_pi);
              if (x < 0.0) x += two_pi;
              return x;
    }

    void three_dof_HW::close_device_()
    {
              if (fd_ != -1) {
                ::close(fd_);
                fd_ = -1;
              }
    }

    bool three_dof_HW::all_received_(const can_motor::timestamp_fdb & a, const can_motor::timestamp_fdb & b, const can_motor::timestamp_fdb & c) const
    {
              return a.received && b.received && c.received;
    }

    hardware_interface::CallbackReturn three_dof_HW::on_init(const hardware_interface::HardwareInfo & info)
    {
              if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
                return hardware_interface::CallbackReturn::ERROR;
              }

              // Expect exactly 3 joints
              if (info_.joints.size() != N) {
                RCLCPP_ERROR(rclcpp::get_logger("three_dof_HW"), "Expected %zu joints, got %zu", N, info_.joints.size());
                return hardware_interface::CallbackReturn::ERROR;
              }

              // Required parameters (from ros2_control yaml):
              //  device, baudrate
              // Optional:
              //  motor_ids, dir, initial_urdf_joint_pos, max_current
              auto get_param = [&](const std::string & key) -> std::string {
                auto it = info_.hardware_parameters.find(key);
                return (it != info_.hardware_parameters.end()) ? it->second : "";
              };

              device_ = get_param("device");
              if (device_.empty()) {
                RCLCPP_ERROR(rclcpp::get_logger("three_dof_HW"), "Missing hardware parameter: device");
                return hardware_interface::CallbackReturn::ERROR;
              }

              {
                const auto s = get_param("baudrate");
                if (s.empty()) {
                  RCLCPP_ERROR(rclcpp::get_logger("three_dof_HW"), "Missing hardware parameter: baudrate");
                  return hardware_interface::CallbackReturn::ERROR;
                }
                baudrate_ = std::stoi(s);
              }

              // Optional arrays in comma-separated form
              auto parse_int_array = [](const std::string & s, std::array<int, N> & out) {
                if (s.empty()) return;
                size_t start = 0;
                for (size_t i = 0; i < N; ++i) {
                  auto comma = s.find(',', start);
                  auto token = (comma == std::string::npos) ? s.substr(start) : s.substr(start, comma - start);
                  out[i] = std::stoi(token);
                  if (comma == std::string::npos) break;
                  start = comma + 1;
                }
              };

              auto parse_double_array = [](const std::string & s, std::array<double, N> & out) {
                if (s.empty()) return;
                size_t start = 0;
                for (size_t i = 0; i < N; ++i) {
                  auto comma = s.find(',', start);
                  auto token = (comma == std::string::npos) ? s.substr(start) : s.substr(start, comma - start);
                  out[i] = std::stod(token);
                  if (comma == std::string::npos) break;
                  start = comma + 1;
                }
              };

              try {
                  parse_int_array_auto_base(get_param("motor_ids"), motor_ids_);
                  validate_motor_ids(motor_ids_);
              } catch (const std::exception & e) {
                  RCLCPP_ERROR(rclcpp::get_logger("three_dof_HW"), "Failed parsing motor_ids: %s", e.what());
                  return hardware_interface::CallbackReturn::ERROR;
              }

              // dir is typically -1/1, keep decimal parser (or also use auto_base; both work)
              parse_int_array(get_param("dir"), dir_);
              parse_double_array(get_param("initial_urdf_joint_pos"), initial_urdf_joint_pos_);

              {
                const auto s = get_param("max_current");
                if (!s.empty()) max_current_ = static_cast<int16_t>(std::stoi(s));
              }

              // Validate joint interfaces: position/velocity/effort states, effort command
              for (const auto & joint : info_.joints) {
                if (joint.command_interfaces.size() != 1 || joint.command_interfaces[0].name != hardware_interface::HW_IF_EFFORT) {
                  RCLCPP_ERROR(rclcpp::get_logger("three_dof_HW"), "Joint %s must have exactly 1 command interface: effort", joint.name.c_str());
                  return hardware_interface::CallbackReturn::ERROR;
                }
                // Require position, velocity, effort state
                bool has_pos=false, has_vel=false, has_eff=false;
                for (const auto & si : joint.state_interfaces) {
                  if (si.name == hardware_interface::HW_IF_POSITION) has_pos = true;
                  if (si.name == hardware_interface::HW_IF_VELOCITY) has_vel = true;
                  if (si.name == hardware_interface::HW_IF_EFFORT)   has_eff = true;
                }
                if (!(has_pos && has_vel && has_eff)) {
                  RCLCPP_ERROR(rclcpp::get_logger("three_dof_HW"), "Joint %s must have state interfaces: position, velocity, effort", joint.name.c_str());
                  return hardware_interface::CallbackReturn::ERROR;
                }
              }

              return hardware_interface::CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> three_dof_HW::export_state_interfaces()
    {
              std::vector<hardware_interface::StateInterface> states;
              states.reserve(N * 3);

              for (size_t i = 0; i < N; ++i) {
                states.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_fdb_pos_[i]);
                states.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_fdb_vel_[i]);
                states.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_EFFORT,   &hw_fdb_eff_[i]);
              }
              return states;
    }

    std::vector<hardware_interface::CommandInterface> three_dof_HW::export_command_interfaces()
    {
              std::vector<hardware_interface::CommandInterface> cmds;
              cmds.reserve(N);

              for (size_t i = 0; i < N; ++i) {
                cmds.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_cmd_eff_[i]);
              }
              return cmds;
    }

    hardware_interface::CallbackReturn three_dof_HW::on_configure(const rclcpp_lifecycle::State &)
    {
              // Open adapter
              fd_ = adapter_init(device_.c_str(), baudrate_);
              if (fd_ < 0) {
                RCLCPP_ERROR(rclcpp::get_logger("three_dof_HW"),
                            "Failed to open adapter device=%s baudrate=%d", device_.c_str(), baudrate_);
                return hardware_interface::CallbackReturn::ERROR;
              }

              // Create motor handlers
              m1_ = std::make_unique<can_motor::motor_io_can>(motor_ids_[0], can_motor::motor_model::K_TECH);
              m2_ = std::make_unique<can_motor::motor_io_can>(motor_ids_[1], can_motor::motor_model::K_TECH);
              m3_ = std::make_unique<can_motor::motor_io_can>(motor_ids_[2], can_motor::motor_model::K_TECH);

              // Clear errors (like your loop)
              for (int i = 0; i < 10; ++i) {
                m1_->cmd.clear_error_cmd();
                m2_->cmd.clear_error_cmd();
                m3_->cmd.clear_error_cmd();
              }

              calibrated_ = false;
              bias_joint_pos_ = {0.0, 0.0, 0.0};

              // Zero commands to be safe
              hw_cmd_eff_ = {0.0, 0.0, 0.0};

              return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn three_dof_HW::on_activate(const rclcpp_lifecycle::State &)
    {
              // Optional: you can force a first read cycle here if you want,
              // but usually controller_manager will call read() right away.
              return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn three_dof_HW::on_deactivate(const rclcpp_lifecycle::State &)
    {
              // Send zero effort on deactivate for safety
              hw_cmd_eff_ = {0.0, 0.0, 0.0};
              write(rclcpp::Time(0), rclcpp::Duration(0, 0));
              close_device_();
              return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::return_type three_dof_HW::write(const rclcpp::Time &, const rclcpp::Duration &)
    {
              if (fd_ < 0) return hardware_interface::return_type::ERROR;

              // Saturate and send effort/current commands (matches your set_torque_SAT usage)
              m1_->cmd.set_torque_SAT(hw_cmd_eff_[0], max_current_, -max_current_);
              m2_->cmd.set_torque_SAT(hw_cmd_eff_[1], max_current_, -max_current_);
              m3_->cmd.set_torque_SAT(hw_cmd_eff_[2], max_current_, -max_current_);

              send_data_frame(m1_->cmd.get_data_frame_cmd(), fd_);
              send_data_frame(m2_->cmd.get_data_frame_cmd(), fd_);
              send_data_frame(m3_->cmd.get_data_frame_cmd(), fd_);

              return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type three_dof_HW::read(const rclcpp::Time &, const rclcpp::Duration &)
    {
              if (fd_ < 0) return hardware_interface::return_type::ERROR;

              // Read serial → packets
              serial_to_can::readSerialUntilIdleTimeout2(fd_, buffer_, 0.5);
              packets_ = extract_packets(buffer_);

              // Decipher frames
              for (const auto & packet : packets_) {
                if (packet.size() < 3) continue;
                const uint8_t id = packet[2];

                if (id == static_cast<uint8_t>(motor_ids_[0])) {
                  m1_->fdb.decipher_frame_motor(packet);
                } else if (id == static_cast<uint8_t>(motor_ids_[1])) {
                  m2_->fdb.decipher_frame_motor(packet);
                } else if (id == static_cast<uint8_t>(motor_ids_[2])) {
                  m3_->fdb.decipher_frame_motor(packet);
                }
              }

              const auto f1 = m1_->fdb.get_fdb_data();
              const auto f2 = m2_->fdb.get_fdb_data();
              const auto f3 = m3_->fdb.get_fdb_data();

              // Perform one-time calibration once all motors have valid feedback
              if (!calibrated_ && all_received_(f1, f2, f3)) {
                bias_joint_pos_[0] = wrap_to_2pi_(initial_urdf_joint_pos_[0] - double(dir_[0]) * f1.angle_rad);
                bias_joint_pos_[1] = wrap_to_2pi_(initial_urdf_joint_pos_[1] - double(dir_[1]) * f2.angle_rad);
                bias_joint_pos_[2] = wrap_to_2pi_(initial_urdf_joint_pos_[2] - double(dir_[2]) * f3.angle_rad);
                calibrated_ = true;
                RCLCPP_INFO(rclcpp::get_logger("three_dof_HW"), "Calibration complete (bias computed).");
              }

              // Publish states into ros2_control
              if (calibrated_) {
                hw_fdb_pos_[0] = wrap_to_2pi_(double(dir_[0]) * f1.angle_rad + bias_joint_pos_[0]);
                hw_fdb_pos_[1] = wrap_to_2pi_(double(dir_[1]) * f2.angle_rad + bias_joint_pos_[1]);
                hw_fdb_pos_[2] = wrap_to_2pi_(double(dir_[2]) * f3.angle_rad + bias_joint_pos_[2]);
              } else {
                // Before calibrated, publish raw angles (optional)
                hw_fdb_pos_[0] = f1.angle_rad;
                hw_fdb_pos_[1] = f2.angle_rad;
                hw_fdb_pos_[2] = f3.angle_rad;
              }

              hw_fdb_vel_[0] = f1.angular_vel_rad_s;
              hw_fdb_vel_[1] = f2.angular_vel_rad_s;
              hw_fdb_vel_[2] = f3.angular_vel_rad_s;

              // You used "current_amps" as effort feedback; keep same semantics
              hw_fdb_eff_[0] = f1.current_amps;
              hw_fdb_eff_[1] = f2.current_amps;
              hw_fdb_eff_[2] = f3.current_amps;

              buffer_.clear();
              packets_.clear();

              return hardware_interface::return_type::OK;
    }

}  // namespace three_dof_ros2_control_hw
