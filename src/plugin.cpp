/**
 *    @file  plugin.cpp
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

#include "pluginlib/class_list_macros.hpp"
#include "three_dof_hw/three_dof_robot_hw.hpp"

PLUGINLIB_EXPORT_CLASS(
  three_dof_ros2_control_hw::three_dof_HW,
  hardware_interface::SystemInterface
)