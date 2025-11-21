/****************************************************************************
 * Copyright (c) 2023 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#pragma once

#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

using ModeID = uint8_t;  ///< Mode ID, corresponds to nav_state
static constexpr ModeID MODE_ID_INVALID = 0xff;
static constexpr ModeID MODE_ID_STABILIZED = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_STAB;
static constexpr ModeID MODE_ID_ALTITUDE = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_ALTCTL;
static constexpr ModeID MODE_ID_POSITION = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL;
static constexpr ModeID MODE_ID_TAKEOFF = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_TAKEOFF;
static constexpr ModeID MODE_ID_DESCEND = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_DESCEND;
static constexpr ModeID MODE_ID_LAND = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LAND;
static constexpr ModeID MODE_ID_RETURN_TO_LAUNCH =
    px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_RTL;
static constexpr ModeID MODE_ID_PRECISION_LAND =
    px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_PRECLAND;
static constexpr ModeID MODE_ID_LOITER = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_AUTO_LOITER;
