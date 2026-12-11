// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include "perception_msgs/displays/traffic_light/traffic_light_display.hpp"

namespace perception_msgs {
namespace displays {

TrafficLightDisplay::TrafficLightDisplay()
    : TrafficControlDisplay("light", object_access::isTrafficLightClass) {}

}  // namespace displays
}  // namespace perception_msgs

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(perception_msgs::displays::TrafficLightDisplay, rviz_common::Display)
