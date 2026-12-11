// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include "perception_msgs/displays/traffic_sign/traffic_sign_display.hpp"

namespace perception_msgs {
namespace displays {

TrafficSignDisplay::TrafficSignDisplay()
    : TrafficControlDisplay("sign", object_access::isTrafficSignClass) {}

}  // namespace displays
}  // namespace perception_msgs

#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(perception_msgs::displays::TrafficSignDisplay, rviz_common::Display)
