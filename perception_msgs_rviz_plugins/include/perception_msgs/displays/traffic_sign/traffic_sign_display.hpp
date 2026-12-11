// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#pragma once

#include "perception_msgs/displays/detail/traffic_control_display.hpp"
#include "perception_msgs/rendering/traffic_sign/traffic_sign.hpp"

namespace perception_msgs {
namespace displays {

/** Displays traffic signs from a perception_msgs::ObjectList message. */
class TrafficSignDisplay : public detail::TrafficControlDisplay<rendering::TrafficSign> {
  Q_OBJECT

 public:
  TrafficSignDisplay();
};

}  // namespace displays
}  // namespace perception_msgs
