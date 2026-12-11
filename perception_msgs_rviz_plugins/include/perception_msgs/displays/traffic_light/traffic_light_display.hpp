// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#pragma once

#include "perception_msgs/displays/detail/traffic_control_display.hpp"
#include "perception_msgs/rendering/traffic_light/traffic_light.hpp"

namespace perception_msgs {
namespace displays {

/** Displays traffic lights from a perception_msgs::ObjectList message. */
class TrafficLightDisplay : public detail::TrafficControlDisplay<rendering::TrafficLight> {
  Q_OBJECT

 public:
  TrafficLightDisplay();
};

}  // namespace displays
}  // namespace perception_msgs
