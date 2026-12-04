// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

/**
 * @file class_taxonomy.hpp
 * @brief Labels and groups of traffic-light and traffic-sign classifications
 */

#pragma once

#include <cstdint>
#include <string>

#include <perception_msgs/msg/object_classification.hpp>

namespace perception_msgs {

namespace object_access {

using perception_msgs::msg::ObjectClassification;

/**
 * @brief Get the label of a traffic-light or traffic-sign classification type.
 *
 * @param id ObjectClassification type
 * @return std::string lower-case constant name, empty for all other types
 */
inline std::string taxonomyLabel(const uint8_t id) {
  switch (id) {
    case ObjectClassification::TRAFFIC_LIGHT:
      return "traffic_light";
    case ObjectClassification::TRAFFIC_LIGHT_OFF:
      return "traffic_light_off";
    case ObjectClassification::TRAFFIC_LIGHT_RED_FLASHING:
      return "traffic_light_red_flashing";
    case ObjectClassification::TRAFFIC_LIGHT_YELLOW_FLASHING:
      return "traffic_light_yellow_flashing";
    case ObjectClassification::TRAFFIC_LIGHT_RED:
      return "traffic_light_red";
    case ObjectClassification::TRAFFIC_LIGHT_RED_STRAIGHT:
      return "traffic_light_red_straight";
    case ObjectClassification::TRAFFIC_LIGHT_RED_LEFT:
      return "traffic_light_red_left";
    case ObjectClassification::TRAFFIC_LIGHT_RED_RIGHT:
      return "traffic_light_red_right";
    case ObjectClassification::TRAFFIC_LIGHT_RED_STRAIGHT_LEFT:
      return "traffic_light_red_straight_left";
    case ObjectClassification::TRAFFIC_LIGHT_RED_STRAIGHT_RIGHT:
      return "traffic_light_red_straight_right";
    case ObjectClassification::TRAFFIC_LIGHT_RED_PEDESTRIAN:
      return "traffic_light_red_pedestrian";
    case ObjectClassification::TRAFFIC_LIGHT_RED_BICYCLE:
      return "traffic_light_red_bicycle";
    case ObjectClassification::TRAFFIC_LIGHT_RED_PEDESTRIAN_BICYCLE:
      return "traffic_light_red_pedestrian_bicycle";
    case ObjectClassification::TRAFFIC_LIGHT_RED_OTHER:
      return "traffic_light_red_other";
    case ObjectClassification::TRAFFIC_LIGHT_RED_YELLOW:
      return "traffic_light_red_yellow";
    case ObjectClassification::TRAFFIC_LIGHT_RED_YELLOW_STRAIGHT:
      return "traffic_light_red_yellow_straight";
    case ObjectClassification::TRAFFIC_LIGHT_RED_YELLOW_LEFT:
      return "traffic_light_red_yellow_left";
    case ObjectClassification::TRAFFIC_LIGHT_RED_YELLOW_RIGHT:
      return "traffic_light_red_yellow_right";
    case ObjectClassification::TRAFFIC_LIGHT_RED_YELLOW_STRAIGHT_LEFT:
      return "traffic_light_red_yellow_straight_left";
    case ObjectClassification::TRAFFIC_LIGHT_RED_YELLOW_STRAIGHT_RIGHT:
      return "traffic_light_red_yellow_straight_right";
    case ObjectClassification::TRAFFIC_LIGHT_RED_YELLOW_BICYCLE:
      return "traffic_light_red_yellow_bicycle";
    case ObjectClassification::TRAFFIC_LIGHT_RED_YELLOW_OTHER:
      return "traffic_light_red_yellow_other";
    case ObjectClassification::TRAFFIC_LIGHT_YELLOW:
      return "traffic_light_yellow";
    case ObjectClassification::TRAFFIC_LIGHT_YELLOW_STRAIGHT:
      return "traffic_light_yellow_straight";
    case ObjectClassification::TRAFFIC_LIGHT_YELLOW_LEFT:
      return "traffic_light_yellow_left";
    case ObjectClassification::TRAFFIC_LIGHT_YELLOW_RIGHT:
      return "traffic_light_yellow_right";
    case ObjectClassification::TRAFFIC_LIGHT_YELLOW_STRAIGHT_LEFT:
      return "traffic_light_yellow_straight_left";
    case ObjectClassification::TRAFFIC_LIGHT_YELLOW_STRAIGHT_RIGHT:
      return "traffic_light_yellow_straight_right";
    case ObjectClassification::TRAFFIC_LIGHT_YELLOW_BICYCLE:
      return "traffic_light_yellow_bicycle";
    case ObjectClassification::TRAFFIC_LIGHT_YELLOW_OTHER:
      return "traffic_light_yellow_other";
    case ObjectClassification::TRAFFIC_LIGHT_GREEN:
      return "traffic_light_green";
    case ObjectClassification::TRAFFIC_LIGHT_GREEN_STRAIGHT:
      return "traffic_light_green_straight";
    case ObjectClassification::TRAFFIC_LIGHT_GREEN_LEFT:
      return "traffic_light_green_left";
    case ObjectClassification::TRAFFIC_LIGHT_GREEN_RIGHT:
      return "traffic_light_green_right";
    case ObjectClassification::TRAFFIC_LIGHT_GREEN_STRAIGHT_LEFT:
      return "traffic_light_green_straight_left";
    case ObjectClassification::TRAFFIC_LIGHT_GREEN_STRAIGHT_RIGHT:
      return "traffic_light_green_straight_right";
    case ObjectClassification::TRAFFIC_LIGHT_GREEN_PEDESTRIAN:
      return "traffic_light_green_pedestrian";
    case ObjectClassification::TRAFFIC_LIGHT_GREEN_BICYCLE:
      return "traffic_light_green_bicycle";
    case ObjectClassification::TRAFFIC_LIGHT_GREEN_PEDESTRIAN_BICYCLE:
      return "traffic_light_green_pedestrian_bicycle";
    case ObjectClassification::TRAFFIC_LIGHT_GREEN_OTHER:
      return "traffic_light_green_other";
    case ObjectClassification::TRAFFIC_SIGN:
      return "traffic_sign";
    case ObjectClassification::TRAFFIC_SIGN_STOP:
      return "traffic_sign_stop";
    case ObjectClassification::TRAFFIC_SIGN_GIVE_WAY:
      return "traffic_sign_give_way";
    case ObjectClassification::TRAFFIC_SIGN_PRIORITY_ROAD:
      return "traffic_sign_priority_road";
    case ObjectClassification::TRAFFIC_SIGN_PRIORITY_AT_NEXT_INTERSECTION:
      return "traffic_sign_priority_at_next_intersection";
    case ObjectClassification::TRAFFIC_SIGN_NO_ENTRY:
      return "traffic_sign_no_entry";
    case ObjectClassification::TRAFFIC_SIGN_NO_VEHICLES:
      return "traffic_sign_no_vehicles";
    case ObjectClassification::TRAFFIC_SIGN_NO_GOODS_VEHICLES_OVER_3_5_T:
      return "traffic_sign_no_goods_vehicles_over_3_5_t";
    case ObjectClassification::TRAFFIC_SIGN_NO_OVERTAKING:
      return "traffic_sign_no_overtaking";
    case ObjectClassification::TRAFFIC_SIGN_NO_OVERTAKING_GOODS_VEHICLES:
      return "traffic_sign_no_overtaking_goods_vehicles";
    case ObjectClassification::TRAFFIC_SIGN_END_NO_OVERTAKING:
      return "traffic_sign_end_no_overtaking";
    case ObjectClassification::TRAFFIC_SIGN_END_NO_OVERTAKING_GOODS_VEHICLES:
      return "traffic_sign_end_no_overtaking_goods_vehicles";
    case ObjectClassification::TRAFFIC_SIGN_END_ALL_SPEED_AND_OVERTAKING_RESTRICTIONS:
      return "traffic_sign_end_all_speed_and_overtaking_restrictions";
    case ObjectClassification::TRAFFIC_SIGN_SPEED_LIMIT_20_KMH:
      return "traffic_sign_speed_limit_20_kmh";
    case ObjectClassification::TRAFFIC_SIGN_SPEED_LIMIT_30_KMH:
      return "traffic_sign_speed_limit_30_kmh";
    case ObjectClassification::TRAFFIC_SIGN_SPEED_LIMIT_50_KMH:
      return "traffic_sign_speed_limit_50_kmh";
    case ObjectClassification::TRAFFIC_SIGN_SPEED_LIMIT_60_KMH:
      return "traffic_sign_speed_limit_60_kmh";
    case ObjectClassification::TRAFFIC_SIGN_SPEED_LIMIT_70_KMH:
      return "traffic_sign_speed_limit_70_kmh";
    case ObjectClassification::TRAFFIC_SIGN_SPEED_LIMIT_80_KMH:
      return "traffic_sign_speed_limit_80_kmh";
    case ObjectClassification::TRAFFIC_SIGN_SPEED_LIMIT_100_KMH:
      return "traffic_sign_speed_limit_100_kmh";
    case ObjectClassification::TRAFFIC_SIGN_SPEED_LIMIT_120_KMH:
      return "traffic_sign_speed_limit_120_kmh";
    case ObjectClassification::TRAFFIC_SIGN_END_SPEED_LIMIT_80_KMH:
      return "traffic_sign_end_speed_limit_80_kmh";
    case ObjectClassification::TRAFFIC_SIGN_DANGER:
      return "traffic_sign_danger";
    case ObjectClassification::TRAFFIC_SIGN_CURVE_LEFT:
      return "traffic_sign_curve_left";
    case ObjectClassification::TRAFFIC_SIGN_CURVE_RIGHT:
      return "traffic_sign_curve_right";
    case ObjectClassification::TRAFFIC_SIGN_DOUBLE_CURVE_FIRST_LEFT:
      return "traffic_sign_double_curve_first_left";
    case ObjectClassification::TRAFFIC_SIGN_UNEVEN_ROAD:
      return "traffic_sign_uneven_road";
    case ObjectClassification::TRAFFIC_SIGN_SLIPPERY_ROAD:
      return "traffic_sign_slippery_road";
    case ObjectClassification::TRAFFIC_SIGN_ROAD_NARROWS_RIGHT:
      return "traffic_sign_road_narrows_right";
    case ObjectClassification::TRAFFIC_SIGN_ROAD_WORKS:
      return "traffic_sign_road_works";
    case ObjectClassification::TRAFFIC_SIGN_TRAFFIC_SIGNALS:
      return "traffic_sign_traffic_signals";
    case ObjectClassification::TRAFFIC_SIGN_PEDESTRIANS:
      return "traffic_sign_pedestrians";
    case ObjectClassification::TRAFFIC_SIGN_CHILDREN:
      return "traffic_sign_children";
    case ObjectClassification::TRAFFIC_SIGN_CYCLISTS:
      return "traffic_sign_cyclists";
    case ObjectClassification::TRAFFIC_SIGN_ICE_OR_SNOW:
      return "traffic_sign_ice_or_snow";
    case ObjectClassification::TRAFFIC_SIGN_WILD_ANIMALS:
      return "traffic_sign_wild_animals";
    case ObjectClassification::TRAFFIC_SIGN_TURN_RIGHT:
      return "traffic_sign_turn_right";
    case ObjectClassification::TRAFFIC_SIGN_TURN_LEFT:
      return "traffic_sign_turn_left";
    case ObjectClassification::TRAFFIC_SIGN_STRAIGHT_AHEAD:
      return "traffic_sign_straight_ahead";
    case ObjectClassification::TRAFFIC_SIGN_STRAIGHT_OR_RIGHT:
      return "traffic_sign_straight_or_right";
    case ObjectClassification::TRAFFIC_SIGN_STRAIGHT_OR_LEFT:
      return "traffic_sign_straight_or_left";
    case ObjectClassification::TRAFFIC_SIGN_KEEP_RIGHT:
      return "traffic_sign_keep_right";
    case ObjectClassification::TRAFFIC_SIGN_KEEP_LEFT:
      return "traffic_sign_keep_left";
    case ObjectClassification::TRAFFIC_SIGN_ROUNDABOUT:
      return "traffic_sign_roundabout";
    default:
      return "";
  }
}

/**
 * @brief Get the traffic-light classification type of a traffic-light classifier label.
 *
 * @param label classifier label, e.g. "red" or "left,red,straight"
 * @return uint8_t ObjectClassification type, TRAFFIC_LIGHT for unknown labels
 */
inline uint8_t trafficLightClass(const std::string& label) {
  // Compound labels (red circle with green arrows) map to the most restrictive lamp, the red circle.
  if (label == "red" || label == "left,red" || label == "left,red,straight" || label == "red,right" ||
      label == "red,straight" || label == "red,right,straight" || label == "red,up_left" || label == "red,up_right")
    return ObjectClassification::TRAFFIC_LIGHT_RED;
  if (label == "yellow") return ObjectClassification::TRAFFIC_LIGHT_YELLOW;
  if (label == "red,yellow") return ObjectClassification::TRAFFIC_LIGHT_RED_YELLOW;
  if (label == "green") return ObjectClassification::TRAFFIC_LIGHT_GREEN;
  if (label == "off") return ObjectClassification::TRAFFIC_LIGHT_OFF;
  return ObjectClassification::TRAFFIC_LIGHT;
}

/**
 * @brief Check if a classification type denotes a traffic light.
 *
 * @param id ObjectClassification type
 * @return bool
 */
inline bool isTrafficLightClass(const uint8_t id) {
  return id >= ObjectClassification::TRAFFIC_LIGHT && id <= ObjectClassification::TRAFFIC_LIGHT_GREEN_OTHER;
}

/**
 * @brief Check if a classification type denotes a traffic sign.
 *
 * @param id ObjectClassification type
 * @return bool
 */
inline bool isTrafficSignClass(const uint8_t id) {
  return id >= ObjectClassification::TRAFFIC_SIGN && id <= ObjectClassification::TRAFFIC_SIGN_ROUNDABOUT;
}

/**
 * @brief Get the color group of a traffic-light classification type.
 *
 * Classes with a pictogram and flashing lights belong to the group of their color.
 *
 * @param id ObjectClassification type
 * @return uint8_t 0 unknown, 1 red, 2 red-yellow, 3 yellow, 4 green, 255 off
 */
inline uint8_t trafficLightColor(const uint8_t id) {
  using C = ObjectClassification;
  if (id == C::TRAFFIC_LIGHT_OFF) return 255;
  if (id == C::TRAFFIC_LIGHT_RED_FLASHING || (id >= C::TRAFFIC_LIGHT_RED && id <= C::TRAFFIC_LIGHT_RED_OTHER)) return 1;
  if (id >= C::TRAFFIC_LIGHT_RED_YELLOW && id <= C::TRAFFIC_LIGHT_RED_YELLOW_OTHER) return 2;
  if (id == C::TRAFFIC_LIGHT_YELLOW_FLASHING || (id >= C::TRAFFIC_LIGHT_YELLOW && id <= C::TRAFFIC_LIGHT_YELLOW_OTHER))
    return 3;
  if (id >= C::TRAFFIC_LIGHT_GREEN && id <= C::TRAFFIC_LIGHT_GREEN_OTHER) return 4;
  return 0;
}

}  // namespace object_access

}  // namespace perception_msgs
