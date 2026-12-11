// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

/**
 * @file class_taxonomy.hpp
 * @brief Class names, numeric codes and traffic-light/sign groups
 */

#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include <perception_msgs_utils/detail/class_names.hpp>
#include <vision_msgs/msg/object_hypothesis.hpp>

namespace perception_msgs {
namespace object_access {

using perception_msgs::msg::ObjectClassification;

namespace detail {

inline const ClassificationName* classDefinition(uint8_t type) {
  // The last declared name is canonical when multiple constants share a code.
  const ClassificationName* result = nullptr;
  for (const auto& entry : kClassNames)
    if (entry.type == type) result = &entry;
  return result;
}

}  // namespace detail

/** Constant name used as a string class ID. Empty for unregistered numeric values. */
inline std::string className(uint8_t type) {
  const auto* entry = detail::classDefinition(type);
  return entry ? entry->name : "";
}

/** Whether the canonical class name is marked DEPRECATED in the message definition. */
inline bool isDeprecatedClass(uint8_t type) {
  const auto* entry = detail::classDefinition(type);
  return entry && entry->deprecated;
}

/** Exact numeric projection, including deprecated aliases; false for undeclared names. */
inline bool classId(const std::string& id, uint8_t& type) {
  for (const auto& entry : detail::kClassNames) {
    if (id == entry.name) {
      type = entry.type;
      return true;
    }
  }
  return false;
}

/**
 * @brief Get the traffic-light classification type of a traffic-light classifier label.
 *
 * @param label exact classifier label, e.g. "red"; unsupported compound configurations remain unknown
 * @return uint8_t ObjectClassification type, TRAFFIC_LIGHT for unknown labels
 */
inline uint8_t trafficLightClass(const std::string& label) {
  if (label == "red") return ObjectClassification::TRAFFIC_LIGHT_RED;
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
  const auto name = className(id);
  return name == "TRAFFIC_LIGHT" || name.rfind("TRAFFIC_LIGHT_", 0) == 0;
}

/**
 * @brief Check if a classification type denotes a traffic sign.
 *
 * @param id ObjectClassification type
 * @return bool
 */
inline bool isTrafficSignClass(const uint8_t id) {
  const auto name = className(id);
  return name == "TRAFFIC_SIGN" || name.rfind("TRAFFIC_SIGN_", 0) == 0;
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
  const auto name = className(id);
  for (const auto& group : {std::pair{"TRAFFIC_LIGHT_RED_YELLOW", uint8_t{2}},
                            std::pair{"TRAFFIC_LIGHT_RED", uint8_t{1}},
                            std::pair{"TRAFFIC_LIGHT_YELLOW", uint8_t{3}},
                            std::pair{"TRAFFIC_LIGHT_GREEN", uint8_t{4}},
                            std::pair{"TRAFFIC_LIGHT_OFF", uint8_t{255}}}) {
    const std::string prefix = group.first;
    if (name == prefix || name.rfind(prefix + "_", 0) == 0) return group.second;
  }
  return 0;
}

/** Map an ordered subtype offset to a declared traffic-sign class; 0 means TRAFFIC_SIGN. */
inline uint8_t trafficSignClass(unsigned int subtype) {
  if (subtype > std::numeric_limits<uint8_t>::max() - ObjectClassification::TRAFFIC_SIGN ||
      !isTrafficSignClass(ObjectClassification::TRAFFIC_SIGN + subtype))
    throw std::invalid_argument("Unknown traffic-sign subtype");
  return ObjectClassification::TRAFFIC_SIGN + subtype;
}

/** Refine P(parent|object) with P(subtype|parent,object).
 * The caller supplies the subtype relationship; class IDs need not encode a hierarchy.
 */
inline vision_msgs::msg::ObjectHypothesis refineClassification(
    const vision_msgs::msg::ObjectHypothesis& parent, const std::string& child_id, double conditional_probability) {
  uint8_t parent_type, child_type;
  if (!classId(parent.class_id, parent_type) || !classId(child_id, child_type) || parent_type == child_type ||
      !std::isfinite(parent.score) || parent.score < 0 || parent.score > 1 ||
      !std::isfinite(conditional_probability) || conditional_probability < 0 || conditional_probability > 1)
    throw std::invalid_argument("Invalid conditional classification");
  vision_msgs::msg::ObjectHypothesis result;
  result.class_id = child_id;
  result.score = parent.score * conditional_probability;
  return result;
}

}  // namespace object_access

}  // namespace perception_msgs
