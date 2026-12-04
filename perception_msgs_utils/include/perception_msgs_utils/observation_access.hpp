// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

/**
 * @file observation_access.hpp
 * @brief Validation of and access to object observations
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include <perception_msgs_utils/class_taxonomy.hpp>
#include <perception_msgs_utils/object_access.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/msg/region_of_interest.hpp>
#include <vision_msgs/msg/bounding_box2_d.hpp>

namespace perception_msgs {

namespace object_access {

/**
 * @brief Check if a state model describes metric geometry.
 *
 * @param id model ID
 * @return bool
 */
inline bool isMetricModel(const uint8_t id) {
  return id == EGO::MODEL_ID || id == EGORWS::MODEL_ID || id == ISCACTR::MODEL_ID || id == HEXAMOTION::MODEL_ID;
}

/**
 * @brief Check a BOX2D state for consistent dimensions, acquisition header, box and source image size.
 *
 * @param state
 * @throws std::invalid_argument if the state is not a valid BOX2D state
 */
inline void sanityCheckBox2D(const ObjectState& state) {
  if (state.model_id != BOX2D::MODEL_ID || state.continuous_state.size() != BOX2D::CONTINUOUS_STATE_SIZE ||
      state.discrete_state.size() != BOX2D::DISCRETE_STATE_SIZE || state.header.frame_id.empty() ||
      state.header.stamp.sec < 0 || state.header.stamp.nanosec >= 1000000000u || state.sensor_id.size() != 1)
    throw std::invalid_argument("BOX2D requires five coordinates, two image dimensions and one acquisition sensor");
  const auto& c = state.continuous_state;
  const auto& d = state.discrete_state;
  if (!std::all_of(c.begin(), c.end(), [](const double x) { return std::isfinite(x); }) || c[BOX2D::WIDTH] <= 0 ||
      c[BOX2D::HEIGHT] <= 0 || d[BOX2D::IMAGE_WIDTH] <= 0 || d[BOX2D::IMAGE_HEIGHT] <= 0 ||
      d[BOX2D::IMAGE_WIDTH] > UINT32_MAX || d[BOX2D::IMAGE_HEIGHT] > UINT32_MAX)
    throw std::invalid_argument("Invalid BOX2D box or source dimensions");
  if (!state.continuous_state_covariance.empty() &&
      state.continuous_state_covariance.size() != size_t(BOX2D::CONTINUOUS_STATE_SIZE) * BOX2D::CONTINUOUS_STATE_SIZE)
    throw std::invalid_argument("BOX2D covariance must be empty or 5x5");
}

/**
 * @brief Check the ROI of an image observation against the source image size of its BOX2D state.
 *
 * @param roi
 * @param state valid BOX2D state of the observed object
 * @throws std::invalid_argument if the ROI exceeds the source image or requests rectification
 */
inline void sanityCheckObservationRoi(const sensor_msgs::msg::RegionOfInterest& roi, const ObjectState& state) {
  const auto& d = state.discrete_state;
  if (roi.do_rectify || uint64_t(roi.x_offset) + roi.width > uint64_t(d[BOX2D::IMAGE_WIDTH]) ||
      uint64_t(roi.y_offset) + roi.height > uint64_t(d[BOX2D::IMAGE_HEIGHT]))
    throw std::invalid_argument("Observation ROI exceeds the source image or requests rectification");
}

/**
 * @brief Check an image payload of an image observation against its ROI and BOX2D state.
 *
 * An absent payload has no data and zero dimensions and stride.
 *
 * @param pixels crop or mask
 * @param roi region of the source image covered by the payload
 * @param state BOX2D state of the observed object
 * @param mask whether the payload is an instance mask, which must be mono8
 * @throws std::invalid_argument if the payload is invalid
 */
inline void sanityCheckObservationImage(const sensor_msgs::msg::Image& pixels,
                                        const sensor_msgs::msg::RegionOfInterest& roi, const ObjectState& state,
                                        const bool mask) {
  if (pixels.data.empty()) {
    if (pixels.width || pixels.height || pixels.step)
      throw std::invalid_argument("Absent image payload must have zero dimensions and stride");
    return;
  }
  if (pixels.header != state.header || !pixels.width || !pixels.height || !roi.width || !roi.height ||
      uint64_t(pixels.step) * pixels.height != pixels.data.size() ||
      pixels.is_bigendian > 1)
    throw std::invalid_argument("Invalid observation image header, ROI or storage");
  const auto channels = sensor_msgs::image_encodings::numChannels(pixels.encoding);
  const auto bits = sensor_msgs::image_encodings::bitDepth(pixels.encoding);
  if (channels <= 0 || bits <= 0 || pixels.step < (uint64_t(pixels.width) * channels * bits + 7) / 8 ||
      (mask && pixels.encoding != "mono8"))
    throw std::invalid_argument("Invalid image encoding or stride; mask must be mono8");
}

/**
 * @brief Check an object with observation for valid probabilities, geometry and payload layout.
 *
 * Exactly one observation is required. An image observation requires a BOX2D state, a point-cloud observation a
 * metric state model. The state and the observation payloads share the same acquisition header.
 *
 * @param entry
 * @throws std::invalid_argument if the entry is invalid
 */
inline void sanityCheckObjectObservation(const ObjectWithObservation& entry) {
  const auto& observation = entry.observation;
  const auto& state = entry.object.state;
  if (!std::isfinite(entry.object.existence_probability) || entry.object.existence_probability < 0.0 ||
      entry.object.existence_probability > 1.0)
    throw std::invalid_argument("Invalid detector existence probability");
  for (const auto& classification : state.classifications)
    if (!std::isfinite(classification.probability) || classification.probability < 0.0 ||
        classification.probability > 1.0)
      throw std::invalid_argument("Invalid semantic probability");
  if (observation.image.size() + observation.point_cloud.size() != 1)
    throw std::invalid_argument("Exactly one image or point cloud observation is required");
  if (!observation.image.empty()) {
    sanityCheckBox2D(state);
    const auto& image = observation.image.front();
    sanityCheckObservationRoi(image.roi, state);
    sanityCheckObservationImage(image.crop, image.roi, state, false);
    sanityCheckObservationImage(image.mask, image.roi, state, true);
    return;
  }
  if (!isMetricModel(state.model_id) ||
      state.continuous_state.size() != size_t(getContinuousStateSize(state.model_id)) ||
      state.discrete_state.size() != size_t(getDiscreteStateSize(state.model_id)) || state.sensor_id.size() != 1 ||
      state.header.frame_id.empty() || state.header.stamp.sec < 0 || state.header.stamp.nanosec >= 1000000000u)
    throw std::invalid_argument("Point observations require a metric state and one acquisition sensor");
  sanityCheckFullState(state);
  const auto& points = observation.point_cloud.front().points;
  if (points.header != state.header || uint64_t(points.row_step) * points.height != points.data.size() ||
      points.row_step < uint64_t(points.point_step) * points.width ||
      (points.width && (!points.point_step || !points.height || points.fields.empty())))
    throw std::invalid_argument("Invalid point cloud layout or acquisition header");
  for (const auto& field : points.fields) {
    // size in bytes of each sensor_msgs::msg::PointField datatype
    static constexpr uint8_t sizes[] = {0, 1, 1, 2, 2, 4, 4, 4, 8};
    if (field.datatype == 0 || field.datatype > sensor_msgs::msg::PointField::FLOAT64 || !field.count ||
        field.name.empty() ||
        uint64_t(field.offset) + uint64_t(field.count) * sizes[field.datatype] > points.point_step)
      throw std::invalid_argument("Point field exceeds the point layout");
  }
}

/**
 * @brief Zero-copy view of the source geometry and image payloads of an image observation.
 *
 * The references point into the viewed entry, which must outlive the view.
 */
struct ImageObservationView {
  const std_msgs::msg::Header& header;
  uint64_t sensor_id;
  uint32_t image_width, image_height;
  vision_msgs::msg::BoundingBox2D bounding_box;
  sensor_msgs::msg::RegionOfInterest roi;
  const sensor_msgs::msg::Image& crop;
  const sensor_msgs::msg::Image& mask;
};

/**
 * @brief Get a validated view of an image observation.
 *
 * @param entry
 * @return ImageObservationView
 * @throws std::invalid_argument if the entry is invalid or not an image observation
 */
inline ImageObservationView imageView(const ObjectWithObservation& entry) {
  sanityCheckObjectObservation(entry);
  if (entry.observation.image.empty()) throw std::invalid_argument("Expected an image observation");
  const auto& state = entry.object.state;
  const auto& c = state.continuous_state;
  const auto& d = state.discrete_state;
  const auto& pixels = entry.observation.image.front();
  vision_msgs::msg::BoundingBox2D box;
  box.center.position.x = c[BOX2D::CENTER_X];
  box.center.position.y = c[BOX2D::CENTER_Y];
  box.center.theta = c[BOX2D::ROTATION];
  box.size_x = c[BOX2D::WIDTH];
  box.size_y = c[BOX2D::HEIGHT];
  return {state.header,
          state.sensor_id.front(),
          static_cast<uint32_t>(d[BOX2D::IMAGE_WIDTH]),
          static_cast<uint32_t>(d[BOX2D::IMAGE_HEIGHT]),
          box,
          pixels.roi,
          pixels.crop,
          pixels.mask};
}

/**
 * @brief Get the classification type with the highest probability.
 *
 * @param state
 * @return uint8_t ObjectClassification type, UNCLASSIFIED if there is no classification
 */
inline uint8_t bestClass(const ObjectState& state) {
  if (state.classifications.empty()) return ObjectClassification::UNCLASSIFIED;
  return std::max_element(state.classifications.begin(), state.classifications.end(),
                          [](const auto& a, const auto& b) { return a.probability < b.probability; })
      ->type;
}

}  // namespace object_access

}  // namespace perception_msgs
