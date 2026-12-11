// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

/**
 * @file evidence_access.hpp
 * @brief Validation and conversion of detections with sensor evidence
 */

#pragma once

#include <cmath>
#include <cctype>
#include <cstdint>
#include <regex>
#include <stdexcept>
#include <vector>

#include <perception_msgs/msg/detection2_d_list_with_evidence.hpp>
#include <perception_msgs/msg/detection2_d_list.hpp>
#include <perception_msgs/msg/object_list.hpp>
#include <perception_msgs/msg/object_list_with_evidence.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <perception_msgs_utils/class_taxonomy.hpp>
#include <perception_msgs_utils/state_getters.hpp>

namespace perception_msgs {
namespace object_access {

inline void sanityCheckDetectionQuality(const msg::DetectionQuality& quality) {
  if (quality.value == -1.0 && quality.metric.empty()) return;
  if (quality.metric.empty() || !std::isfinite(quality.value) || quality.value < 0.0 || quality.value > 1.0)
    throw std::invalid_argument("Detection quality needs a metric and a value in [0,1], or neither");
}

namespace detail {

inline void checkDetectionHeader(const std_msgs::msg::Header& header) {
  if (header.frame_id.empty() || header.stamp.nanosec >= 1000000000u)
    throw std::invalid_argument("Invalid frame or timestamp");
}

inline void checkDetectionProbability(double value, bool optional = false) {
  if (optional && value == -1.0) return;
  if (!std::isfinite(value) || value < 0.0 || value > 1.0)
    throw std::invalid_argument("Detection probability must be in [0,1]");
}

inline uint8_t checkedClassId(const std::string& name) {
  uint8_t type;
  if (!classId(name, type)) throw std::invalid_argument("Unknown ObjectClassification name: " + name);
  return type;
}

inline void checkDetectionClassifications(const vision_msgs::msg::Detection2D& detection) {
  for (const auto& result : detection.results) {
    checkedClassId(result.hypothesis.class_id);
    checkDetectionProbability(result.hypothesis.score);
  }
}

inline void checkObjectClassifications(const msg::Object& object) {
  const auto check = [](const msg::ObjectState& state) {
    for (const auto& classification : state.classifications) {
      if (className(classification.type).empty())
        throw std::invalid_argument("Unknown ObjectClassification code: " + std::to_string(classification.type));
      checkDetectionProbability(classification.probability);
    }
  };
  check(object.state);
  for (const auto& state : object.state_history) check(state);
  for (const auto& prediction : object.state_predictions)
    for (const auto& state : prediction.states) check(state);
}

inline void checkEvidencePixels(const sensor_msgs::msg::Image& pixels, const msg::ImageEvidence& image,
                                bool mask) {
  if (pixels.data.empty()) {
    if (pixels.width || pixels.height || pixels.step)
      throw std::invalid_argument("Absent pixels must have zero dimensions and stride");
    return;
  }
  if (!pixels.width || !pixels.height || !image.roi.width || !image.roi.height ||
      pixels.header != image.header || pixels.is_bigendian > 1 ||
      uint64_t(pixels.step) * pixels.height != pixels.data.size())
    throw std::invalid_argument("Invalid evidence image storage or acquisition header");
  if ((pixels.encoding == "uyvy" || pixels.encoding == "yuyv" || pixels.encoding == "yuv422" ||
       pixels.encoding == "yuv422_yuy2") && pixels.width % 2)
    throw std::invalid_argument("YUV422 evidence requires an even image width");
  // Restrict abstract encodings to a positive, explicit channel count, as in Python.
  const bool abstract = !pixels.encoding.empty() && std::isdigit(static_cast<unsigned char>(pixels.encoding.front()));
  if ((abstract && !std::regex_match(pixels.encoding, std::regex("(8[US]|16[US]|32[USF]|64F)C([1-9][0-9]*)"))) ||
      pixels.encoding == "nv21" || pixels.encoding == "nv24")
    throw std::invalid_argument("Evidence pixels require a packed image encoding");
  uint64_t bytes_per_pixel;
  try {
    if (abstract) {
      const auto channels = std::stoull(pixels.encoding.substr(pixels.encoding.find('C') + 1));
      const auto bytes_per_channel = std::stoul(pixels.encoding) / 8;
      if (channels > UINT32_MAX / bytes_per_channel)
        throw std::invalid_argument("Image channel count exceeds maximum stride");
      bytes_per_pixel = bytes_per_channel * channels;
    } else if (pixels.encoding == "uyvy" || pixels.encoding == "yuyv") {
      bytes_per_pixel = 2;  // Also support these names on older sensor_msgs releases.
    } else {
      bytes_per_pixel = sensor_msgs::image_encodings::bitDepth(pixels.encoding) / 8 *
                        sensor_msgs::image_encodings::numChannels(pixels.encoding);
    }
  } catch (const std::exception&) {
    throw std::invalid_argument("Invalid evidence image encoding");
  }
  if (uint64_t(pixels.step) < uint64_t(pixels.width) * bytes_per_pixel ||
      (mask && pixels.encoding != sensor_msgs::image_encodings::MONO8))
    throw std::invalid_argument("Invalid evidence image stride or mask encoding");
  if (mask) {
    for (uint32_t row = 0; row < pixels.height; ++row)
      for (uint32_t col = 0; col < pixels.width; ++col) {
        const auto value = pixels.data[uint64_t(row) * pixels.step + col];
        if (value != 0 && value != 255)
          throw std::invalid_argument("Instance mask values must be 0 or 255");
      }
  }
}

} // namespace detail

inline void sanityCheckImageEvidence(const msg::ImageEvidence& image) {
  detail::checkDetectionHeader(image.header);
  const auto& roi = image.roi;
  if (!image.image_width || !image.image_height || roi.do_rectify ||
      uint64_t(roi.x_offset) + roi.width > image.image_width ||
      uint64_t(roi.y_offset) + roi.height > image.image_height)
    throw std::invalid_argument("Invalid source image or evidence ROI");
  detail::checkEvidencePixels(image.crop, image, false);
  detail::checkEvidencePixels(image.mask, image, true);
}

inline void sanityCheckEvidence(const msg::Evidence& evidence) {
  for (const auto& image : evidence.image) sanityCheckImageEvidence(image);
  for (const auto& cloud : evidence.point_cloud) {
    detail::checkDetectionHeader(cloud.header);
    if (uint64_t(cloud.row_step) * cloud.height != cloud.data.size() ||
        uint64_t(cloud.row_step) < uint64_t(cloud.point_step) * cloud.width ||
        (cloud.width && (!cloud.height || !cloud.point_step || cloud.fields.empty())))
      throw std::invalid_argument("Invalid point cloud evidence storage or acquisition frame");
    // PointField datatypes INT8 through FLOAT64.
    const unsigned int sizes[] = {0, 1, 1, 2, 2, 4, 4, 4, 8};
    for (const auto& field : cloud.fields) {
      if (!field.datatype || field.datatype > 8 || field.name.empty() || !field.count ||
          uint64_t(field.offset) + uint64_t(field.count) * sizes[field.datatype] > cloud.point_step)
        throw std::invalid_argument("Invalid point cloud evidence field");
    }
  }
}

inline void sanityCheckDetection2D(const msg::Detection2D& entry) {
  const auto& detection = entry.detection;
  detail::checkDetectionHeader(detection.header);
  const auto& box = detection.bbox;
  if (!std::isfinite(box.center.position.x) ||
      !std::isfinite(box.center.position.y) || !std::isfinite(box.center.theta) ||
      !std::isfinite(box.size_x) || !std::isfinite(box.size_y) || box.size_x <= 0.0 || box.size_y <= 0.0)
    throw std::invalid_argument("Invalid 2D detection frame or bounding box");
  detail::checkDetectionProbability(entry.existence_probability, true);
  detail::checkDetectionClassifications(detection);
  sanityCheckDetectionQuality(entry.quality);
}

inline void sanityCheckDetection2DList(const msg::Detection2DList& list) {
  detail::checkDetectionHeader(list.header);
  for (const auto& entry : list.detections) {
    sanityCheckDetection2D(entry);
    if (entry.detection.header != list.header)
      throw std::invalid_argument("Detection list must share the current estimate frame and time");
  }
}

inline void sanityCheckDetection2DWithEvidence(const msg::Detection2DWithEvidence& entry) {
  sanityCheckDetection2D(entry.detection);
  sanityCheckEvidence(entry.evidence);
}

inline void sanityCheckDetection2DListWithEvidence(const msg::Detection2DListWithEvidence& list) {
  detail::checkDetectionHeader(list.header);
  for (const auto& entry : list.detections) {
    sanityCheckDetection2DWithEvidence(entry);
    if (entry.detection.detection.header != list.header)
      throw std::invalid_argument("Detection list must share the current estimate frame and time");
  }
}

/** Validate semantic scores; metric state layout checks use the existing state utilities. */
inline void sanityCheckObject(const msg::Object& object) {
  detail::checkDetectionProbability(object.existence_probability);
  detail::checkObjectClassifications(object);
}

inline void sanityCheckObjectList(const msg::ObjectList& list) {
  for (const auto& object : list.objects) sanityCheckObject(object);
}

inline void sanityCheckObjectWithEvidence(const msg::ObjectWithEvidence& entry) {
  sanityCheckObject(entry.object);
  sanityCheckEvidence(entry.evidence);
}

inline void sanityCheckObjectListWithEvidence(const msg::ObjectListWithEvidence& list) {
  for (const auto& entry : list.objects) sanityCheckObjectWithEvidence(entry);
}

/** Convert declared class names and scores without renormalization. Reject undeclared names. */
inline std::vector<msg::ObjectClassification> toObjectClassifications(
    const std::vector<vision_msgs::msg::ObjectHypothesis>& hypotheses) {
  std::vector<msg::ObjectClassification> result;
  for (const auto& hypothesis : hypotheses) {
    const auto type = detail::checkedClassId(hypothesis.class_id);
    detail::checkDetectionProbability(hypothesis.score);
    msg::ObjectClassification value;
    value.type = type;
    value.probability = hypothesis.score;
    result.push_back(value);
  }
  return result;
}

/** Convert the classification hypotheses of a standard image detection. */
template <typename Allocator>
inline std::vector<msg::ObjectClassification> toObjectClassifications(
    const vision_msgs::msg::Detection2D_<Allocator>& detection) {
  std::vector<vision_msgs::msg::ObjectHypothesis> hypotheses;
  hypotheses.reserve(detection.results.size());
  for (const auto& result : detection.results) hypotheses.push_back(result.hypothesis);
  return toObjectClassifications(hypotheses);
}

/** Attach caller-estimated metric geometry, converting class names to codes. */
inline msg::Object localizeDetection(const msg::Detection2D& detection, const msg::Object& localized_object) {
  sanityCheckDetection2D(detection);
  if (detection.existence_probability < 0)
    throw std::invalid_argument("Localization requires an explicit existence probability");
  const auto& state = localized_object.state;
  detail::checkDetectionHeader(state.header);
  switch (state.model_id) {
    case msg::HEXASTATIC::MODEL_ID:
    case msg::HEXAMOTION::MODEL_ID:
    case msg::ISCACTR::MODEL_ID:
      break;
    default: throw std::invalid_argument("Localization requires a generic metric object model");
  }
  sanityCheckFullState(state);
  if (!std::isfinite(getX(state)) || !std::isfinite(getY(state)) || !std::isfinite(getZ(state)))
    throw std::invalid_argument("Localization requires a valid metric position");
  msg::Object result = localized_object;
  result.existence_probability = detection.existence_probability;
  result.state.classifications = toObjectClassifications(detection.detection);
  sanityCheckObject(result);
  return result;
}

inline msg::ObjectWithEvidence localizeDetection(const msg::Detection2DWithEvidence& detection,
                                                const msg::Object& localized_object) {
  sanityCheckEvidence(detection.evidence);
  msg::ObjectWithEvidence result;
  result.object = localizeDetection(detection.detection, localized_object);
  result.evidence = detection.evidence;
  return result;
}

/** Validated, zero-copy access to image evidence and its source geometry. */
inline const msg::ImageEvidence& imageView(const msg::ImageEvidence& image) {
  sanityCheckImageEvidence(image);
  return image;
}

/** Select an image acquisition by index; other evidence entries are not inspected. */
inline const msg::ImageEvidence& imageView(const msg::Evidence& evidence, size_t index) {
  return imageView(evidence.image.at(index));
}

/** Access without an index requires one image; any number of point clouds may coexist. */
inline const msg::ImageEvidence& imageView(const msg::Evidence& evidence) {
  if (evidence.image.size() != 1)
    throw std::invalid_argument("Image view requires one image or an explicit index");
  return imageView(evidence, 0);
}

inline const msg::ImageEvidence& imageView(const msg::Detection2DWithEvidence& entry) {
  return imageView(entry.evidence);
}

inline const msg::ImageEvidence& imageView(const msg::ObjectWithEvidence& entry) {
  return imageView(entry.evidence);
}

inline const msg::ImageEvidence& imageView(const msg::Detection2DWithEvidence& entry, size_t index) {
  return imageView(entry.evidence, index);
}

inline const msg::ImageEvidence& imageView(const msg::ObjectWithEvidence& entry, size_t index) {
  return imageView(entry.evidence, index);
}

/** Extract a plain list for existing consumers, omitting acquisition data. */
inline msg::ObjectList toObjectList(const msg::ObjectListWithEvidence& list) {
  msg::ObjectList result;
  result.header = list.header;
  result.objects.reserve(list.objects.size());
  for (const auto& entry : list.objects) {
    detail::checkObjectClassifications(entry.object);
    result.objects.push_back(entry.object);
  }
  return result;
}

/** Remove evidence while retaining existence, class scores and quality. */
inline msg::Detection2DList toDetection2DList(const msg::Detection2DListWithEvidence& list) {
  msg::Detection2DList result;
  result.header = list.header;
  result.detections.reserve(list.detections.size());
  for (const auto& entry : list.detections) {
    detail::checkDetectionClassifications(entry.detection.detection);
    result.detections.push_back(entry.detection);
  }
  return result;
}

/** Extract standard detections, omitting separate existence and quality. */
inline vision_msgs::msg::Detection2DArray toDetection2DArray(const msg::Detection2DList& list) {
  vision_msgs::msg::Detection2DArray result;
  result.header = list.header;
  result.detections.reserve(list.detections.size());
  for (const auto& entry : list.detections) {
    detail::checkDetectionClassifications(entry.detection);
    result.detections.push_back(entry.detection);
  }
  return result;
}

/** Extract standard detections, omitting evidence, separate existence and quality. */
inline vision_msgs::msg::Detection2DArray toDetection2DArray(const msg::Detection2DListWithEvidence& list) {
  return toDetection2DArray(toDetection2DList(list));
}

} // namespace object_access
} // namespace perception_msgs
