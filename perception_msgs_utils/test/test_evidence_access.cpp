// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>
#include <limits>
#include <perception_msgs_utils/evidence_access.hpp>
#include <perception_msgs_utils/object_access.hpp>

using namespace perception_msgs::msg;
using namespace perception_msgs::object_access;

static Detection2DWithEvidence imageDetection() {
  Detection2DWithEvidence entry;
  entry.detection.detection.header.frame_id = "camera_optical";
  entry.detection.detection.header.stamp.sec = 7;
  entry.detection.detection.bbox.center.position.x = 110.0;
  entry.detection.detection.bbox.center.position.y = 55.0;
  entry.detection.detection.bbox.size_x = 20;
  entry.detection.detection.bbox.size_y = 10;
  entry.detection.existence_probability = 0.9;
  entry.detection.quality.metric = "box_iou_2d";
  entry.detection.quality.value = 0.6;
  entry.evidence.image.emplace_back();
  auto& image = entry.evidence.image.front();
  image.header = entry.detection.detection.header;
  image.image_width = 640;
  image.image_height = 480;
  image.roi.x_offset = 100;
  image.roi.y_offset = 50;
  image.roi.width = 20;
  image.roi.height = 10;
  image.crop.header = image.header;
  image.crop.width = 10;
  image.crop.height = 5;
  image.crop.encoding = "rgb8";
  image.crop.step = 30;
  image.crop.data.resize(150);
  return entry;
}

TEST(Evidence, ResizedCropAndMaskRetainSourceGeometry) {
  auto entry = imageDetection();
  auto& image = entry.evidence.image.front();
  image.mask.header = image.header;
  image.mask.width = 20;
  image.mask.height = 10;
  image.mask.encoding = "mono8";
  image.mask.step = 20;
  image.mask.data.assign(200, 255);
  EXPECT_NO_THROW(sanityCheckDetection2DWithEvidence(entry));
  image.crop.step = 29;
  image.crop.data.resize(145);
  EXPECT_THROW(sanityCheckDetection2DWithEvidence(entry), std::invalid_argument);
}

TEST(Evidence, NormalizedTimestampsAllowTheFullSecondsRange) {
  for (const uint32_t nanosec : {0u, 999999999u}) {
    auto entry = imageDetection();
    entry.detection.detection.header.stamp.sec = -1;
    entry.detection.detection.header.stamp.nanosec = nanosec;
    auto& image = entry.evidence.image.front();
    image.header = entry.detection.detection.header;
    image.crop.header = image.header;
    EXPECT_NO_THROW(sanityCheckDetection2DWithEvidence(entry));
    Detection2DListWithEvidence list;
    list.header = entry.detection.detection.header;
    list.detections = {entry};
    EXPECT_NO_THROW(sanityCheckDetection2DListWithEvidence(list));
    EXPECT_NO_THROW(sanityCheckDetection2DList(toDetection2DList(list)));
  }
}

TEST(Evidence, RejectsUnnormalizedNanosecondsAcrossEstimatesAndEvidence) {
  for (const uint32_t nanosec : {1000000000u, std::numeric_limits<uint32_t>::max()}) {
    auto entry = imageDetection();
    entry.detection.detection.header.stamp.nanosec = nanosec;
    EXPECT_THROW(sanityCheckDetection2D(entry.detection), std::invalid_argument);
    auto& image = entry.evidence.image.front();
    image.header.stamp.nanosec = nanosec;
    image.crop.header = image.header;
    EXPECT_THROW(sanityCheckImageEvidence(image), std::invalid_argument);

    Detection2DList plain;
    plain.header = entry.detection.detection.header;
    EXPECT_THROW(sanityCheckDetection2DList(plain), std::invalid_argument);
    Detection2DListWithEvidence enriched;
    enriched.header = plain.header;
    EXPECT_THROW(sanityCheckDetection2DListWithEvidence(enriched), std::invalid_argument);

    Evidence evidence;
    evidence.point_cloud.emplace_back();
    auto& cloud = evidence.point_cloud.front();
    cloud.header.frame_id = "lidar";
    cloud.header.stamp.nanosec = nanosec;
    EXPECT_THROW(sanityCheckEvidence(evidence), std::invalid_argument);

    Object localized;
    initializeState(localized, HEXASTATIC::MODEL_ID);
    localized.state.header.frame_id = "map";
    localized.state.header.stamp.nanosec = nanosec;
    EXPECT_THROW(localizeDetection(imageDetection().detection, localized), std::invalid_argument);
  }
}

TEST(Evidence, RejectsWrongAcquisitionAndInvalidROI) {
  auto entry = imageDetection();
  entry.evidence.image.front().header.stamp.sec++;
  EXPECT_THROW(sanityCheckDetection2DWithEvidence(entry), std::invalid_argument);
  entry = imageDetection();
  entry.evidence.image.front().roi.x_offset = std::numeric_limits<uint32_t>::max();
  EXPECT_THROW(sanityCheckDetection2DWithEvidence(entry), std::invalid_argument);
  entry = imageDetection();
  entry.evidence.image.front().roi.do_rectify = true;
  EXPECT_THROW(sanityCheckDetection2DWithEvidence(entry), std::invalid_argument);
}

TEST(Evidence, OptionalPayloadAndScoresAreDistinct) {
  auto entry = imageDetection();
  entry.evidence.image.clear();
  entry.detection.existence_probability = -1.0;
  entry.detection.quality = DetectionQuality();
  EXPECT_NO_THROW(sanityCheckDetection2DWithEvidence(entry));
  entry.detection.quality.metric = "mask_iou";
  EXPECT_THROW(sanityCheckDetection2DWithEvidence(entry), std::invalid_argument);
  entry.detection.quality.value = 0.0;
  EXPECT_NO_THROW(sanityCheckDetection2DWithEvidence(entry));
  entry.detection.existence_probability = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(sanityCheckDetection2DWithEvidence(entry), std::invalid_argument);
}

TEST(Evidence, ImageAndCloudEvidenceAreValidatedIndependently) {
  auto entry = imageDetection();
  entry.evidence.point_cloud.emplace_back();
  EXPECT_THROW(sanityCheckEvidence(entry.evidence), std::invalid_argument);
  auto& cloud = entry.evidence.point_cloud.front();
  cloud.header.frame_id = "lidar";
  cloud.width = 1;
  cloud.height = 1;
  cloud.point_step = 4;
  cloud.row_step = 4;
  cloud.data.resize(4);
  sensor_msgs::msg::PointField field;
  field.name = "x";
  field.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field.count = 1;
  cloud.fields.push_back(field);
  EXPECT_NO_THROW(sanityCheckDetection2DWithEvidence(entry));
  cloud.fields.front().offset = 1;
  EXPECT_THROW(sanityCheckEvidence(entry.evidence), std::invalid_argument);
}

TEST(Evidence, MultipleAcquisitionsSurviveLocalizationAndValidationChecksEveryEntry) {
  auto source = imageDetection();
  const auto image = source.evidence.image.front();
  for (size_t images : {0u, 1u, 2u, 5u}) {
    for (size_t clouds : {0u, 1u, 2u, 5u}) {
      source.evidence.image.assign(images, image);
      source.evidence.point_cloud.clear();
      for (size_t i = 0; i < images; ++i) {
        auto& acquisition = source.evidence.image[i];
        acquisition.header.frame_id = "camera_" + std::to_string(i);
        acquisition.header.stamp.sec += i;
        acquisition.crop.header = acquisition.header;
      }
      for (size_t i = 0; i < clouds; ++i) {
        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.frame_id = "lidar_" + std::to_string(i);
        cloud.header.stamp.sec = i + 10;
        cloud.width = cloud.height = 1;
        cloud.point_step = cloud.row_step = 4;
        cloud.data.assign(4, i);
        sensor_msgs::msg::PointField field;
        field.name = "x";
        field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        field.count = 1;
        cloud.fields.push_back(field);
        source.evidence.point_cloud.push_back(cloud);
      }
      ASSERT_NO_THROW(sanityCheckDetection2DWithEvidence(source));
      Object object;
      initializeState(object, HEXASTATIC::MODEL_ID);
      object.state.header.frame_id = "map";
      auto localized = localizeDetection(source, object);
      EXPECT_EQ(localized.evidence, source.evidence);
      if (images) {
        localized.evidence.image.back().crop.data[0] = 123;
        EXPECT_EQ(source.evidence.image.back().crop.data[0], 0);
        auto invalid = source.evidence;
        invalid.image.back().crop.step = 1;
        EXPECT_THROW(sanityCheckEvidence(invalid), std::invalid_argument);
      }
      if (clouds) {
        localized.evidence.point_cloud.back().data[0] = 123;
        EXPECT_NE(source.evidence.point_cloud.back().data[0], 123);
        auto invalid = source.evidence;
        invalid.point_cloud.back().fields.front().offset = 1;
        EXPECT_THROW(sanityCheckEvidence(invalid), std::invalid_argument);
      }
    }
  }
}

TEST(Evidence, StandardConversionPreservesSemanticScoresAndIsIndependent) {
  Detection2DListWithEvidence list;
  list.detections.push_back(imageDetection());
  list.header = list.detections.front().detection.detection.header;
  auto& entry = list.detections.front();
  entry.detection.detection.id = "sign-1";
  vision_msgs::msg::ObjectHypothesisWithPose result;
  result.hypothesis.class_id = "TRAFFIC_SIGN_SPEED_LIMIT_100_KMH";
  result.hypothesis.score = 0.72;
  entry.detection.detection.results.push_back(result);
  EXPECT_NO_THROW(sanityCheckDetection2DListWithEvidence(list));
  auto plain = toDetection2DArray(list);
  ASSERT_EQ(plain.detections.size(), 1u);
  EXPECT_EQ(plain.detections.front(), entry.detection.detection);
  plain.detections.front().id = "changed";
  EXPECT_EQ(entry.detection.detection.id, "sign-1");
  entry.detection.detection.header.stamp.sec++;
  entry.evidence.image.clear();
  EXPECT_THROW(sanityCheckDetection2DListWithEvidence(list), std::invalid_argument);
}

TEST(Evidence, PlainObjectConversionPreservesHistoryAndPredictions) {
  ObjectListWithEvidence list;
  list.header.frame_id = "map";
  list.objects.emplace_back();
  auto& object = list.objects.front().object;
  object.id = (uint64_t{1} << 40) + 1;
  object.existence_probability = 0.9;
  object.state_history.emplace_back();
  object.state_predictions.emplace_back();
  auto plain = toObjectList(list);
  EXPECT_EQ(plain.header, list.header);
  ASSERT_EQ(plain.objects.size(), 1u);
  EXPECT_EQ(plain.objects.front(), object);
  plain.objects.front().id = 0;
  EXPECT_NE(object.id, 0u);
}

TEST(Evidence, PackedEncodingsAndInvalidChannelCounts) {
  for (const auto& encoding : {"mono8", "rgb8", "uyvy", "yuyv", "16SC3", "32FC2", "64FC1"}) {
    auto entry = imageDetection();
    auto& crop = entry.evidence.image.front().crop;
    crop.encoding = encoding;
    crop.step = 88;  // room for every tested encoding, including row padding
    crop.data.resize(crop.step * crop.height);
    EXPECT_NO_THROW(sanityCheckDetection2DWithEvidence(entry)) << encoding;
  }
  for (const auto& encoding : {"8UC0", "8UC", "8UC-1", "32FC0", "nv21", "nv24", "unknown",
                                "8UC9999999999999999999999999"}) {
    auto entry = imageDetection();
    entry.evidence.image.front().crop.encoding = encoding;
    EXPECT_THROW(sanityCheckDetection2DWithEvidence(entry), std::invalid_argument) << encoding;
  }
}

TEST(Evidence, BinaryMaskChecksPixelsButNotRowPadding) {
  auto entry = imageDetection();
  auto& mask = entry.evidence.image.front().mask;
  mask.header = entry.detection.detection.header;
  mask.width = 1;
  mask.height = 2;
  mask.step = 3;
  mask.encoding = "mono8";
  mask.data = {0, 7, 9, 255, 7, 9};
  EXPECT_NO_THROW(sanityCheckDetection2DWithEvidence(entry));
  mask.data[3] = 127;
  EXPECT_THROW(sanityCheckDetection2DWithEvidence(entry), std::invalid_argument);
}

TEST(Evidence, Yuv422RequiresCompletePixelPairs) {
  for (const auto& encoding : {"uyvy", "yuyv", "yuv422", "yuv422_yuy2"}) {
    auto entry = imageDetection();
    auto& crop = entry.evidence.image.front().crop;
    crop.encoding = encoding;
    EXPECT_NO_THROW(sanityCheckImageEvidence(entry.evidence.image.front()));
    crop.width = 9;
    EXPECT_THROW(sanityCheckImageEvidence(entry.evidence.image.front()), std::invalid_argument);
  }
}

TEST(Evidence, MetricWrapperValidatesAllScores) {
  ObjectWithEvidence entry;
  entry.object.existence_probability = 1.0;
  EXPECT_NO_THROW(sanityCheckObjectWithEvidence(entry));
  entry.object.state.classifications.emplace_back();
  entry.object.state.classifications.front().probability = std::numeric_limits<double>::infinity();
  EXPECT_THROW(sanityCheckObjectWithEvidence(entry), std::invalid_argument);
  entry.object.state.classifications.clear();
  entry.object.existence_probability = -1.0;
  EXPECT_THROW(sanityCheckObjectWithEvidence(entry), std::invalid_argument);
}

TEST(Evidence, RetiredModelIdIsNotInterpretedAsAnotherModel) {
  EXPECT_THROW(getContinuousStateSize(static_cast<unsigned char>(20)), std::invalid_argument);
  EXPECT_THROW(indexX(20), std::invalid_argument);
  EXPECT_FALSE(hasX(20));
}

TEST(Evidence, StationaryGeometrySupportsPoseDimensionsAndCovariance) {
  Object object;
  initializeState(object, HEXASTATIC::MODEL_ID);
  EXPECT_EQ(getContinuousStateSize(object), 9);
  EXPECT_TRUE(getDiscreteState(object).empty());
  setX(object, 1.0);
  setY(object, 2.0);
  setZ(object, 3.0);
  setRoll(object, 0.1);
  setPitch(object, 0.2);
  setYaw(object, 0.3);
  setLength(object, 0.02);
  setWidth(object, 0.6);
  setHeight(object, 0.8);
  const std::vector<double> values = {getX(object), getY(object), getZ(object), getRoll(object), getPitch(object),
                                      getYaw(object), getLength(object), getWidth(object), getHeight(object)};
  const std::vector<double> expected = {1., 2., 3., 0.1, 0.2, 0.3, 0.02, 0.6, 0.8};
  for (size_t i = 0; i < values.size(); ++i) EXPECT_NEAR(values[i], expected[i], 1e-12);
  EXPECT_FALSE(hasVelLon(HEXASTATIC::MODEL_ID));
  EXPECT_FALSE(hasAccLon(HEXASTATIC::MODEL_ID));
  setContinuousStateCovarianceDiagonal(object, std::vector<double>(9, 0.25));
  EXPECT_NO_THROW(sanityCheckFullState(object));
  const auto pose = getPoseWithCovariance(object);
  EXPECT_DOUBLE_EQ(pose.pose.position.x, 1.0);
  for (int i = 0; i < 6; ++i) EXPECT_DOUBLE_EQ(pose.covariance[7 * i], 0.25);
}

TEST(Evidence, SignAndLightVocabularyAndConditionalClassification) {
  for (int type = 101; type <= 193; ++type) {
    if (type > 140 && type < 150) continue;
    uint8_t restored = 0;
    ASSERT_TRUE(classId(className(type), restored));
    EXPECT_EQ(restored, type);
    EXPECT_FALSE(className(type).empty());
  }
  for (int subtype = 0; subtype <= 43; ++subtype) EXPECT_EQ(trafficSignClass(subtype), 150 + subtype);
  EXPECT_THROW(trafficSignClass(44), std::invalid_argument);
  vision_msgs::msg::ObjectHypothesis parent;
  parent.class_id = "TRAFFIC_SIGN";
  parent.score = 0.9;
  auto child = refineClassification(parent, "TRAFFIC_SIGN_SPEED_LIMIT_100_KMH", 0.8);
  EXPECT_NEAR(child.score, 0.72, 1e-12);
  EXPECT_THROW(refineClassification(parent, "", 0.8), std::invalid_argument);
  EXPECT_THROW(refineClassification(parent, parent.class_id, 0.8), std::invalid_argument);
  EXPECT_EQ(trafficLightClass("red,yellow"), ObjectClassification::TRAFFIC_LIGHT_RED_YELLOW);
  EXPECT_EQ(trafficLightClass("left,red"), ObjectClassification::TRAFFIC_LIGHT);
}

TEST(Evidence, DeprecationFollowsTheCanonicalMessageConstant) {
  using C = ObjectClassification;
  for (const auto type : {C::VAN, C::ROAD_OBSTACLE, C::TRAIN, C::TRAILER,
                          C::CAR_UNION, C::TRUCK_UNION, C::BIKE_UNION})
    EXPECT_TRUE(isDeprecatedClass(type));
  for (const auto type : {C::UNCLASSIFIED, C::MOTORCYCLE, C::UTILITY, C::CAR, C::UNKNOWN,
                          C::TRAFFIC_SIGN_STOP, C::TRAFFIC_LIGHT_RED})
    EXPECT_FALSE(isDeprecatedClass(type));
  EXPECT_FALSE(isDeprecatedClass(255));
}

TEST(Evidence, ConditionalClassificationValidatesScoresAndDeclaredNames) {
  vision_msgs::msg::ObjectHypothesis parent;
  parent.class_id = "TRAFFIC_SIGN";
  parent.score = 0.9;
  EXPECT_NEAR(refineClassification(parent, "TRAFFIC_SIGN_STOP", 0.8).score, 0.72, 1e-12);
  EXPECT_DOUBLE_EQ(refineClassification(parent, "TRAFFIC_SIGN_STOP", 0.0).score, 0.0);
  for (const double invalid : {-0.1, 1.1, std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity()}) {
    EXPECT_THROW(refineClassification(parent, "TRAFFIC_SIGN_STOP", invalid), std::invalid_argument);
    parent.score = invalid;
    EXPECT_THROW(refineClassification(parent, "TRAFFIC_SIGN_STOP", 0.8), std::invalid_argument);
    parent.score = 0.9;
  }
  parent.class_id.clear();
  EXPECT_THROW(refineClassification(parent, "TRAFFIC_SIGN_STOP", 0.8), std::invalid_argument);
}

TEST(Evidence, LocalizationPreservesClassificationsAndEvidence) {
  auto detection = imageDetection();
  detection.detection.detection.id = "sign-1";
  vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
  hypothesis.hypothesis.class_id = "TRAFFIC_SIGN_SPEED_LIMIT_100_KMH";
  hypothesis.hypothesis.score = 0.72;
  detection.detection.detection.results.push_back(hypothesis);
  hypothesis.hypothesis.class_id = "TRAFFIC_SIGN_SPEED_LIMIT_120_KMH";
  hypothesis.hypothesis.score = 0.1;
  detection.detection.detection.results.push_back(hypothesis);
  Object object;
  object.id = 42;
  object.state.model_id = HEXASTATIC::MODEL_ID;
  object.state.header.frame_id = "map";
  object.state.header.stamp.sec = 9;
  object.state.continuous_state.resize(9);
  auto result = localizeDetection(detection, object);
  EXPECT_NO_THROW(sanityCheckObjectWithEvidence(result));
  ASSERT_EQ(result.object.state.classifications.size(), 2u);
  EXPECT_EQ(result.object.state.classifications.back().type, 170);
  EXPECT_DOUBLE_EQ(result.object.state.classifications.back().probability, 0.1);
  EXPECT_EQ(result.object.state.classifications.front().type, 169);
  EXPECT_DOUBLE_EQ(result.object.state.classifications.front().probability, 0.72);
  EXPECT_EQ(result.evidence, detection.evidence);
  const auto& view = imageView(detection);
  EXPECT_EQ(&view.crop, &detection.evidence.image.front().crop);
  result.evidence.image.front().header.stamp.sec++;
  EXPECT_THROW(sanityCheckObjectWithEvidence(result), std::invalid_argument);
  result.evidence.image.front().crop.header = result.evidence.image.front().header;
  EXPECT_NO_THROW(sanityCheckObjectWithEvidence(result));
}

TEST(Evidence, TrackingKeepsEvidenceInItsAcquisitionFrame) {
  auto entry = imageDetection();
  const auto original = entry.evidence;
  entry.detection.detection.header.stamp.sec += 2;
  entry.detection.detection.header.frame_id = "other_camera";
  entry.detection.detection.id = "track-7";
  entry.detection.detection.bbox.center.position.x += 10;
  EXPECT_NO_THROW(sanityCheckDetection2DWithEvidence(entry));
  EXPECT_EQ(entry.evidence, original);
  const auto& view = imageView(entry);
  EXPECT_EQ(&view.crop, &entry.evidence.image.front().crop);
  EXPECT_EQ(view.header, original.image.front().header);
  Object object;
  object.state.model_id = HEXASTATIC::MODEL_ID;
  object.state.header.frame_id = "map";
  object.state.continuous_state.resize(9);
  auto localized = localizeDetection(entry, object);
  EXPECT_EQ(localized.evidence, original);
}

TEST(Evidence, ClassConversionIsAtomicAndSupportsEmptyClassifications) {
  ObjectWithEvidence entry;
  vision_msgs::msg::ObjectHypothesis hypothesis;
  hypothesis.class_id = "TRAFFIC_SIGN_STOP";
  hypothesis.score = 0.7;
  entry.object.state.classifications = toObjectClassifications({hypothesis});
  EXPECT_EQ(entry.object.state.classifications.front().type, 151);
  vision_msgs::msg::Detection2D detection;
  detection.results.emplace_back();
  detection.results.front().hypothesis = hypothesis;
  EXPECT_EQ(toObjectClassifications(detection), entry.object.state.classifications);
  const auto original = entry;
  hypothesis.score = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(entry.object.state.classifications = toObjectClassifications({hypothesis}), std::invalid_argument);
  EXPECT_EQ(entry, original);
  entry.object.state.classifications = toObjectClassifications({});
  EXPECT_TRUE(entry.object.state.classifications.empty());
}

TEST(Evidence, UndeclaredClassNamesAreRejected) {
  for (const std::string name : {"", "169", "traffic_sign_stop", "NEW_CLASS", "country:v2/sign/custom"}) {
    auto entry = imageDetection();
    vision_msgs::msg::ObjectHypothesisWithPose result;
    result.hypothesis.class_id = name;
    result.hypothesis.score = 0.7;
    entry.detection.detection.results = {result};
    EXPECT_THROW(sanityCheckDetection2DWithEvidence(entry), std::invalid_argument);
    EXPECT_THROW(toObjectClassifications({result.hypothesis}), std::invalid_argument);
    Detection2DListWithEvidence list;
    list.header = entry.detection.detection.header;
    list.detections = {entry};
    EXPECT_THROW(toDetection2DArray(list), std::invalid_argument);
  }
  vision_msgs::msg::ObjectHypothesis parent;
  parent.class_id = "MOTORCYCLE";
  parent.score = 0.9;
  EXPECT_THROW(refineClassification(parent, "MOTORBIKE", 0.8), std::invalid_argument);
  EXPECT_THROW(refineClassification(parent, "NEW_CLASS", 0.8), std::invalid_argument);
}

TEST(Evidence, UndeclaredNumericClassesAreRejectedIncludingHistoryAndPredictions) {
  for (const uint8_t code : {14, 99, 141, 149, 194, 255}) {
    for (int location = 0; location < 3; ++location) {
      ObjectListWithEvidence list;
      list.objects.emplace_back();
      auto& entry = list.objects.front();
      ObjectState state;
      ObjectClassification classification;
      classification.type = code;
      classification.probability = 0.5;
      state.classifications.push_back(classification);
      if (location == 0) entry.object.state = state;
      if (location == 1) entry.object.state_history.push_back(state);
      if (location == 2) {
        entry.object.state_predictions.emplace_back();
        entry.object.state_predictions.back().states.push_back(state);
      }
      EXPECT_THROW(sanityCheckObjectWithEvidence(entry), std::invalid_argument);
      EXPECT_THROW(toObjectList(list), std::invalid_argument);
    }
  }
}

TEST(Evidence, PlainDetectionsRetainScoresAndConvertIndependently) {
  Detection2DListWithEvidence source;
  source.detections = {imageDetection()};
  source.header = source.detections.front().detection.detection.header;
  auto plain = toDetection2DList(source);
  EXPECT_NO_THROW(sanityCheckDetection2DList(plain));
  EXPECT_EQ(plain.detections.front(), source.detections.front().detection);
  EXPECT_EQ(toDetection2DArray(plain), toDetection2DArray(source));
  plain.detections.front().quality.value = 0.2;
  plain.detections.front().detection.header.stamp.sec++;
  EXPECT_DOUBLE_EQ(source.detections.front().detection.quality.value, 0.6);
  EXPECT_THROW(sanityCheckDetection2DList(plain), std::invalid_argument);
  plain.detections.front().quality.value = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(sanityCheckDetection2D(plain.detections.front()), std::invalid_argument);
}

TEST(Evidence, ImageViewsWorkForBothWrappersAndIgnoreEstimateChanges) {
  auto source = imageDetection();
  ObjectWithEvidence metric;
  metric.evidence = source.evidence;
  const auto& image = source.evidence.image.front();
  EXPECT_EQ(&imageView(image), &image);
  EXPECT_EQ(&imageView(source.evidence), &image);
  EXPECT_EQ(&imageView(source), &image);
  EXPECT_EQ(&imageView(image).crop, &image.crop);
  EXPECT_EQ(&imageView(source.evidence).mask, &image.mask);
  EXPECT_EQ(&imageView(source).header, &image.header);
  EXPECT_EQ(&imageView(metric).crop, &metric.evidence.image.front().crop);
  source.detection.detection.bbox.size_x = -1.0;
  EXPECT_NO_THROW(imageView(source));
  EXPECT_THROW(sanityCheckDetection2DWithEvidence(source), std::invalid_argument);
  EXPECT_THROW(imageView(Evidence()), std::invalid_argument);
  metric.evidence.image.front().crop.step = 1;
  EXPECT_THROW(imageView(metric), std::invalid_argument);
  source.evidence.point_cloud.emplace_back();
  EXPECT_NO_THROW(imageView(source));  // Only the selected image is validated.
}

TEST(Evidence, IndexedImageViewsSelectAcquisitionsWithoutCopying) {
  auto source = imageDetection();
  source.evidence.image.push_back(source.evidence.image.front());
  source.evidence.image.back().header.frame_id = "other_camera";
  source.evidence.image.back().crop.header = source.evidence.image.back().header;
  ObjectWithEvidence metric;
  metric.evidence = source.evidence;
  EXPECT_THROW(imageView(source), std::invalid_argument);
  EXPECT_THROW(imageView(metric), std::invalid_argument);
  EXPECT_EQ(&imageView(source, 1), &source.evidence.image[1]);
  EXPECT_EQ(&imageView(metric, 1), &metric.evidence.image[1]);
  EXPECT_EQ(&imageView(source.evidence, 0), &source.evidence.image[0]);
  EXPECT_THROW(imageView(source, 2), std::out_of_range);
  EXPECT_THROW(imageView(source, std::numeric_limits<size_t>::max()), std::out_of_range);
  EXPECT_THROW(imageView(Evidence(), 0), std::out_of_range);
  source.evidence.image[0].crop.step = 1;
  EXPECT_THROW(imageView(source, 0), std::invalid_argument);
  EXPECT_NO_THROW(imageView(source, 1));
}

TEST(Evidence, PlainLocalizationMatchesEnrichedLocalization) {
  const auto source = imageDetection();
  Object object;
  initializeState(object, HEXASTATIC::MODEL_ID);
  object.id = 42;
  object.state.header.frame_id = "map";
  const auto result = localizeDetection(source.detection, object);
  EXPECT_NO_THROW(sanityCheckObject(result));
  EXPECT_EQ(result, localizeDetection(source, object).object);
  EXPECT_DOUBLE_EQ(object.existence_probability, 0.0);
  EXPECT_DOUBLE_EQ(result.existence_probability, 0.9);
}

TEST(Evidence, MetricListsKeepIndependentStateTimes) {
  ObjectList plain;
  plain.objects.resize(2);
  plain.objects[0].state.header.stamp.sec = 7;
  plain.objects[1].state.header.stamp.sec = 9;
  EXPECT_NO_THROW(sanityCheckObjectList(plain));
  ObjectListWithEvidence enriched;
  for (const auto& object : plain.objects) {
    enriched.objects.emplace_back();
    enriched.objects.back().object = object;
  }
  EXPECT_NO_THROW(sanityCheckObjectListWithEvidence(enriched));
  plain.objects.back().existence_probability = -1.0;
  enriched.objects.back().object = plain.objects.back();
  EXPECT_THROW(sanityCheckObjectList(plain), std::invalid_argument);
  EXPECT_THROW(sanityCheckObjectListWithEvidence(enriched), std::invalid_argument);
}

TEST(Evidence, EmptyPlainListsPreserveHeaders) {
  Detection2DListWithEvidence source;
  source.header.frame_id = "camera";
  const auto plain = toDetection2DList(source);
  EXPECT_EQ(plain.header, source.header);
  EXPECT_TRUE(plain.detections.empty());
  EXPECT_NO_THROW(sanityCheckDetection2DList(plain));
  EXPECT_TRUE(toDetection2DArray(plain).detections.empty());
  EXPECT_THROW(sanityCheckDetection2DList(Detection2DList()), std::invalid_argument);
  EXPECT_NO_THROW(sanityCheckObjectList(ObjectList()));
  EXPECT_NO_THROW(sanityCheckObjectListWithEvidence(ObjectListWithEvidence()));
}

TEST(Evidence, LocalizationUsesTheExistingStateChecksForEachMetricModel) {
  for (const auto model : {HEXASTATIC::MODEL_ID, HEXAMOTION::MODEL_ID, ISCACTR::MODEL_ID}) {
    Object object;
    initializeState(object, model);
    object.state.header.frame_id = "map";
    const auto source = imageDetection().detection;
    EXPECT_NO_THROW(localizeDetection(source, object));
    const auto original = object;
    object.state.continuous_state.pop_back();
    EXPECT_THROW(localizeDetection(source, object), std::invalid_argument);
    object = original;
    object.state.discrete_state.push_back(0);
    EXPECT_THROW(localizeDetection(source, object), std::invalid_argument);
    object = original;
    object.state.continuous_state_covariance = {1.0};
    EXPECT_THROW(localizeDetection(source, object), std::invalid_argument);
    object = original;
    object.state.continuous_state_covariance.assign(getContinuousStateCovarianceSize(model), 1.0);
    EXPECT_NO_THROW(localizeDetection(source, object));
    setX(object, std::numeric_limits<double>::quiet_NaN());
    EXPECT_THROW(localizeDetection(source, object), std::invalid_argument);
  }
}
