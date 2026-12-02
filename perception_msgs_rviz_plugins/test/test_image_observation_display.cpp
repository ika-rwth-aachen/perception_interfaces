// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include <map>
#include <set>

#include <gtest/gtest.h>

#include <QApplication>
#include <rclcpp/rclcpp.hpp>
#include <perception_msgs_utils/object_access.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>
#include <rviz_common/properties/editable_enum_property.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/qos_profile_property.hpp>

#include "perception_msgs/displays/image_observation/image_observation_display.hpp"

namespace perception_msgs {
namespace displays {

class ImageObservationDisplayTest : public ::testing::Test {
 protected:
  using ColorMode = ImageObservationDisplay::ColorMode;

  void SetUp() override {
    display_ = std::make_unique<ImageObservationDisplay>();
    display_->widget_ = std::make_unique<ImageObservationWidget>();
    display_->widget_->resize(320, 240);
  }

  static msg::ObjectWithObservation makeObject(const std::string& frame = "left", uint64_t sensor = 1) {
    msg::ObjectWithObservation object;
    object.object.id = 42;
    object.object.existence_probability = 1.;
    object_access::initializeState(object.object, msg::BOX2D::MODEL_ID);
    object.object.state.header.frame_id = frame;
    object.object.state.header.stamp.sec = 10;
    object.object.state.sensor_id = {sensor};
    object.object.state.continuous_state = {0, 0, 10, 10, 0};
    object.object.state.discrete_state = {80, 60, 0, 0, 0, 0};
    object.observation.image.emplace_back();
    return object;
  }

  static sensor_msgs::msg::Image::SharedPtr makeImage(int32_t stamp = 10, const std::string& frame = "left") {
    auto image = std::make_shared<sensor_msgs::msg::Image>();
    image->header.frame_id = frame;
    image->header.stamp.sec = stamp;
    image->width = 80;
    image->height = 60;
    image->step = 240;
    image->encoding = "rgb8";
    image->data.assign(60 * 240, stamp < 0 ? 0 : static_cast<uint8_t>(stamp));
    return image;
  }

  void receiveObjects(const std::vector<msg::ObjectWithObservation>& objects, int32_t stamp = 10) {
    auto list = std::make_shared<msg::ObjectListWithObservation>();
    list->header.frame_id = "map";
    list->header.stamp.sec = stamp;
    list->objects = objects;
    display_->processMessage(list);
  }

  void receiveImage(const sensor_msgs::msg::Image::ConstSharedPtr& image) { display_->imageCallback(image); }
  size_t bufferedImages() const { return display_->images_.size(); }
  bool dirty() const { return display_->dirty_; }
  int shownPixel() const {
    auto* widget = display_->widget_.get();
    return widget->grab().toImage().pixelColor(widget->width() / 2, widget->height() / 2).red();
  }
  void expireSyncWait() {
    display_->sync_wait_started_ = std::chrono::steady_clock::now() - std::chrono::seconds(2);
  }
  void setClassColor(uint8_t type, const QColor& color) {
    display_->classification_color_properties_.at(type)->setColor(color);
  }
  void setFixedColor(const QColor& color) { display_->fixed_color_property_->setColor(color); }
  void setSignColor(const QColor& color) { display_->traffic_sign_color_property_->setColor(color); }
  void setColorMode(ColorMode mode) {
    static const std::map<ColorMode, QString> names = {{ColorMode::ByClass, "By class"},
                                                       {ColorMode::ByObjectId, "By object ID"},
                                                       {ColorMode::BySensor, "By sensor"},
                                                       {ColorMode::Fixed, "Fixed"}};
    display_->color_mode_property_->setString(names.at(mode));
  }
  bool fixedColorHidden() const { return display_->fixed_color_property_->getHidden(); }
  bool signColorHidden() const { return display_->traffic_sign_color_property_->getHidden(); }
  bool render() {
    const bool rendered = display_->render();
    display_->dirty_ = !rendered;
    return rendered;
  }

  auto select(const std::optional<std::string>& frame) const {
    return display_->selectObservations(frame).annotations;
  }
  auto frames() const { return display_->selectObservations(std::nullopt).frames; }

  void selectSensor(const std::string& sensor) {
    display_->sensor_id_property_->setValue(QString::fromStdString(sensor));
  }
  QString label(const msg::ObjectWithObservation& object) const { return display_->formatLabel(object); }
  QColor color(const msg::ObjectWithObservation& object) const { return display_->annotationColor(object); }

  rclcpp::QoS qos() const { return display_->qos_profile; }
  QString reliability() const {
    return display_->topic_property_->subProp("Reliability Policy")->getValue().toString();
  }
  void setReliability(const QString& policy) {
    display_->qos_profile_property_->initialize([this](rclcpp::QoS profile) { display_->qos_profile = profile; });
    display_->topic_property_->subProp("Reliability Policy")->setValue(policy);
  }

  std::unique_ptr<ImageObservationDisplay> display_;
};

TEST_F(ImageObservationDisplayTest, SensorDataQosIsDefaultAndRemainsConfigurable) {
  const auto sensor_data = rclcpp::SensorDataQoS().get_rmw_qos_profile();
  EXPECT_EQ(reliability(), "Best Effort");
  EXPECT_EQ(qos().get_rmw_qos_profile().reliability, sensor_data.reliability);
  EXPECT_EQ(qos().get_rmw_qos_profile().history, sensor_data.history);
  EXPECT_EQ(qos().get_rmw_qos_profile().depth, sensor_data.depth);
  setReliability("Reliable");
  EXPECT_EQ(qos().get_rmw_qos_profile().reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  setReliability("Best Effort");
  EXPECT_EQ(qos().get_rmw_qos_profile().reliability, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
}

TEST_F(ImageObservationDisplayTest, InvalidImageTimestampsAreSkippedAndRecoveryWorks) {
  receiveObjects({makeObject()});
  receiveImage(makeImage(-1));
  EXPECT_EQ(bufferedImages(), 0u);
  auto invalid = makeImage();
  invalid->header.stamp.nanosec = 1000000000u;
  receiveImage(invalid);
  EXPECT_EQ(bufferedImages(), 0u);
  EXPECT_NO_THROW(render());
  receiveImage(makeImage());
  EXPECT_EQ(bufferedImages(), 1u);
  EXPECT_TRUE(render());
  EXPECT_EQ(shownPixel(), 10);
}

TEST_F(ImageObservationDisplayTest, InvalidObjectListTimestampDoesNotThrow) {
  receiveObjects({}, -1);
  receiveImage(makeImage());
  EXPECT_NO_THROW(render());
  EXPECT_EQ(shownPixel(), 10);
}

TEST_F(ImageObservationDisplayTest, AutoSelectionNeverFallsBackToAnotherCameraImage) {
  receiveObjects({makeObject("left", 1), makeObject("right", 2)});
  auto matching = select(std::string("right"));
  ASSERT_EQ(matching.size(), 1u);
  EXPECT_EQ(matching.front().observation->object.state.sensor_id.front(), 2u);
  EXPECT_TRUE(select(std::string("other")).empty());
  auto without_image = select(std::nullopt);
  ASSERT_EQ(without_image.size(), 1u);
  EXPECT_EQ(without_image.front().observation->object.state.sensor_id.front(), 1u);
  selectSensor("2");
  auto explicit_sensor = select(std::string("left"));
  ASSERT_EQ(explicit_sensor.size(), 1u);
  EXPECT_EQ(explicit_sensor.front().observation->object.state.sensor_id.front(), 2u);
}

TEST_F(ImageObservationDisplayTest, InvalidSensorSelectionDoesNotChooseAnotherSensor) {
  receiveObjects({makeObject()});
  for (const auto* sensor : {"-1", "1invalid", "18446744073709551616"}) {
    selectSensor(sensor);
    EXPECT_TRUE(select(std::string("left")).empty());
    EXPECT_NO_THROW(render());
  }
}

TEST_F(ImageObservationDisplayTest, ImageArrivingAfterObjectsSchedulesRendering) {
  receiveObjects({makeObject()});
  EXPECT_TRUE(render());
  EXPECT_FALSE(dirty());
  EXPECT_EQ(shownPixel(), 30);
  receiveImage(makeImage());
  EXPECT_TRUE(dirty());
  EXPECT_TRUE(render());
  EXPECT_EQ(shownPixel(), 10);
}

TEST_F(ImageObservationDisplayTest, NewerUnrelatedImageDoesNotRepaintSynchronizedMasks) {
  receiveObjects({makeObject()});
  receiveImage(makeImage(10));
  EXPECT_TRUE(render());
  EXPECT_FALSE(dirty());
  receiveImage(makeImage(11));
  EXPECT_FALSE(dirty());
  EXPECT_EQ(shownPixel(), 10);
}

TEST_F(ImageObservationDisplayTest, LateMatchingImageReplacesNearestFallback) {
  receiveObjects({makeObject()});
  receiveImage(makeImage(9));
  expireSyncWait();
  EXPECT_TRUE(render());
  EXPECT_EQ(shownPixel(), 9);
  EXPECT_FALSE(dirty());
  receiveImage(makeImage(10));
  EXPECT_TRUE(dirty());
  EXPECT_TRUE(render());
  EXPECT_EQ(shownPixel(), 10);
}

TEST_F(ImageObservationDisplayTest, ContinuousObjectListsDoNotRestartSyncWait) {
  receiveObjects({makeObject()});
  receiveImage(makeImage(9));
  EXPECT_FALSE(render());
  expireSyncWait();
  for (int stamp = 11; stamp < 15; ++stamp) {
    auto object = makeObject();
    object.object.state.header.stamp.sec = stamp;
    receiveObjects({object}, stamp);
    receiveImage(makeImage(stamp - 1));
    EXPECT_TRUE(render());
    EXPECT_EQ(shownPixel(), stamp - 1);
  }
  receiveImage(makeImage(14));
  EXPECT_TRUE(render());
  EXPECT_EQ(shownPixel(), 14);

  auto object = makeObject();
  object.object.state.header.stamp.sec = 15;
  receiveObjects({object}, 15);
  EXPECT_FALSE(render());
}

TEST(ImageObservationRendering, Mono16PreservesPixelValuesForBothByteOrders) {
  sensor_msgs::msg::Image image;
  image.width = 2;
  image.height = 2;
  image.step = 6;
  image.encoding = "mono16";
  for (const bool big_endian : {false, true}) {
    image.is_bigendian = big_endian;
    image.data = big_endian ? std::vector<uint8_t>{0x12, 0x34, 0xab, 0xcd, 0, 0,
                                                  0x56, 0x78, 0xef, 0x01, 0, 0}
                           : std::vector<uint8_t>{0x34, 0x12, 0xcd, 0xab, 0, 0,
                                                  0x78, 0x56, 0x01, 0xef, 0, 0};
    const auto converted = rendering::toQImage(image);
    ASSERT_FALSE(converted.isNull());
    EXPECT_EQ(reinterpret_cast<const uint16_t*>(converted.constScanLine(0))[0], 0x1234);
    EXPECT_EQ(reinterpret_cast<const uint16_t*>(converted.constScanLine(0))[1], 0xabcd);
    EXPECT_EQ(reinterpret_cast<const uint16_t*>(converted.constScanLine(1))[0], 0x5678);
    EXPECT_EQ(reinterpret_cast<const uint16_t*>(converted.constScanLine(1))[1], 0xef01);
  }
}

TEST(ImageObservationRendering, ClassLabelsIncludeDeprecationInformation) {
  using Class = msg::ObjectClassification;
  EXPECT_EQ(rendering::classificationName(Class::CAR), "CAR");
  EXPECT_EQ(rendering::classificationName(Class::VAN), "VAN (DEPRECATED)");
  EXPECT_EQ(rendering::classificationName(Class::CAR_UNION), "CAR_UNION (DEPRECATED)");
  EXPECT_EQ(rendering::classificationName(Class::TRUCK_UNION), "TRUCK_UNION (DEPRECATED)");
  EXPECT_EQ(rendering::classificationName(Class::BIKE_UNION), "BIKE_UNION (DEPRECATED)");
  EXPECT_EQ(rendering::classificationName(255), "TYPE NOT IMPLEMENTED");
}

TEST_F(ImageObservationDisplayTest, ClassificationColorsAreConfigurable) {
  auto object = makeObject();
  msg::ObjectClassification classification;
  classification.type = msg::ObjectClassification::CAR;
  classification.probability = 1.;
  object.object.state.classifications = {classification};
  setClassColor(classification.type, QColor(12, 34, 56));
  EXPECT_EQ(color(object), QColor(12, 34, 56));
  setFixedColor(QColor(78, 90, 12));
  setColorMode(ColorMode::Fixed);
  EXPECT_EQ(color(object), QColor(78, 90, 12));
  setColorMode(ColorMode::ByClass);
  object.object.state.classifications.front().type = msg::ObjectClassification::VAN;
  EXPECT_EQ(color(object), QColor(128, 128, 128));
  object.object.state.classifications.front().type = msg::ObjectClassification::UNCLASSIFIED;
  setClassColor(msg::ObjectClassification::UNKNOWN, QColor(34, 56, 78));
  EXPECT_EQ(color(object), QColor(34, 56, 78));
}

TEST_F(ImageObservationDisplayTest, ColorModeShowsOnlyItsOwnColorSettings) {
  EXPECT_TRUE(fixedColorHidden());
  EXPECT_FALSE(signColorHidden());
  setColorMode(ColorMode::Fixed);
  EXPECT_FALSE(fixedColorHidden());
  EXPECT_TRUE(signColorHidden());
  setColorMode(ColorMode::ByObjectId);
  EXPECT_TRUE(fixedColorHidden());
  EXPECT_TRUE(signColorHidden());
}

TEST_F(ImageObservationDisplayTest, TrafficLightsShowTheirStateAndSignsTheirColor) {
  auto object = makeObject();
  msg::ObjectClassification classification;
  classification.probability = 1.;
  object.object.state.classifications = {classification};
  auto& type = object.object.state.classifications.front().type;
  type = msg::ObjectClassification::TRAFFIC_LIGHT_RED;
  const QColor red = color(object);
  type = msg::ObjectClassification::TRAFFIC_LIGHT_GREEN;
  const QColor green = color(object);
  EXPECT_NE(red, green);
  EXPECT_GT(red.red(), red.green());
  EXPECT_GT(green.green(), green.red());
  type = msg::ObjectClassification::TRAFFIC_SIGN;
  setSignColor(QColor(1, 2, 3));
  EXPECT_EQ(color(object), QColor(1, 2, 3));
}

TEST_F(ImageObservationDisplayTest, ImageBufferKeepsOneSecond) {
  for (int32_t stamp = 10; stamp <= 13; ++stamp) receiveImage(makeImage(stamp));
  EXPECT_EQ(bufferedImages(), 2u);
}

TEST_F(ImageObservationDisplayTest, AvailableFramesAreReportedForDiagnostics) {
  receiveObjects({makeObject("left", 1), makeObject("right", 2)});
  EXPECT_EQ(frames(), (std::set<std::string>{"left", "right"}));
  receiveImage(makeImage(10, "other"));
  EXPECT_NO_THROW(render());
}

TEST_F(ImageObservationDisplayTest, DetailsDescribeTheObservation) {
  auto object = makeObject();
  msg::ObjectClassification classification;
  classification.type = msg::ObjectClassification::CAR;
  classification.probability = .75;
  object.object.state.classifications = {classification};
  receiveObjects({object});
  const auto annotations = select(std::string("left"));
  ASSERT_EQ(annotations.size(), 1u);
  EXPECT_TRUE(annotations.front().details.startsWith("Object 42: CAR"));
  EXPECT_TRUE(annotations.front().details.contains("CAR 0.75"));
  EXPECT_TRUE(annotations.front().details.contains("Frame left"));
}

TEST_F(ImageObservationDisplayTest, TaxonomyLabelsAndProbabilitiesAreRendered) {
  auto object = makeObject();
  msg::ObjectClassification classification;
  classification.type = msg::ObjectClassification::TRAFFIC_LIGHT_RED_RIGHT_STRAIGHT;
  classification.probability = .93;
  object.object.state.classifications = {classification};
  EXPECT_EQ(label(object), "42 traffic_light_red_right_straight 0.93");
  EXPECT_EQ(rendering::classificationName(classification.type), "traffic_light_red_right_straight");
  receiveObjects({object});
  EXPECT_TRUE(render());
}

TEST_F(ImageObservationDisplayTest, RoadUserClassLabelsAndProbabilitiesAreRendered) {
  auto car = makeObject();
  msg::ObjectClassification classification;
  classification.type = msg::ObjectClassification::CAR;
  classification.probability = .9;
  car.object.state.classifications = {classification};
  EXPECT_EQ(label(car), "42 CAR 0.90");
  EXPECT_EQ(color(car), rendering::defaultClassificationColor(msg::ObjectClassification::CAR));
}

TEST(ImageObservationRendering, HitTestingPrefersTheSmallestBox) {
  auto make = [](double size) {
    msg::ObjectWithObservation object;
    object.object.existence_probability = 1.;
    object_access::initializeState(object.object, msg::BOX2D::MODEL_ID);
    object.object.state.header.frame_id = "left";
    object.object.state.sensor_id = {1};
    object.object.state.continuous_state = {40, 30, size, size, 0};
    object.object.state.discrete_state = {80, 60, 0, 0, 0, 0};
    object.observation.image.emplace_back();
    return object;
  };
  const auto large = make(40), small = make(10);
  std::vector<rendering::ImageObservationAnnotation> annotations(2);
  annotations[0].observation = &large;
  annotations[1].observation = &small;
  const QRectF target(0, 0, 160, 120);  // twice the source size
  EXPECT_EQ(rendering::annotationAt(target, annotations, QPointF(80, 60)), 1);
  EXPECT_EQ(rendering::annotationAt(target, annotations, QPointF(50, 60)), 0);
  EXPECT_EQ(rendering::annotationAt(target, annotations, QPointF(5, 5)), -1);
}

TEST(ImageObservationWidget, ZoomKeepsThePointUnderTheCursor) {
  ImageObservationWidget widget;
  widget.resize(320, 240);
  ImageObservationFrame frame;
  frame.source_size = QSize(80, 60);
  widget.setFrame(frame);
  EXPECT_EQ(widget.canvasRect(), QRectF(0, 0, 320, 240));

  const QPointF cursor(80, 60);
  const QRectF before = widget.canvasRect();
  const QPointF source((cursor.x() - before.left()) / before.width(), (cursor.y() - before.top()) / before.height());
  widget.zoomAt(cursor, 4.0);
  const QRectF after = widget.canvasRect();
  EXPECT_DOUBLE_EQ(after.width(), 1280.0);
  EXPECT_NEAR(after.left() + source.x() * after.width(), cursor.x(), 1e-9);
  EXPECT_NEAR(after.top() + source.y() * after.height(), cursor.y(), 1e-9);

  widget.zoomAt(QPointF(0, 0), 0.01);  // never smaller than the fitted view
  EXPECT_EQ(widget.canvasRect(), QRectF(0, 0, 320, 240));
  widget.zoomAt(cursor, 2.0);
  widget.resetView();
  EXPECT_EQ(widget.canvasRect(), QRectF(0, 0, 320, 240));
}

}  // namespace displays
}  // namespace perception_msgs

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  QApplication application(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
