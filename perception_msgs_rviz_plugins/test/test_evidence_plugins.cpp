// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include <QApplication>
#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display.hpp>
#include <perception_msgs/displays/traffic_light/traffic_light_display.hpp>
#include <perception_msgs/displays/traffic_sign/traffic_sign_display.hpp>
#include <perception_msgs/displays/ego_data_overlay/ego_data_overlay_display.hpp>
#include <limits>

class TestTrafficLightDisplay : public perception_msgs::displays::TrafficLightDisplay {
 public:
  using TrafficLightDisplay::validateFloats;
};

class TestTrafficSignDisplay : public perception_msgs::displays::TrafficSignDisplay {
 public:
  using TrafficSignDisplay::validateFloats;
};

template <typename Display>
void checkMixedListValidation(uint8_t type) {
  using namespace perception_msgs;
  Display display;
  auto list = std::make_shared<msg::ObjectList>();
  list->objects.emplace_back();  // An unrelated object with no metric estimate must be ignored.
  msg::Object light;
  object_access::initializeState(light, msg::HEXASTATIC::MODEL_ID);
  msg::ObjectClassification classification;
  classification.type = type;
  classification.probability = 0.9;
  light.state.classifications = {classification};
  list->objects.push_back(light);
  EXPECT_TRUE(display.validateFloats(list));
  list->objects.back().state.continuous_state[msg::HEXASTATIC::X] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(display.validateFloats(list));
  list->objects.back().state.continuous_state.clear();
  EXPECT_THROW(display.validateFloats(list), std::invalid_argument);
}

TEST(EvidencePlugins, TrafficLightsIgnoreOtherCategoriesInMixedLists) {
  checkMixedListValidation<TestTrafficLightDisplay>(perception_msgs::msg::ObjectClassification::TRAFFIC_LIGHT_RED);
}

TEST(EvidencePlugins, TrafficSignsIgnoreOtherCategoriesInMixedLists) {
  checkMixedListValidation<TestTrafficSignDisplay>(perception_msgs::msg::ObjectClassification::TRAFFIC_SIGN_STOP);
}

class TestEgoDataOverlay : public perception_msgs::displays::EgoDataOverlay {
 public:
  using EgoDataOverlay::onEnable;
  using EgoDataOverlay::onDisable;
  int subscriptions = 0;
  int unsubscriptions = 0;
  int resets = 0;

 protected:
  void subscribe() override { ++subscriptions; }
  void unsubscribe() override { ++unsubscriptions; }
  void reset() override { ++resets; }
};

TEST(EvidencePlugins, EgoOverlayManagesSubscriptionsWhenToggled) {
  TestEgoDataOverlay display;
  for (int cycle = 1; cycle <= 2; ++cycle) {
    display.onEnable();
    EXPECT_EQ(display.subscriptions, cycle);
    display.onDisable();
    EXPECT_EQ(display.unsubscriptions, cycle);
    EXPECT_EQ(display.resets, cycle);
  }
}

TEST(EvidencePlugins, NewAndLegacyDisplaysCanBeLoaded) {
  pluginlib::ClassLoader<rviz_common::Display> loader("rviz_common", "rviz_common::Display");
  for (const auto& name : {"perception_msgs/ImageEvidence", "perception_msgs/TrafficSign",
                           "perception_msgs/TrafficLight", "perception_msgs/ObjectList"}) {
    EXPECT_TRUE(loader.isClassAvailable(name)) << name;
    EXPECT_NO_THROW({ auto display = loader.createSharedInstance(name); EXPECT_TRUE(display); }) << name;
  }
}

int main(int argc, char** argv) {
  QApplication application(argc, argv);
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
