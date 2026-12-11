// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <vector>

#include <OgreSceneNode.h>
#include <perception_msgs_utils/object_access.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/message_filter_display.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/validate_floats.hpp>

namespace perception_msgs {
namespace displays {
namespace detail {

/** Common ObjectList subscription, validation and lifetime handling for sign and light visuals. */
template <typename Visual>
class TrafficControlDisplay : public rviz_common::MessageFilterDisplay<msg::ObjectList> {
 public:
  TrafficControlDisplay(const QString& category, bool (*accept_class)(uint8_t))
      : category_(category), accept_class_(accept_class) {
    enable_type_property_ = new rviz_common::properties::BoolProperty(
        "Type", false, "Show traffic " + category_ + " type", this);
    enable_timeout_property_ = new rviz_common::properties::BoolProperty(
        "Timeout", true, "Remove traffic " + category_ + "s after timeout if no new ones have been received", this);
    timeout_property_ = new rviz_common::properties::FloatProperty(
        "Duration", 1.0, "Timeout duration in seconds (wall time)", enable_timeout_property_);
    timeout_property_->setMin(0.001);
  }

  ~TrafficControlDisplay() override {
    if (timeout_timer_) timeout_timer_->cancel();
    timeout_timer_.reset();
    viz_object_states_.clear();
  }

  void onInitialize() override {
    MFDClass::onInitialize();
    is_reset.store(false);
  }

  void reset() override {
    if (timeout_timer_) timeout_timer_->cancel();
    MFDClass::reset();
    viz_object_states_.clear();
  }

  void onEnable() override {
    MFDClass::onEnable();
    is_reset.store(false);
  }

  void onDisable() override {
    is_reset.store(true);
    MFDClass::onDisable();
  }

 protected:
  bool validateFloats(msg::ObjectList::ConstSharedPtr list) {
    for (const auto& object : list->objects) {
      if (!accepts(object.state)) continue;
      object_access::sanityCheckFullState(object);
      if (!rviz_common::validateFloats(object_access::getPosition(object)) ||
          !rviz_common::validateFloats(object.state.reference_point.translation_to_geometric_center))
        return false;
    }
    return true;
  }

  void processMessage(msg::ObjectList::ConstSharedPtr list) override {
    if (is_reset.load()) return;
    try {
      if (!validateFloats(list)) {
        setStatus(rviz_common::properties::StatusProperty::Error, "Topic", "Invalid traffic " + category_ + " geometry");
        return;
      }
    } catch (const std::exception& error) {
      setStatus(rviz_common::properties::StatusProperty::Error, "Topic", QString::fromUtf8(error.what()));
      return;
    }
    setStatus(rviz_common::properties::StatusProperty::Ok, "Topic", "OK");

    Ogre::Vector3 position;
    Ogre::Quaternion orientation;
    if (!context_->getFrameManager()->getTransform(list->header, position, orientation)) {
      setMissingTransformToFixedFrame(list->header.frame_id);
      return;
    }
    setTransformOk();
    if (timeout_timer_) {
      timeout_timer_->cancel();
      timeout_timer_.reset();
    }
    scene_node_->setPosition(position);
    scene_node_->setOrientation(orientation);
    viz_object_states_.clear();
    for (const auto& object : list->objects) {
      if (!accepts(object.state)) continue;
      auto visual = std::make_unique<Visual>(scene_manager_, scene_node_);
      visual->setVisualizeType(enable_type_property_->getBool());
      visual->setObjectState(object.state);
      viz_object_states_.push_back(std::move(visual));
    }
    if (enable_timeout_property_->getBool()) {
      timeout_timer_ = rviz_ros_node_.lock()->get_raw_node()->create_wall_timer(
          std::chrono::duration<float>(timeout_property_->getFloat()), [this]() { reset(); });
    }
  }

 private:
  bool accepts(const msg::ObjectState& state) const {
    return (state.model_id == msg::HEXAMOTION::MODEL_ID || state.model_id == msg::HEXASTATIC::MODEL_ID) &&
           accept_class_(object_access::getClassWithHighestProbability(state).type);
  }

  QString category_;
  bool (*accept_class_)(uint8_t);
  rviz_common::properties::BoolProperty* enable_type_property_;
  rviz_common::properties::BoolProperty* enable_timeout_property_;
  rviz_common::properties::FloatProperty* timeout_property_;
  std::atomic<bool> is_reset{true};
  std::vector<std::unique_ptr<Visual>> viz_object_states_;
  rclcpp::TimerBase::SharedPtr timeout_timer_;
};

}  // namespace detail
}  // namespace displays
}  // namespace perception_msgs
