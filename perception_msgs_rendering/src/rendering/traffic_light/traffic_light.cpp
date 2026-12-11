// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include "perception_msgs/rendering/traffic_light/traffic_light.hpp"
#include "perception_msgs/msg/object_classification.hpp"

#include <OgreMovableObject.h>
#include <OgreQuaternion.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>
#include <OgreVector.h>

#include "perception_msgs/rendering/image_evidence/image_evidence_painter.hpp"

#include <cmath>
#include <stdexcept>

#include "rviz_rendering/objects/shape.hpp"

namespace perception_msgs {

namespace rendering {

TrafficLight::TrafficLight(Ogre::SceneManager* scene_manager, Ogre::SceneNode* parent_node)
    : scene_manager_(scene_manager) {
  if (!parent_node) {
    parent_node = scene_manager_->getRootSceneNode();
  }

  scene_node_ = parent_node->createChildSceneNode();
}

TrafficLight::~TrafficLight() {
  if (text_ && text_->isAttached()) {
    text_->getParentSceneNode()->detachObject(text_.get());
  }
  text_.reset();
  sphere_.reset();
  if (scene_node_) {
    scene_manager_->destroySceneNode(scene_node_);
    scene_node_ = nullptr;
  }
}

void TrafficLight::setObjectState(const perception_msgs::msg::ObjectState& state) {
  using namespace object_access;
  const auto classification = getClassWithHighestProbability(state);
  if ((state.model_id != msg::HEXAMOTION::MODEL_ID && state.model_id != msg::HEXASTATIC::MODEL_ID) ||
      !isTrafficLightClass(classification.type))
    throw std::invalid_argument("Expected a traffic-light state");
  sanityCheckFullState(state);
  if (text_ && text_->isAttached()) text_->getParentSceneNode()->detachObject(text_.get());
  text_.reset();
  sphere_.reset();
  if (!std::isfinite(getX(state)) || !std::isfinite(getY(state)) || !std::isfinite(getZ(state))) return;

  // Set the color based on the traffic light state
  switch (trafficLightColor(classification.type)) {
    case 0:
      color.r = 1.0;
      color.g = 1.0;
      color.b = 1.0;
      color.a = 1.0;
      break;
    case 1:
      color.r = 1.0;
      color.g = 0.0;
      color.b = 0.0;
      color.a = 1.0;
      break;
    case 2:
      color.r = 1.0;
      color.g = 0.3;
      color.b = 0.0;
      color.a = 1.0;
      break;
    case 3:
      color.r = 1.0;
      color.g = 1.0;
      color.b = 0.0;
      color.a = 1.0;
      break;
    case 4:
      color.r = 0.0;
      color.g = 1.0;
      color.b = 0.0;
      color.a = 1.0;
      break;
    case 255:
      color.r = 0.0;
      color.g = 0.0;
      color.b = 0.0;
      color.a = 1.0;
      break;
    default:
      color.r = 1.0;
      color.g = 1.0;
      color.b = 1.0;
      color.a = 1.0;
      break;
  }

  setObjectStateVizDefault(state);

  // Set Position of Scene Node
  setSceneNodePose(state);
}  // namespace rendering

void TrafficLight::setObjectStateVizDefault(const perception_msgs::msg::ObjectState& state) {
  Ogre::ColourValue sphere_color = color;
  sphere_ = std::make_shared<rviz_rendering::Shape>(rviz_rendering::Shape::Sphere, scene_manager_, scene_node_);
  sphere_->setColor(sphere_color);
  Ogre::Vector3 scale(0.5, 0.5, 0.5);
  sphere_->setScale(scale);

  if (visualize_type_) {
    setTrafficLightTypeDefault(state);
  }
}

void TrafficLight::setSceneNodePose(const perception_msgs::msg::ObjectState& state) {
  using namespace object_access;
  Ogre::Vector3 position(getX(state), getY(state), getZ(state));
  Ogre::Quaternion orientation = Ogre::Quaternion::IDENTITY;
  if (std::isfinite(getRoll(state)) && std::isfinite(getPitch(state)) && std::isfinite(getYaw(state))) {
    const auto pose = getPose(state);
    orientation = Ogre::Quaternion(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    const auto& offset = state.reference_point.translation_to_geometric_center;
    if (!std::isfinite(offset.x) || !std::isfinite(offset.y) || !std::isfinite(offset.z))
      throw std::invalid_argument("Invalid traffic-light reference point");
    position += orientation * Ogre::Vector3(offset.x, offset.y, offset.z);
  }
  scene_node_->setPosition(position);
  scene_node_->setOrientation(orientation);
}

void TrafficLight::setTrafficLightTypeDefault(const perception_msgs::msg::ObjectState& state) {
  const auto classification = perception_msgs::object_access::getClassWithHighestProbability(state);
  std::string text = classificationName(classification.type).toStdString();
  if (text.empty()) return;
  text += "\n";
  text_ = std::make_shared<rviz_rendering::MovableText>(text, "Liberation Sans", 0.3);
  Ogre::Vector3 offs(0.3, 0.3, 1.0);
  // Maybe there is a bug in rviz_rendering::MovableText::setGlobalTranslation
  // Currently only the given y-Position is set
  // https://github.com/ros2/rviz/blob/1ac419472ed06cdd52842a8f964f953a75395245/rviz_rendering/src/rviz_rendering/objects/movable_text.cpp#L520
  // Shows that the global_translation-vector is mutliplied with Ogre::Vector3::UNIT_Y is this intended?
  // I've opened an Issue here: https://github.com/ros2/rviz/issues/974

  text_->setGlobalTranslation(offs);
  scene_node_->attachObject(text_.get());
}

void TrafficLight::setVisualizeType(const bool& val) { visualize_type_ = val; }

}  // namespace rendering

}  // namespace perception_msgs
