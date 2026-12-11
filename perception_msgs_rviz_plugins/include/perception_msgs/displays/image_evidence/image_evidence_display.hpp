// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#pragma once

#include <memory>
#include <QLabel>
#include <perception_msgs/msg/detection2_d_list_with_evidence.hpp>
#include <rviz_common/ros_topic_display.hpp>

namespace perception_msgs {
namespace displays {

/** Image detections, crops and masks in a dock panel. */
class ImageEvidenceDisplay : public rviz_common::RosTopicDisplay<msg::Detection2DListWithEvidence> {
  Q_OBJECT
 public:
  void onInitialize() override;
  void reset() override;
 protected:
  void processMessage(msg::Detection2DListWithEvidence::ConstSharedPtr message) override;
 private:
  std::unique_ptr<QLabel> widget_;
};

} // namespace displays
} // namespace perception_msgs
