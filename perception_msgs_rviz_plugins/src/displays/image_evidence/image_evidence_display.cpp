// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include "perception_msgs/displays/image_evidence/image_evidence_display.hpp"

#include <QPainter>
#include <QPixmap>
#include <perception_msgs_utils/object_access.hpp>
#include <perception_msgs/rendering/image_evidence/image_evidence_painter.hpp>
#include <rviz_common/properties/status_property.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace perception_msgs {
namespace displays {

void ImageEvidenceDisplay::onInitialize() {
  RTDClass::onInitialize();
  widget_ = std::make_unique<QLabel>();
  widget_->setAlignment(Qt::AlignCenter);
  widget_->setMinimumSize(320, 240);
  setAssociatedWidget(widget_.get());
}

void ImageEvidenceDisplay::reset() {
  RTDClass::reset();
  if (widget_) widget_->clear();
}

void ImageEvidenceDisplay::processMessage(msg::Detection2DListWithEvidence::ConstSharedPtr message) {
  using namespace rendering;
  QImage canvas(960, 720, QImage::Format_ARGB32);
  canvas.fill(QColor(25, 25, 25));
  std::vector<ImageEvidenceAnnotation> annotations;
  std::string error;
  for (const auto& entry : message->detections) {
    try {
      object_access::sanityCheckDetection2DWithEvidence(entry);
      if (entry.detection.detection.header != message->header) throw std::invalid_argument("Mixed current estimate headers");
      if (entry.evidence.image.empty()) continue;
      // Each annotation retains a pointer into this immutable message during painting.
      ImageEvidenceAnnotation annotation;
      annotation.detection = &entry.detection;
      annotation.color = QColor(80, 220, 100);
      annotation.label = QString::fromStdString(entry.detection.detection.id);
      if (!entry.detection.detection.results.empty()) {
        msg::ObjectState classified;
        classified.classifications = object_access::toObjectClassifications(entry.detection.detection);
        const auto best = object_access::getClassWithHighestProbability(classified);
        annotation.label += " " + QString::fromStdString(object_access::className(best.type));
        annotation.label += QString(" %1").arg(best.probability, 0, 'f', 2);
        annotation.color = defaultClassificationColor(best.type);
      }
      for (const auto& image : entry.evidence.image) {
        annotation.image = &image;
        annotations.push_back(annotation);
      }
    } catch (const std::exception& exception) {
      error = exception.what();  // Skip invalid entries; a malformed publisher cannot crash the display.
    }
  }
  QPainter painter(&canvas);
  ImageEvidenceStyle style;
  style.draw_crop = true;
  paintImageEvidence(painter, canvas.rect(), annotations, style);
  painter.end();
  widget_->setPixmap(QPixmap::fromImage(canvas));
  setStatus(error.empty() ? rviz_common::properties::StatusProperty::Ok : rviz_common::properties::StatusProperty::Warn,
            "Evidence", error.empty() ? "OK" : QString::fromStdString(error));
}

} // namespace displays
} // namespace perception_msgs

PLUGINLIB_EXPORT_CLASS(perception_msgs::displays::ImageEvidenceDisplay, rviz_common::Display)
