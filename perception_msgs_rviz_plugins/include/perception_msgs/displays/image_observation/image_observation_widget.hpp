// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#pragma once

#include <optional>
#include <vector>

#include <QImage>
#include <QPointF>
#include <QRectF>
#include <QSize>
#include <QSizeF>
#include <QString>
#include <QWidget>

#include <perception_msgs/msg/object_list_with_observation.hpp>

#include "perception_msgs/rendering/image_observation/image_observation_painter.hpp"

namespace perception_msgs {
namespace displays {

/** @brief Everything needed to draw one frame of the image observation view. */
struct ImageObservationFrame {
  QImage image;       ///< canvas background; null draws a blank canvas
  double image_opacity = 1.0;
  QSize source_size;  ///< canvas size in source pixels; invalid shows @ref message instead
  std::vector<rendering::ImageObservationAnnotation> annotations;
  rendering::ImageObservationStyle style;
  /// owns the observations the annotations point to
  perception_msgs::msg::ObjectListWithObservation::ConstSharedPtr keep_alive;
  QString info;       ///< one-line summary in the top-left corner; empty hides it
  QString message;    ///< shown while there is nothing to draw
};

/**
 * \class ImageObservationWidget
 * \brief 2D view of image observations, shown in its own (dockable or floating) RViz panel.
 *
 * Draws at the widget's resolution and keeps the source aspect ratio (letterboxed). The mouse wheel zooms around
 * the cursor, dragging pans, and a double click resets the view. Hovering an object highlights it and shows its
 * details as a tooltip.
 */
class ImageObservationWidget : public QWidget {
 public:
  explicit ImageObservationWidget(QWidget* parent = nullptr);

  /** @brief Replace the shown frame and schedule a repaint. */
  void setFrame(ImageObservationFrame frame);

  /** @brief Zoom by @p factor while keeping the canvas point under @p position fixed. */
  void zoomAt(const QPointF& position, double factor);
  /** @brief Show the whole canvas again. */
  void resetView();
  /** @brief Canvas rectangle in widget coordinates, including zoom and pan. */
  QRectF canvasRect() const;
  /** @brief Index of the hovered annotation, or -1. */
  int hoveredAnnotation() const { return hovered_; }

  QSize sizeHint() const override;

 protected:
  bool event(QEvent* event) override;
  void paintEvent(QPaintEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;
  void leaveEvent(QEvent* event) override;

 private:
  /** @brief Letterboxed canvas size at zoom 1. */
  QSizeF fittedSize() const;
  void setHovered(int index);
  void clampCenter();
  void updateCursor();

  ImageObservationFrame frame_;
  double zoom_ = 1.0;            ///< 1 shows the whole canvas
  QPointF center_{0.5, 0.5};     ///< canvas point at the widget center, normalized to [0, 1]
  std::optional<QPointF> drag_;  ///< last mouse position while panning
  int hovered_ = -1;
};

}  // namespace displays
}  // namespace perception_msgs
