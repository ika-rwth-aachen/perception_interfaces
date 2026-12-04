// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include "perception_msgs/displays/image_observation/image_observation_widget.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <QCursor>
#include <QFontMetricsF>
#include <QHelpEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QToolTip>
#include <QWheelEvent>

namespace perception_msgs {
namespace displays {

namespace {

constexpr double kMaxZoom = 32.0;
constexpr double kZoomStep = 1.25;  // per wheel notch

}  // namespace

ImageObservationWidget::ImageObservationWidget(QWidget* parent) : QWidget(parent) {
  setMinimumSize(160, 90);
  setAttribute(Qt::WA_OpaquePaintEvent);
  setMouseTracking(true);
  frame_.message = QStringLiteral("Waiting for data");
}

void ImageObservationWidget::setFrame(ImageObservationFrame frame) {
  if (frame.source_size != frame_.source_size) resetView();
  frame_ = std::move(frame);
  // the annotations changed: hover whatever is now under the cursor
  hovered_ = underMouse() ? rendering::annotationAt(canvasRect(), frame_.annotations, mapFromGlobal(QCursor::pos()))
                          : -1;
  update();
}

QSize ImageObservationWidget::sizeHint() const { return QSize(640, 360); }

QSizeF ImageObservationWidget::fittedSize() const {
  if (!frame_.source_size.isValid() || frame_.source_size.isEmpty()) return QSizeF();
  // letterbox: largest rectangle with the source aspect ratio
  return QSizeF(frame_.source_size).scaled(QSizeF(size()), Qt::KeepAspectRatio);
}

QRectF ImageObservationWidget::canvasRect() const {
  const QSizeF size = fittedSize() * zoom_;
  if (size.isEmpty()) return QRectF();
  const QPointF top_left(width() / 2.0 - center_.x() * size.width(), height() / 2.0 - center_.y() * size.height());
  return QRectF(top_left, size);
}

void ImageObservationWidget::zoomAt(const QPointF& position, double factor) {
  const QRectF before = canvasRect();
  if (before.isEmpty()) return;
  // canvas point under the cursor, normalized; it stays under the cursor after zooming
  const QPointF anchor((position.x() - before.left()) / before.width(),
                       (position.y() - before.top()) / before.height());
  zoom_ = std::clamp(zoom_ * factor, 1.0, kMaxZoom);
  const QSizeF size = fittedSize() * zoom_;
  center_ = QPointF(anchor.x() + (width() / 2.0 - position.x()) / size.width(),
                    anchor.y() + (height() / 2.0 - position.y()) / size.height());
  clampCenter();
  updateCursor();
  update();
}

void ImageObservationWidget::resetView() {
  zoom_ = 1.0;
  center_ = QPointF(0.5, 0.5);
  updateCursor();
  update();
}

void ImageObservationWidget::clampCenter() {
  // keep the canvas covering the widget along each axis where it is larger than the widget
  const QRectF canvas = canvasRect();
  if (canvas.isEmpty()) return;
  const double half_x = 0.5 * width() / canvas.width(), half_y = 0.5 * height() / canvas.height();
  center_.setX(half_x >= 0.5 ? 0.5 : std::clamp(center_.x(), half_x, 1.0 - half_x));
  center_.setY(half_y >= 0.5 ? 0.5 : std::clamp(center_.y(), half_y, 1.0 - half_y));
}

void ImageObservationWidget::updateCursor() {
  if (drag_)
    setCursor(Qt::ClosedHandCursor);
  else if (zoom_ > 1.0)
    setCursor(Qt::OpenHandCursor);
  else
    unsetCursor();
}

void ImageObservationWidget::setHovered(int index) {
  if (index == hovered_) return;
  hovered_ = index;
  if (hovered_ < 0) QToolTip::hideText();
  update();
}

bool ImageObservationWidget::event(QEvent* event) {
  if (event->type() == QEvent::ToolTip) {
    const auto* help = static_cast<QHelpEvent*>(event);
    const int index = rendering::annotationAt(canvasRect(), frame_.annotations, help->pos());
    if (index >= 0 && !frame_.annotations[index].details.isEmpty())
      QToolTip::showText(help->globalPos(), frame_.annotations[index].details, this);
    else
      QToolTip::hideText();
    return true;
  }
  return QWidget::event(event);
}

void ImageObservationWidget::wheelEvent(QWheelEvent* event) {
  const double notches = event->angleDelta().y() / 120.0;
  if (notches != 0.0) zoomAt(event->position(), std::pow(kZoomStep, notches));
  event->accept();
}

void ImageObservationWidget::mousePressEvent(QMouseEvent* event) {
  if (event->button() == Qt::LeftButton && zoom_ > 1.0) {
    drag_ = event->localPos();
    updateCursor();
  }
  QWidget::mousePressEvent(event);
}

void ImageObservationWidget::mouseMoveEvent(QMouseEvent* event) {
  if (drag_) {
    const QRectF canvas = canvasRect();
    const QPointF delta = event->localPos() - *drag_;
    center_ -= QPointF(delta.x() / canvas.width(), delta.y() / canvas.height());
    drag_ = event->localPos();
    clampCenter();
    update();
  } else {
    setHovered(rendering::annotationAt(canvasRect(), frame_.annotations, event->localPos()));
  }
  QWidget::mouseMoveEvent(event);
}

void ImageObservationWidget::mouseReleaseEvent(QMouseEvent* event) {
  if (event->button() == Qt::LeftButton && drag_) {
    drag_.reset();
    updateCursor();
  }
  QWidget::mouseReleaseEvent(event);
}

void ImageObservationWidget::mouseDoubleClickEvent(QMouseEvent* event) {
  if (event->button() == Qt::LeftButton) resetView();
  QWidget::mouseDoubleClickEvent(event);
}

void ImageObservationWidget::leaveEvent(QEvent* event) {
  setHovered(-1);
  QWidget::leaveEvent(event);
}

void ImageObservationWidget::paintEvent(QPaintEvent* /*event*/) {
  QPainter painter(this);
  painter.fillRect(rect(), Qt::black);

  const QRectF target = canvasRect();
  if (target.isEmpty()) {
    painter.setPen(QColor(160, 160, 160));
    painter.drawText(rect(), Qt::AlignCenter, frame_.message);
    return;
  }

  painter.setClipRect(rect());
  if (frame_.image.isNull()) {
    painter.fillRect(target, QColor(30, 30, 30));
  } else {
    // smooth when shrinking or slightly enlarging, crisp pixels when zoomed in
    painter.setRenderHint(QPainter::SmoothPixmapTransform, target.width() < 2.0 * frame_.image.width());
    painter.setOpacity(frame_.image_opacity);
    painter.drawImage(target, frame_.image);
    painter.setOpacity(1.0);
  }

  auto annotations = frame_.annotations;
  if (hovered_ >= 0 && hovered_ < static_cast<int>(annotations.size())) annotations[hovered_].highlighted = true;
  rendering::paintImageObservation(painter, target, annotations, frame_.style);

  // overlays in widget coordinates, independent of zoom
  QString info = frame_.info;
  if (zoom_ > 1.0) info += (info.isEmpty() ? "" : "  ·  ") + QString("%1 %").arg(std::round(zoom_ * 100.0));
  QFont font = painter.font();
  font.setPixelSize(12);
  painter.setFont(font);
  const QFontMetricsF metrics(font);
  if (!info.isEmpty()) {
    const QRectF box(6, 6, metrics.horizontalAdvance(info) + 12, metrics.height() + 6);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0, 0, 0, 150));
    painter.drawRoundedRect(box, 4, 4);
    painter.setPen(QColor(235, 235, 235));
    painter.drawText(box, Qt::AlignCenter, info);
  }
  if (!frame_.message.isEmpty()) {
    painter.setPen(QColor(230, 230, 230));
    painter.drawText(QRectF(rect()).adjusted(8, 4, -8, -6), Qt::AlignBottom | Qt::AlignLeft, frame_.message);
  }
}

}  // namespace displays
}  // namespace perception_msgs
