// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include "perception_msgs/rendering/image_evidence/image_evidence_painter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <QFont>
#include <QFontMetricsF>
#include <QLineF>
#include <QPen>
#include <QPolygonF>
#include <QSysInfo>
#include <QTransform>
#include <QVector>

#include <perception_msgs/msg/object_classification.hpp>
#include <perception_msgs_utils/object_access.hpp>

namespace perception_msgs {
namespace rendering {

namespace {

using perception_msgs::msg::ImageEvidence;
using perception_msgs::msg::ObjectClassification;

bool hostIsBigEndian() { return QSysInfo::ByteOrder == QSysInfo::BigEndian; }

QImage wrapAndCopy(const sensor_msgs::msg::Image& image, QImage::Format format) {
  return QImage(image.data.data(), static_cast<int>(image.width), static_cast<int>(image.height),
                static_cast<qsizetype>(image.step), format)
      .copy();
}

inline uint8_t clampByte(int value) { return static_cast<uint8_t>(std::clamp(value, 0, 255)); }

inline QRgb yuvToRgb(int y, int u, int v) {
  // BT.601, limited range
  const int c = y - 16, d = u - 128, e = v - 128;
  return qRgb(clampByte((298 * c + 409 * e + 128) >> 8), clampByte((298 * c - 100 * d - 208 * e + 128) >> 8),
              clampByte((298 * c + 516 * d + 128) >> 8));
}

QImage convertYuv422(const sensor_msgs::msg::Image& image, bool uyvy) {
  QImage out(static_cast<int>(image.width), static_cast<int>(image.height), QImage::Format_RGB32);
  if (out.isNull()) return {};
  for (uint32_t row = 0; row < image.height; ++row) {
    const uint8_t* src = image.data.data() + static_cast<size_t>(row) * image.step;
    auto* dst = reinterpret_cast<QRgb*>(out.scanLine(static_cast<int>(row)));
    for (uint32_t col = 0; col + 1 < image.width; col += 2, src += 4) {
      const int y0 = uyvy ? src[1] : src[0], y1 = uyvy ? src[3] : src[2];
      const int u = uyvy ? src[0] : src[1], v = uyvy ? src[2] : src[3];
      dst[col] = yuvToRgb(y0, u, v);
      dst[col + 1] = yuvToRgb(y1, u, v);
    }
  }
  return out;
}

QImage convertMono16(const sensor_msgs::msg::Image& image) {
  const bool swap = static_cast<bool>(image.is_bigendian) != hostIsBigEndian();
  if (!swap) return wrapAndCopy(image, QImage::Format_Grayscale16);
  QImage out(static_cast<int>(image.width), static_cast<int>(image.height), QImage::Format_Grayscale16);
  if (out.isNull()) return {};
  for (uint32_t row = 0; row < image.height; ++row) {
    const uint8_t* src = image.data.data() + static_cast<size_t>(row) * image.step;
    auto* dst = reinterpret_cast<uint16_t*>(out.scanLine(static_cast<int>(row)));
    for (uint32_t col = 0; col < image.width; ++col) {
      dst[col] = image.is_bigendian
                     ? static_cast<uint16_t>((src[2 * col] << 8) | src[2 * col + 1])
                     : static_cast<uint16_t>(src[2 * col] | (src[2 * col + 1] << 8));
    }
  }
  return out;
}

QImage convertBgra(const sensor_msgs::msg::Image& image) {
  // Format_ARGB32 stores B,G,R,A in memory on little-endian hosts
  if (!hostIsBigEndian()) return wrapAndCopy(image, QImage::Format_ARGB32);
  QImage out(static_cast<int>(image.width), static_cast<int>(image.height), QImage::Format_ARGB32);
  if (out.isNull()) return {};
  for (uint32_t row = 0; row < image.height; ++row) {
    const uint8_t* src = image.data.data() + static_cast<size_t>(row) * image.step;
    auto* dst = reinterpret_cast<QRgb*>(out.scanLine(static_cast<int>(row)));
    for (uint32_t col = 0; col < image.width; ++col, src += 4) dst[col] = qRgba(src[2], src[1], src[0], src[3]);
  }
  return out;
}

/** @brief Maps source-image pixel coordinates onto the canvas target. */
QTransform sourceToTarget(const ImageEvidence& image, const QRectF& target) {
  QTransform transform;
  transform.translate(target.x(), target.y());
  transform.scale(target.width() / static_cast<double>(image.image_width),
                  target.height() / static_cast<double>(image.image_height));
  return transform;
}

bool hasRoi(const ImageEvidence& image) { return image.roi.width > 0 && image.roi.height > 0; }

QRectF roiRect(const ImageEvidence& image) {
  return QRectF(image.roi.x_offset, image.roi.y_offset, image.roi.width, image.roi.height);
}

bool isStale(const ImageEvidence& image, const vision_msgs::msg::Detection2D& detection) {
  return image.header != detection.header;
}

QPolygonF annotationPolygon(const ImageEvidence& image, const vision_msgs::msg::Detection2D& detection) {
  if (isStale(image, detection)) return hasRoi(image) ? QPolygonF(roiRect(image)) : QPolygonF();
  const auto& box = detection.bbox;
  const double cx = box.center.position.x, cy = box.center.position.y;
  const double hx = 0.5 * box.size_x, hy = 0.5 * box.size_y;
  const double c = std::cos(box.center.theta), s = std::sin(box.center.theta);
  QPolygonF polygon;
  for (const auto& [dx, dy] : {std::pair{-hx, -hy}, std::pair{hx, -hy}, std::pair{hx, hy}, std::pair{-hx, hy}})
    polygon << QPointF(cx + c * dx - s * dy, cy + s * dx + c * dy);
  return polygon;
}

bool maskOn(const sensor_msgs::msg::Image& mask, uint32_t u, uint32_t v) {
  return mask.data[static_cast<size_t>(v) * mask.step + u] >= 128;
}

void paintMask(QPainter& painter, const ImageEvidence& image, const QTransform& transform, const QColor& color,
               const ImageEvidenceStyle& style, double opacity, bool stale) {
  const auto& mask = image.mask;
  if (mask.data.empty()) return;  // Metadata and binary values were validated before painting.

  const QRectF target_roi = transform.mapRect(roiRect(image));

  if (style.mask_mode != MaskMode::Contour && style.mask_alpha > 0.0) {
    QColor fill = color;
    fill.setAlphaF(std::clamp(style.mask_alpha * opacity, 0.0, 1.0));
    const QRgb on = qPremultiply(fill.rgba());
    QImage colored(static_cast<int>(mask.width), static_cast<int>(mask.height), QImage::Format_ARGB32_Premultiplied);
    if (colored.isNull()) return;
    for (uint32_t v = 0; v < mask.height; ++v) {
      auto* dst = reinterpret_cast<QRgb*>(colored.scanLine(static_cast<int>(v)));
      for (uint32_t u = 0; u < mask.width; ++u) dst[u] = maskOn(mask, u, v) ? on : 0u;
    }
    painter.save();
    painter.setRenderHint(QPainter::SmoothPixmapTransform, false);
    painter.drawImage(target_roi, colored);
    painter.restore();
  }

  if (style.mask_mode != MaskMode::Filled) {
    // staircase outline along mask pixel edges; stays crisp at any canvas scale
    const double kx = static_cast<double>(image.roi.width) / mask.width;
    const double ky = static_cast<double>(image.roi.height) / mask.height;
    const double ox = image.roi.x_offset, oy = image.roi.y_offset;
    QVector<QLineF> lines;
    const auto edge = [&](double u0, double v0, double u1, double v1) {
      lines.append(transform.map(QLineF(ox + u0 * kx, oy + v0 * ky, ox + u1 * kx, oy + v1 * ky)));
    };
    for (uint32_t v = 0; v < mask.height; ++v) {
      for (uint32_t u = 0; u < mask.width; ++u) {
        if (!maskOn(mask, u, v)) continue;
        if (u == 0 || !maskOn(mask, u - 1, v)) edge(u, v, u, v + 1);
        if (u + 1 == mask.width || !maskOn(mask, u + 1, v)) edge(u + 1, v, u + 1, v + 1);
        if (v == 0 || !maskOn(mask, u, v - 1)) edge(u, v, u + 1, v);
        if (v + 1 == mask.height || !maskOn(mask, u, v + 1)) edge(u, v + 1, u + 1, v + 1);
      }
    }
    QColor line_color = color;
    line_color.setAlphaF(std::clamp(opacity, 0.0, 1.0));
    QPen pen(line_color, style.contour_line_width);
    pen.setCapStyle(Qt::SquareCap);
    if (stale) pen.setStyle(Qt::DotLine);
    painter.setPen(pen);
    painter.drawLines(lines);
  }
}

/** @brief Size of the label box for @p text; empty for empty text. */
QSizeF labelSize(const QString& text, const QFont& font) {
  if (text.isEmpty()) return QSizeF();
  const QFontMetricsF metrics(font);
  const double pad = 0.25 * metrics.height();
  return QSizeF(metrics.horizontalAdvance(text) + 2 * pad, metrics.height() + pad);
}

/**
 * @brief Place a label near @p anchor inside @p bounds without overlapping the labels in @p placed.
 *
 * Prefers the position above the box, then inside its top edge, then below it; if all of them are taken, the
 * label is stacked upwards from the preferred position.
 */
QRectF placeLabel(const QRectF& anchor, const QRectF& bounds, const QSizeF& size, const std::vector<QRectF>& placed) {
  const auto clamped = [&](double y) {
    const double x = std::clamp(anchor.left(), bounds.left(), std::max(bounds.left(), bounds.right() - size.width()));
    y = std::clamp(y, bounds.top(), std::max(bounds.top(), bounds.bottom() - size.height()));
    return QRectF(QPointF(x, y), size);
  };
  const auto is_free = [&](const QRectF& rect) {
    return std::none_of(placed.begin(), placed.end(), [&](const QRectF& other) { return other.intersects(rect); });
  };
  for (const double y : {anchor.top() - size.height(), anchor.top(), anchor.bottom()}) {
    const QRectF rect = clamped(y);
    if (is_free(rect)) return rect;
  }
  QRectF rect = clamped(anchor.top() - size.height());
  for (int i = 0; i < 16 && !is_free(rect); ++i) rect = clamped(rect.top() - size.height());
  return rect;
}

void paintLabel(QPainter& painter, const QRectF& rect, const QString& text, const QColor& color,
                const ImageEvidenceStyle& style, double opacity) {
  QColor background = color;
  background.setAlphaF(std::clamp(style.label_background_alpha * opacity, 0.0, 1.0));
  painter.setPen(Qt::NoPen);
  painter.setBrush(background);
  painter.drawRect(rect);

  // pick black or white text depending on background luminance
  const double luminance = 0.299 * color.redF() + 0.587 * color.greenF() + 0.114 * color.blueF();
  QColor text_color = luminance > 0.6 ? QColor(0, 0, 0) : QColor(255, 255, 255);
  text_color.setAlphaF(std::clamp(opacity, 0.0, 1.0));
  painter.setPen(text_color);
  painter.drawText(rect, Qt::AlignCenter, text);
}

}  // namespace

QImage toQImage(const sensor_msgs::msg::Image& image, std::string* error) {
  const auto fail = [&](const std::string& message) {
    if (error) *error = message;
    return QImage();
  };
  if (image.width == 0 || image.height == 0 || image.data.empty()) return fail("empty image");
  if (image.width > INT32_MAX || image.height > INT32_MAX || image.step > INT32_MAX || image.is_bigendian > 1)
    return fail("image dimensions or byte order cannot be represented by QImage");
  if (static_cast<size_t>(image.step) * image.height > image.data.size())
    return fail("image buffer smaller than step * height");

  const std::string& enc = image.encoding;
  if ((enc == "uyvy" || enc == "yuyv" || enc == "yuv422" || enc == "yuv422_yuy2") && image.width % 2)
    return fail("YUV422 requires an even image width");
  const auto require_step = [&](uint32_t bytes_per_pixel) {
    return uint64_t(image.step) >= uint64_t(image.width) * bytes_per_pixel;
  };

  if ((enc == "rgb8") && require_step(3)) return wrapAndCopy(image, QImage::Format_RGB888);
  if ((enc == "bgr8" || enc == "8UC3") && require_step(3)) return wrapAndCopy(image, QImage::Format_BGR888);
  if ((enc == "rgba8") && require_step(4)) return wrapAndCopy(image, QImage::Format_RGBA8888);
  if ((enc == "bgra8" || enc == "8UC4") && require_step(4)) return convertBgra(image);
  if ((enc == "mono8" || enc == "8UC1") && require_step(1)) return wrapAndCopy(image, QImage::Format_Grayscale8);
  if ((enc == "mono16" || enc == "16UC1") && require_step(2)) return convertMono16(image);
  if ((enc == "uyvy" || enc == "yuv422") && require_step(2)) return convertYuv422(image, true);
  if ((enc == "yuyv" || enc == "yuv422_yuy2") && require_step(2)) return convertYuv422(image, false);
  return fail("unsupported encoding or step for '" + enc + "'");
}

namespace {

struct ImageGroup {
  const ImageEvidence* source;
  std::vector<const ImageEvidenceAnnotation*> items;
  QRectF tile;
  QRectF target;
};

std::vector<ImageGroup> imageGroups(const QRectF& target,
                                   const std::vector<ImageEvidenceAnnotation>& annotations) {
  if (!target.isValid() || !std::isfinite(target.x()) || !std::isfinite(target.y()) ||
      !std::isfinite(target.right()) || !std::isfinite(target.bottom())) return {};
  std::vector<ImageGroup> groups;
  for (const auto& a : annotations) {
    if (!a.detection || !a.image) continue;
    try {
      object_access::sanityCheckDetection2D(*a.detection);
      object_access::sanityCheckImageEvidence(*a.image);
    } catch (const std::exception&) {
      continue;
    }
    if (isStale(*a.image, a.detection->detection) && !hasRoi(*a.image)) continue;
    const auto group = std::find_if(groups.begin(), groups.end(), [&](const ImageGroup& g) {
      return g.source->header == a.image->header && g.source->image_width == a.image->image_width &&
             g.source->image_height == a.image->image_height;
    });
    if (group == groups.end()) groups.push_back({a.image, {&a}, {}, {}});
    else group->items.push_back(&a);
  }
  if (groups.size() == 1) {
    groups.front().tile = groups.front().target = target;
  } else if (!groups.empty()) {
    const size_t columns = static_cast<size_t>(std::ceil(std::sqrt(groups.size())));
    const size_t rows = (groups.size() - 1) / columns + 1;
    const double width = target.width() / columns, height = target.height() / rows;
    for (size_t i = 0; i < groups.size(); ++i) {
      groups[i].tile = QRectF(target.x() + (i % columns) * width, target.y() + (i / columns) * height, width, height);
      groups[i].target = groups[i].tile.adjusted(2, 36, -2, -2);
    }
  }
  return groups;
}

QString acquisitionName(const ImageEvidence& image) {
  const int64_t nanoseconds = static_cast<int64_t>(image.header.stamp.sec) * 1000000000 + image.header.stamp.nanosec;
  const int64_t magnitude = nanoseconds < 0 ? -nanoseconds : nanoseconds;
  return QString::fromStdString(image.header.frame_id) + "\n" + (nanoseconds < 0 ? "-" : "") +
         QString::number(magnitude / 1000000000) + "." +
         QString::number(magnitude % 1000000000).rightJustified(9, '0') +
         QString(" · %1×%2").arg(image.image_width).arg(image.image_height);
}

void paintAcquisition(QPainter& painter, const QRectF& target,
                      std::vector<const ImageEvidenceAnnotation*> items, const ImageEvidenceStyle& style) {
  painter.save();
  painter.setClipRect(target, painter.hasClipping() ? Qt::IntersectClip : Qt::ReplaceClip);
  const QRectF visible = painter.clipBoundingRect().isEmpty() ? target : painter.clipBoundingRect() & target;
  painter.setRenderHint(QPainter::Antialiasing, true);
  painter.setRenderHint(QPainter::TextAntialiasing, true);

  std::stable_partition(items.begin(), items.end(), [](const auto* a) { return !a->highlighted; });
  const auto view = [](const ImageEvidenceAnnotation* a) -> const ImageEvidence& { return *a->image; };

  // layer by layer so that labels are never covered by another object's mask or box
  if (style.draw_crop) {
    for (const auto* a : items) {
      const auto& image = view(a);
      if (image.crop.data.empty() || !hasRoi(image)) continue;
      const QImage crop = toQImage(image.crop);
      if (crop.isNull()) continue;
      const QRectF rect = sourceToTarget(image, target).mapRect(roiRect(image));
      painter.save();
      painter.setOpacity(isStale(image, a->detection->detection) ? style.stale_opacity : 1.0);
      // smooth when shrinking or slightly enlarging, crisp pixels when zoomed in
      painter.setRenderHint(QPainter::SmoothPixmapTransform, rect.width() < 2.0 * crop.width());
      painter.drawImage(rect, crop);
      painter.restore();
    }
  }

  if (style.draw_mask) {
    for (const auto* a : items) {
      const auto& image = view(a);
      const bool stale = isStale(image, a->detection->detection);
      paintMask(painter, image, sourceToTarget(image, target), a->color, style,
                stale ? style.stale_opacity : 1.0, stale);
    }
  }

  for (const auto* a : items) {
    const auto& image = view(a);
    const double opacity = isStale(image, a->detection->detection) ? style.stale_opacity : 1.0;
    const QTransform transform = sourceToTarget(image, target);

    if (style.draw_roi && hasRoi(image)) {
      QColor roi_color = a->color;
      roi_color.setAlphaF(0.8 * opacity);
      painter.setPen(QPen(roi_color, 1.0, Qt::DashLine));
      painter.setBrush(Qt::NoBrush);
      painter.drawRect(transform.mapRect(roiRect(image)));
    }

    if (style.draw_box || a->highlighted) {
      QColor line_color = a->color;
      line_color.setAlphaF(opacity);
      QPen pen(line_color, style.box_line_width * (a->highlighted ? style.highlight_line_scale : 1.0));
      pen.setJoinStyle(Qt::MiterJoin);
      if (isStale(image, a->detection->detection)) pen.setStyle(Qt::DashLine);
      painter.setPen(pen);
      painter.setBrush(Qt::NoBrush);
      painter.drawPolygon(transform.map(annotationPolygon(image, a->detection->detection)));
    }
  }

  if (style.draw_label) {
    QFont font = painter.font();
    font.setPixelSize(std::max(6, style.font_pixel_size));
    font.setBold(true);
    painter.setFont(font);
    // place the highlighted label first so that it keeps its preferred position, then draw it last (on top)
    std::vector<QRectF> placed;
    std::vector<QRectF> rects(items.size());
    for (size_t k = items.size(); k-- > 0;) {
      const auto* a = items[k];
      const auto& image = view(a);
      const QSizeF size = labelSize(a->label, font);
      if (size.isEmpty()) continue;
      const QRectF anchor = sourceToTarget(image, target).map(annotationPolygon(image, a->detection->detection)).boundingRect();
      rects[k] = placeLabel(anchor, visible, size, placed);
      placed.push_back(rects[k]);
    }
    for (size_t k = 0; k < items.size(); ++k) {
      const auto* a = items[k];
      if (rects[k].isEmpty()) continue;
      const double opacity = isStale(view(a), a->detection->detection) && !a->highlighted
                                 ? style.stale_opacity : 1.0;
      paintLabel(painter, rects[k], a->label, a->color, style, opacity);
    }
  }

  painter.restore();
}

}  // namespace

void paintImageEvidence(QPainter& painter, const QRectF& target,
                        const std::vector<ImageEvidenceAnnotation>& annotations,
                        const ImageEvidenceStyle& style) {
  const auto groups = imageGroups(target, annotations);
  for (const auto& group : groups) {
    if (!group.target.isValid()) continue;
    if (groups.size() > 1) {
      painter.save();
      painter.setClipRect(group.tile, Qt::IntersectClip);
      QFont font = painter.font();
      font.setPixelSize(12);
      painter.setFont(font);
      painter.setPen(Qt::white);
      painter.drawText(group.tile.adjusted(4, 2, -4, 0), Qt::AlignTop | Qt::AlignLeft, acquisitionName(*group.source));
      painter.restore();
    }
    paintAcquisition(painter, group.target, group.items, style);
  }
}

int annotationAt(const QRectF& target, const std::vector<ImageEvidenceAnnotation>& annotations,
                 const QPointF& point) {
  int best = -1;
  double best_area = std::numeric_limits<double>::infinity();
  for (const auto& group : imageGroups(target, annotations)) {
    if (!group.target.isValid() || !group.target.contains(point)) continue;
    for (const auto* a : group.items) {
      const QPolygonF box = sourceToTarget(*a->image, group.target).map(annotationPolygon(*a->image, a->detection->detection));
      const QRectF bounds = box.boundingRect();
      const double area = bounds.width() * bounds.height();
      if (area < best_area && box.containsPoint(point, Qt::OddEvenFill)) {
        best = static_cast<int>(a - annotations.data());
        best_area = area;
      }
    }
  }
  return best;
}

QString classificationName(uint8_t type) {
  const auto id = object_access::className(type);
  return id.empty() ? QString::number(type) : QString::fromStdString(id).toLower();
}

QColor defaultClassificationColor(uint8_t type) {
  if (object_access::isTrafficSignClass(type)) return QColor(255, 80, 80);
  if (object_access::isTrafficLightClass(type)) {
    switch (object_access::trafficLightColor(type)) {
      case 1: return QColor(255, 40, 40);
      case 2: return QColor(255, 130, 0);
      case 3: return QColor(255, 220, 0);
      case 4: return QColor(40, 220, 70);
      case 255: return QColor(90, 90, 90);
      default: return QColor(255, 190, 0);
    }
  }
  switch (type) {
    case ObjectClassification::PEDESTRIAN:
    case ObjectClassification::VRU:
    case ObjectClassification::MICRO: return QColor(25, 255, 255);
    case ObjectClassification::BICYCLE:
    case ObjectClassification::MOTORCYCLE: return QColor(255, 255, 25);
    case ObjectClassification::CAR:
    case ObjectClassification::UTILITY:
    case ObjectClassification::BUS: return QColor(25, 25, 255);
    case ObjectClassification::ANIMAL: return QColor(0, 128, 128);
    case ObjectClassification::UNCLASSIFIED:
    case ObjectClassification::UNKNOWN: return QColor(128, 128, 128);
    default: return QColor(128, 128, 128);
  }
}

}  // namespace rendering
}  // namespace perception_msgs
