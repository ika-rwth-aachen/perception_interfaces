// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>
#include <QApplication>
#include <QPainter>
#include <perception_msgs/rendering/image_evidence/image_evidence_painter.hpp>
#include <perception_msgs_utils/object_access.hpp>

using namespace perception_msgs;
using namespace perception_msgs::rendering;

TEST(ImageEvidence, CropMaskBoxAndHitTesting) {
  msg::Detection2DWithEvidence entry;
  entry.detection.detection.header.frame_id = "camera";
  entry.detection.detection.bbox.center.position.x = 3;
  entry.detection.detection.bbox.center.position.y = 3;
  entry.detection.detection.bbox.size_x = entry.detection.detection.bbox.size_y = 4;
  entry.evidence.image.emplace_back();
  auto& image = entry.evidence.image.front();
  image.header = entry.detection.detection.header;
  image.image_width = image.image_height = 8;
  image.roi.width = image.roi.height = 8;
  image.crop.header = image.header;
  image.crop.width = image.crop.height = 8;
  image.crop.encoding = "rgb8";
  image.crop.step = 24;
  image.crop.data.assign(192, 100);
  image.mask.header = image.header;
  image.mask.width = image.mask.height = 8;
  image.mask.encoding = "mono8";
  image.mask.step = 8;
  image.mask.data.assign(64, 0);
  image.mask.data[3 * 8 + 3] = 255;
  ImageEvidenceAnnotation annotation;
  annotation.entry = &entry;
  annotation.color = Qt::red;
  annotation.label = "speed limit 100";
  QImage canvas(128, 128, QImage::Format_ARGB32);
  canvas.fill(Qt::black);
  QPainter painter(&canvas);
  ImageEvidenceStyle style;
  style.draw_crop = true;
  paintImageEvidence(painter, canvas.rect(), {annotation}, style);
  painter.end();
  EXPECT_NE(canvas.pixelColor(120, 120), QColor(Qt::black));
  EXPECT_EQ(annotationAt(canvas.rect(), {annotation}, QPointF(48, 48)), 0);
  EXPECT_EQ(annotationAt(canvas.rect(), {annotation}, QPointF(125, 125)), -1);
  EXPECT_TRUE(canvas.save("/tmp/perception-image-evidence.png"));
  auto converted = toQImage(image.crop);
  image.crop.data[0] = 0;
  EXPECT_EQ(converted.pixelColor(0, 0).red(), 100);  // deep copy
}

TEST(ImageEvidence, MalformedPixelsAndAnnotationsAreRejectedWithoutCrashing) {
  sensor_msgs::msg::Image malformed;
  malformed.width = 100;
  malformed.height = 100;
  malformed.step = 1;
  malformed.encoding = "rgb8";
  malformed.data = {1};
  EXPECT_TRUE(toQImage(malformed).isNull());
  malformed.width = 0x80000000u;
  malformed.height = 1;
  malformed.encoding = "mono16";
  EXPECT_TRUE(toQImage(malformed).isNull());  // reject before uint32 stride multiplication can overflow
  msg::Detection2DWithEvidence invalid;
  ImageEvidenceAnnotation annotation;
  annotation.entry = &invalid;
  QImage canvas(64, 64, QImage::Format_ARGB32);
  QPainter painter(&canvas);
  EXPECT_NO_THROW(paintImageEvidence(painter, canvas.rect(), {annotation}, ImageEvidenceStyle()));
  EXPECT_EQ(annotationAt(canvas.rect(), {annotation}, QPointF(1, 1)), -1);
}

TEST(ImageEvidence, DifferentAcquisitionUsesRoiInsteadOfCurrentBox) {
  for (const bool different_frame : {false, true}) {
    for (const bool mask_only : {false, true}) {
      msg::Detection2DWithEvidence entry;
      entry.detection.detection.header.frame_id = "camera";
      entry.detection.detection.header.stamp.sec = 9;
      entry.detection.detection.bbox.center.position.x = entry.detection.detection.bbox.center.position.y = 3;
      entry.detection.detection.bbox.size_x = entry.detection.detection.bbox.size_y = 2;
      entry.evidence.image.emplace_back();
      auto& image = entry.evidence.image.front();
      image.header = entry.detection.detection.header;
      if (different_frame) image.header.frame_id = "other_camera";
      else image.header.stamp.sec = 7;
      image.image_width = image.image_height = 10;
      image.roi.x_offset = image.roi.y_offset = 6;
      image.roi.width = image.roi.height = 2;
      auto& pixels = mask_only ? image.mask : image.crop;
      pixels.header = image.header;
      pixels.width = pixels.height = 2;
      pixels.encoding = mask_only ? "mono8" : "rgb8";
      pixels.step = mask_only ? 2 : 6;
      pixels.data.assign(pixels.step * pixels.height, mask_only ? 255 : 100);
      ImageEvidenceAnnotation annotation;
      annotation.entry = &entry;
      annotation.color = Qt::red;
      ImageEvidenceStyle style;
      style.draw_crop = true;
      style.draw_label = false;
      style.mask_mode = MaskMode::Filled;
      style.mask_alpha = 1.0;
      QImage canvas(100, 100, QImage::Format_ARGB32);
      canvas.fill(Qt::black);
      QPainter painter(&canvas);
      paintImageEvidence(painter, canvas.rect(), {annotation}, style);
      painter.end();
      EXPECT_EQ(canvas.pixelColor(20, 30), QColor(Qt::black));  // current box must not be drawn
      EXPECT_NEAR(canvas.pixelColor(70, 70).red(), (mask_only ? 255 : 100) * style.stale_opacity, 2);
      EXPECT_EQ(annotationAt(canvas.rect(), {annotation}, QPointF(30, 30)), -1);
      EXPECT_EQ(annotationAt(canvas.rect(), {annotation}, QPointF(70, 70)), 0);
    }
  }
}

TEST(ImageEvidence, PackedYuvUsesBothLuminanceValuesAndRejectsIncompletePairs) {
  sensor_msgs::msg::Image image;
  image.width = 2;
  image.height = 1;
  image.step = 4;
  for (const auto& encoding : {"uyvy", "yuv422", "yuyv", "yuv422_yuy2"}) {
    image.encoding = encoding;
    image.width = 2;
    image.data = (image.encoding == "uyvy" || image.encoding == "yuv422")
                     ? std::vector<uint8_t>{128, 16, 128, 235}
                     : std::vector<uint8_t>{16, 128, 235, 128};
    const auto converted = toQImage(image);
    ASSERT_FALSE(converted.isNull());
    EXPECT_EQ(converted.pixelColor(0, 0), QColor(Qt::black));
    EXPECT_EQ(converted.pixelColor(1, 0), QColor(Qt::white));
    image.width = 1;
    EXPECT_TRUE(toQImage(image).isNull());
  }
}

TEST(ImageEvidence, ClassificationLabelsUseTheMessageRegistry) {
  for (const auto& entry : object_access::detail::kClassNames) {
    EXPECT_EQ(classificationName(entry.type), QString::fromStdString(object_access::className(entry.type)).toLower());
  }
  EXPECT_EQ(classificationName(255), "255");
}

int main(int argc, char** argv) {
  QApplication application(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
