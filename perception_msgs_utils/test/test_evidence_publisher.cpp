// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

#include <rclcpp/rclcpp.hpp>
#include <perception_msgs_utils/evidence_access.hpp>
#include <iostream>

int main(int argc, char** argv) {
  using namespace perception_msgs::object_access;
  if (argc > 1 && std::string(argv[1]) == "--class-names") {
    for (unsigned int code = 0; code < 256; ++code)
      std::cout << code << '\t' << className(code) << '\n';
    return 0;
  }
  if (argc > 1 && std::string(argv[1]) == "--numeric-class-ids") {
    for (int i = 2; i < argc; ++i) {
      uint8_t code = 0;
      const bool known = classId(argv[i], code);
      std::cout << argv[i] << '\t' << (known ? static_cast<int>(code) : -1) << '\n';
    }
    return 0;
  }
  if (argc > 1 && std::string(argv[1]) == "--class-groups") {
    for (unsigned int code = 0; code < 256; ++code)
      std::cout << code << '\t' << isTrafficLightClass(code) << '\t' << isTrafficSignClass(code)
                << '\t' << static_cast<unsigned int>(trafficLightColor(code)) << '\n';
    return 0;
  }
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("synthetic_cpp_evidence_publisher");
  auto publisher = node->create_publisher<perception_msgs::msg::Detection2DListWithEvidence>(argv[1], 10);
  perception_msgs::msg::Detection2DListWithEvidence list;
  list.header.frame_id = "camera_optical";
  list.detections.emplace_back();
  auto& entry = list.detections.front();
  entry.detection.detection.header = list.header;
  entry.detection.detection.id = "cpp-sign";
  entry.detection.detection.bbox.size_x = entry.detection.detection.bbox.size_y = 1.0;
  entry.detection.existence_probability = 0.9;
  entry.detection.quality.metric = "box_iou_2d";
  entry.detection.quality.value = 0.6;
  entry.evidence.image.emplace_back();
  auto& image = entry.evidence.image.front();
  image.header = list.header;
  image.image_width = image.image_height = image.roi.width = image.roi.height = 1;
  image.crop.header = list.header;
  image.crop.width = image.crop.height = 1;
  image.crop.step = 3;
  image.crop.encoding = "rgb8";
  image.crop.data = {1, 2, 3};
  auto other_image = image;
  other_image.header.frame_id = "rear_camera";
  other_image.header.stamp.sec = 1;
  other_image.crop.header = other_image.header;
  other_image.crop.data = {4, 5, 6};
  entry.evidence.image.push_back(other_image);
  for (int i = 0; i < 2; ++i) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "lidar_" + std::to_string(i);
    cloud.header.stamp.sec = i + 2;
    cloud.width = cloud.height = 1;
    cloud.point_step = cloud.row_step = 4;
    sensor_msgs::msg::PointField field;
    field.name = "x";
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
    cloud.fields.push_back(field);
    cloud.data = {0, 0, static_cast<uint8_t>(i == 0 ? 128 : 0), static_cast<uint8_t>(i == 0 ? 63 : 64)};
    entry.evidence.point_cloud.push_back(cloud);
  }
  perception_msgs::object_access::sanityCheckDetection2DListWithEvidence(list);
  auto timer = node->create_wall_timer(std::chrono::milliseconds(100), [&]() { publisher->publish(list); });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
