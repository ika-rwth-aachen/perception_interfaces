# Supporting sensor data for a particular detection. At most one modality is populated.
# Both empty means no evidence. Each payload retains its acquisition frame and timestamp.
ImageEvidence[<=1] image
sensor_msgs/PointCloud2[<=1] point_cloud
