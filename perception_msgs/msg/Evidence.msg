# Supporting sensor data for the same detection/object, possibly from several acquisitions.
# Both lists are independent and may be empty; matching indices do not imply pairing.
# Each payload retains its acquisition frame and timestamp; these may differ between entries.
ImageEvidence[] image
sensor_msgs/PointCloud2[] point_cloud
