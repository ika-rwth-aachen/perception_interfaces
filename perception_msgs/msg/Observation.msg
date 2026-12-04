# Exactly one of the alternatives is set; perception_msgs_utils validates this.
# An image observation requires a BOX2D state, a point-cloud observation a metric state model.
ImageObservation[<=1] image
sensor_msgs/PointCloud2[<=1] point_cloud
