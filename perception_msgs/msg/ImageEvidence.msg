# Acquisition header and dimensions of the original image, unchanged by metric TF.
std_msgs/Header header
uint32 image_width
uint32 image_height

# Axis-aligned source region covered by crop and mask, before resizing; do_rectify=false.
# This may include padding around the detection box. No rotation, warping or letterboxing.
sensor_msgs/RegionOfInterest roi

# Optional pixels; empty data means absent. Headers equal the acquisition header.
# Both cover the entire ROI, but may be resized independently.
sensor_msgs/Image crop
sensor_msgs/Image mask  # mono8 instance mask: 0 background, 255 object
