# Image payloads of an object with a BOX2D state; the geometry is part of the state.
# Both payloads cover the ROI and may be resized independently. Either payload may be empty.
# The mask is mono8 (0 background, 255 object).
sensor_msgs/Image crop
sensor_msgs/Image mask
# Region of the original image covered by crop and mask, before resizing [px].
# It lies within the image size of the BOX2D state; do_rectify is unused and must be false.
sensor_msgs/RegionOfInterest roi
