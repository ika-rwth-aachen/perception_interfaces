###########################################################################################################################################################
#   BOX2D (rotated bounding box in a camera image)
###########################################################################################################################################################
uint8 MODEL_ID=22
uint8 CONTINUOUS_STATE_SIZE=5
uint8 DISCRETE_STATE_SIZE=6

#   The BOX2D state model (N=5 & M=6) has the following entries
#   Pixel coordinates refer to the original image: x right, y down, (0, 0) at the top-left corner of the top-left pixel.
#   ObjectState.header is the acquisition header of that image; sensor_id contains exactly one camera.
#   Pixels are not metric coordinates and must never be transformed with TF.
#   continuous_state:
uint8 CENTER_X=0      # x position of the box center [px]
uint8 CENTER_Y=1      # y position of the box center [px]
uint8 WIDTH=2         # box extent along its rotated x-axis [px]
uint8 HEIGHT=3        # box extent along its rotated y-axis [px]
uint8 ROTATION=4      # box rotation, clockwise in the image [rad]
#   discrete_state:
uint8 IMAGE_WIDTH=0   # width of the original image [px]
uint8 IMAGE_HEIGHT=1  # height of the original image [px]
uint8 ROI_X=2         # left edge of the region covered by crop and mask, before resizing [px]
uint8 ROI_Y=3         # top edge of the region covered by crop and mask, before resizing [px]
uint8 ROI_WIDTH=4     # width of the region covered by crop and mask, before resizing [px]
uint8 ROI_HEIGHT=5    # height of the region covered by crop and mask, before resizing [px]
###########################################################################################################################################################
