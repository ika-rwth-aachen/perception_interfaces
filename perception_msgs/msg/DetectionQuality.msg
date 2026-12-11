# Estimated geometric accuracy, separate from existence and class probability.
# Examples: "box_iou_2d", "box_iou_3d", "mask_iou". Custom metrics must document their meaning.
# Values are in [0,1], larger is better; this is not necessarily a probability.
# Empty metric and value=-1 mean unavailable. Reset after changing geometry unless re-estimated.
string metric
float64 value -1.0
