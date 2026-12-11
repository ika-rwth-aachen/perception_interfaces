# Current image-space estimate; bbox is in original image pixels. No metric state or track is required.
# results contain semantic hypotheses conditioned on object existence, not multiplied by quality.
# class_id must be an ObjectClassification constant name.
vision_msgs/Detection2D detection

# Object presence in [0,1]; -1 means unavailable. Do not substitute a combined ranking score.
float64 existence_probability -1.0
DetectionQuality quality
