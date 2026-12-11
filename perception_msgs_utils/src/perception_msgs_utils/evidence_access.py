# Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
# SPDX-License-Identifier: MIT

"""Validation and conversion of detections with sensor evidence."""

from copy import deepcopy
import math
import re

from perception_msgs.msg import (
    DetectionQuality, ImageEvidence, Evidence, Detection2D, Detection2DList,
    Detection2DWithEvidence, Detection2DListWithEvidence,
    Object, ObjectWithEvidence, ObjectListWithEvidence, ObjectList,
    ObjectClassification,
    HEXASTATIC, HEXAMOTION, ISCACTR,
)
from .class_taxonomy import class_id, class_name
from .checks import sanity_check_full_state
from .state_getters import get_x, get_y, get_z
from vision_msgs.msg import Detection2D as VisionDetection2D, Detection2DArray

__all__ = [
    'sanity_check_detection_quality', 'sanity_check_image_evidence', 'sanity_check_evidence',
    'sanity_check_detection2d', 'sanity_check_detection2d_list',
    'sanity_check_object', 'sanity_check_object_list', 'sanity_check_object_list_with_evidence',
    'sanity_check_detection2d_with_evidence', 'sanity_check_detection2d_list_with_evidence',
    'sanity_check_object_with_evidence', 'to_object_list', 'to_detection2d_list', 'to_detection2d_array',
    'to_object_classifications', 'localize_detection',
]


def sanity_check_detection_quality(quality: DetectionQuality) -> None:
    """Require a named quality in [0,1], or the default empty metric and value=-1."""
    if quality.value == -1.0 and not quality.metric:
        return
    if not quality.metric or not math.isfinite(quality.value) or not 0 <= quality.value <= 1:
        raise ValueError('Detection quality needs a metric and a value in [0,1], or neither')


def _check_probability(value, optional=False):
    if optional and value == -1.0:
        return
    if not math.isfinite(value) or not 0 <= value <= 1:
        raise ValueError('Detection probability must be in [0,1]')


def _check_header(header):
    if not header.frame_id or not 0 <= header.stamp.nanosec < 1_000_000_000:
        raise ValueError('Invalid frame or timestamp')


def _checked_class_id(name):
    code = class_id(name)
    if code is None:
        raise ValueError(f'Unknown ObjectClassification name: {name}')
    return code


def _check_object_classifications(obj):
    states = [obj.state, *obj.state_history]
    states.extend(state for prediction in obj.state_predictions for state in prediction.states)
    for state in states:
        for classification in state.classifications:
            if not class_name(classification.type):
                raise ValueError(f'Unknown ObjectClassification code: {classification.type}')
            _check_probability(classification.probability)


def _check_detection_classifications(detection):
    for result in detection.results:
        _checked_class_id(result.hypothesis.class_id)
        _check_probability(result.hypothesis.score)


def _check_pixels(pixels, image, mask):
    if len(pixels.data) == 0:
        if pixels.width or pixels.height or pixels.step:
            raise ValueError('Absent pixels must have zero dimensions and stride')
        return
    if (not pixels.width or not pixels.height or not image.roi.width or not image.roi.height or
            pixels.header != image.header or pixels.is_bigendian not in (0, 1) or
            pixels.step * pixels.height != len(pixels.data)):
        raise ValueError('Invalid evidence image storage or acquisition header')
    if pixels.encoding in ('uyvy', 'yuyv', 'yuv422', 'yuv422_yuy2') and pixels.width % 2:
        raise ValueError('YUV422 evidence requires an even image width')
    sizes = {'mono8': 1, 'mono16': 2, 'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4,
             'rgb16': 6, 'bgr16': 6, 'rgba16': 8, 'bgra16': 8, 'yuv422': 2, 'yuv422_yuy2': 2,
             'uyvy': 2, 'yuyv': 2}
    size = sizes.get(pixels.encoding)
    if pixels.encoding in ('bayer_rggb8', 'bayer_bggr8', 'bayer_gbrg8', 'bayer_grbg8'):
        size = 1
    elif pixels.encoding in ('bayer_rggb16', 'bayer_bggr16', 'bayer_gbrg16', 'bayer_grbg16'):
        size = 2
    match = re.fullmatch(r'(8[US]|16[US]|32[USF]|64F)C([1-9][0-9]*)', pixels.encoding)
    if match:
        size = int(match[1][:-1]) // 8 * int(match[2])
    if size is None or pixels.step < pixels.width * size or (mask and pixels.encoding != 'mono8'):
        raise ValueError('Invalid evidence image encoding, stride or mask encoding')
    if mask:
        for row in range(pixels.height):
            if any(value not in (0, 255) for value in pixels.data[row * pixels.step:row * pixels.step + pixels.width]):
                raise ValueError('Instance mask values must be 0 or 255')


def sanity_check_image_evidence(image: ImageEvidence) -> None:
    """Validate acquisition metadata, ROI, crop and mask independently of an estimate."""
    _check_header(image.header)
    roi = image.roi
    if (not image.image_width or not image.image_height or roi.do_rectify or
            roi.x_offset + roi.width > image.image_width or
            roi.y_offset + roi.height > image.image_height):
        raise ValueError('Invalid source image or evidence ROI')
    _check_pixels(image.crop, image, False)
    _check_pixels(image.mask, image, True)


def sanity_check_evidence(evidence: Evidence) -> None:
    """Validate optional single-modality evidence and the mapping of pixels to their source ROI."""
    if len(evidence.image) + len(evidence.point_cloud) > 1:
        raise ValueError('Evidence supports at most one modality')
    for image in evidence.image:
        sanity_check_image_evidence(image)
    for cloud in evidence.point_cloud:
        _check_header(cloud.header)
        if (cloud.row_step * cloud.height != len(cloud.data) or
                cloud.row_step < cloud.point_step * cloud.width or
                (cloud.width and (not cloud.height or not cloud.point_step or not cloud.fields))):
            raise ValueError('Invalid point cloud evidence storage or acquisition frame')
        sizes = (0, 1, 1, 2, 2, 4, 4, 4, 8)
        for field in cloud.fields:
            if (not 0 < field.datatype < len(sizes) or not field.name or not field.count or
                    field.offset + field.count * sizes[field.datatype] > cloud.point_step):
                raise ValueError('Invalid point cloud evidence field')


def sanity_check_detection2d(entry: Detection2D) -> None:
    """Validate current image geometry and separate existence, class and quality scores."""
    detection = entry.detection
    _check_header(detection.header)
    box = detection.bbox
    values = (box.center.position.x, box.center.position.y, box.center.theta, box.size_x, box.size_y)
    if (not all(math.isfinite(v) for v in values) or
            box.size_x <= 0 or box.size_y <= 0):
        raise ValueError('Invalid 2D detection frame or bounding box')
    _check_probability(entry.existence_probability, optional=True)
    _check_detection_classifications(detection)
    sanity_check_detection_quality(entry.quality)


def sanity_check_detection2d_list(detections: Detection2DList) -> None:
    """Require one current estimate frame and time for a plain detection list."""
    _check_header(detections.header)
    for entry in detections.detections:
        sanity_check_detection2d(entry)
        if entry.detection.header != detections.header:
            raise ValueError('Detection list must share the current estimate frame and time')


def sanity_check_detection2d_with_evidence(entry: Detection2DWithEvidence) -> None:
    """Validate the estimate and its independently acquired evidence."""
    sanity_check_detection2d(entry.detection)
    sanity_check_evidence(entry.evidence)


def sanity_check_detection2d_list_with_evidence(detections: Detection2DListWithEvidence) -> None:
    """Require one current estimate frame and time; retained source acquisitions may differ."""
    _check_header(detections.header)
    for entry in detections.detections:
        sanity_check_detection2d_with_evidence(entry)
        if entry.detection.detection.header != detections.header:
            raise ValueError('Detection list must share the current estimate frame and time')


def sanity_check_object(obj: Object) -> None:
    """Validate semantic scores; metric state layout checks use the existing state utilities."""
    _check_probability(obj.existence_probability)
    _check_object_classifications(obj)


def sanity_check_object_list(objects: ObjectList) -> None:
    """Validate metric object scores without requiring identical state timestamps."""
    for obj in objects.objects:
        sanity_check_object(obj)


def sanity_check_object_with_evidence(entry: ObjectWithEvidence) -> None:
    """Validate the metric object and its independently acquired evidence."""
    sanity_check_object(entry.object)
    sanity_check_evidence(entry.evidence)


def sanity_check_object_list_with_evidence(objects: ObjectListWithEvidence) -> None:
    """Validate each metric object and its evidence."""
    for entry in objects.objects:
        sanity_check_object_with_evidence(entry)


def to_object_classifications(hypotheses):
    """Convert hypotheses or a standard detection to numeric classes, without renormalization."""
    if isinstance(hypotheses, VisionDetection2D):
        hypotheses = (result.hypothesis for result in hypotheses.results)
    result = []
    for hypothesis in hypotheses:
        code = _checked_class_id(hypothesis.class_id)
        _check_probability(hypothesis.score)
        result.append(ObjectClassification(type=code, probability=hypothesis.score))
    return result


def localize_detection(detection: Detection2D | Detection2DWithEvidence,
                       localized_object: Object) -> Object | ObjectWithEvidence:
    """Attach caller-estimated metric geometry, class probabilities and acquisition evidence."""
    if isinstance(detection, Detection2DWithEvidence):
        sanity_check_evidence(detection.evidence)
        return ObjectWithEvidence(object=localize_detection(detection.detection, localized_object),
                                  evidence=deepcopy(detection.evidence))
    sanity_check_detection2d(detection)
    if detection.existence_probability < 0:
        raise ValueError('Localization requires an explicit existence probability')
    state = localized_object.state
    _check_header(state.header)
    if state.model_id not in (HEXASTATIC.MODEL_ID, HEXAMOTION.MODEL_ID, ISCACTR.MODEL_ID):
        raise ValueError('Localization requires a generic metric object model')
    sanity_check_full_state(state)
    if not all(math.isfinite(value) for value in (get_x(state), get_y(state), get_z(state))):
        raise ValueError('Localization requires a valid metric position')
    result = deepcopy(localized_object)
    result.existence_probability = detection.existence_probability
    result.state.classifications = to_object_classifications(detection.detection)
    sanity_check_object(result)
    return result


def to_object_list(objects: ObjectListWithEvidence) -> ObjectList:
    """Copy a plain ObjectList for existing consumers, omitting evidence."""
    result = ObjectList(header=deepcopy(objects.header), objects=[deepcopy(e.object) for e in objects.objects])
    for target in result.objects:
        _check_object_classifications(target)
    return result


def to_detection2d_list(detections: Detection2DListWithEvidence) -> Detection2DList:
    """Remove evidence while retaining existence, class scores and quality."""
    for entry in detections.detections:
        _check_detection_classifications(entry.detection.detection)
    return Detection2DList(header=deepcopy(detections.header),
                           detections=[deepcopy(e.detection) for e in detections.detections])


def to_detection2d_array(detections: Detection2DList | Detection2DListWithEvidence) -> Detection2DArray:
    """Copy standard detections, omitting separate existence, quality and any evidence."""
    if isinstance(detections, Detection2DListWithEvidence):
        detections = to_detection2d_list(detections)
    for entry in detections.detections:
        _check_detection_classifications(entry.detection)
    return Detection2DArray(header=deepcopy(detections.header),
                            detections=[deepcopy(e.detection) for e in detections.detections])
