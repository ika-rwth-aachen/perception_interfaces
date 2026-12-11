# Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
# SPDX-License-Identifier: MIT

from copy import deepcopy
import math

import pytest
from perception_msgs.msg import (
    Detection2DList, Detection2DWithEvidence, Detection2DListWithEvidence, DetectionQuality,
    Object, ObjectList, ObjectListWithEvidence, ObjectWithEvidence, ObjectState, ObjectStatePrediction,
)
from sensor_msgs.msg import PointCloud2, PointField
from rclpy.serialization import deserialize_message, serialize_message
from vision_msgs.msg import ObjectHypothesisWithPose
from perception_msgs_utils import (
    sanity_check_detection2d_with_evidence, sanity_check_detection2d_list_with_evidence,
    sanity_check_detection_quality, sanity_check_evidence, to_detection2d_array, to_object_list,
    sanity_check_detection2d, sanity_check_detection2d_list, sanity_check_image_evidence,
    sanity_check_object, sanity_check_object_list, sanity_check_object_list_with_evidence,
    to_detection2d_list, localize_detection, initialize_state,
)
from perception_msgs.msg import ImageEvidence


def image_detection():
    entry = Detection2DWithEvidence()
    entry.detection.detection.header.frame_id = 'camera_optical'
    entry.detection.detection.header.stamp.sec = 7
    entry.detection.detection.bbox.center.position.x = 110.0
    entry.detection.detection.bbox.center.position.y = 55.0
    entry.detection.detection.bbox.size_x = 20.0
    entry.detection.detection.bbox.size_y = 10.0
    entry.detection.existence_probability = 0.9
    entry.detection.quality.metric, entry.detection.quality.value = 'box_iou_2d', 0.6
    image = ImageEvidence()
    image.header = deepcopy(entry.detection.detection.header)
    image.image_width, image.image_height = 640, 480
    image.roi.x_offset, image.roi.y_offset = 100, 50
    image.roi.width, image.roi.height = 20, 10
    image.crop.header = deepcopy(image.header)
    image.crop.width, image.crop.height = 10, 5
    image.crop.encoding, image.crop.step = 'rgb8', 30
    image.crop.data = bytes(150)
    entry.evidence.image = [image]
    return entry


def point_cloud(frame='lidar', stamp=10):
    cloud = PointCloud2()
    cloud.header.frame_id, cloud.header.stamp.sec = frame, stamp
    cloud.width = cloud.height = 1
    cloud.point_step = cloud.row_step = 4
    cloud.data = bytes(4)
    cloud.fields = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1)]
    return cloud


@pytest.mark.parametrize('images', [0, 1, 2, 5])
@pytest.mark.parametrize('clouds', [0, 1, 2, 5])
def test_multiple_acquisitions_survive_serialization_localization_and_copy_independently(images, clouds):
    from perception_msgs.msg import HEXASTATIC
    entry = image_detection()
    image = entry.evidence.image[0]
    entry.evidence.image = [deepcopy(image) for _ in range(images)]
    for i, acquisition in enumerate(entry.evidence.image):
        acquisition.header.frame_id = f'camera_{i}'
        acquisition.header.stamp.sec += i
        acquisition.crop.header = deepcopy(acquisition.header)
    entry.evidence.point_cloud = [point_cloud(f'lidar_{i}', 10 + i) for i in range(clouds)]
    sanity_check_detection2d_with_evidence(entry)
    assert deserialize_message(serialize_message(entry), Detection2DWithEvidence) == entry
    obj = Object()
    initialize_state(obj, HEXASTATIC.MODEL_ID)
    obj.state.header.frame_id = 'map'
    localized = localize_detection(entry, obj)
    assert localized.evidence == entry.evidence
    for payload in ('image', 'point_cloud'):
        if not getattr(entry.evidence, payload):
            continue
        last = getattr(localized.evidence, payload)[-1]
        if payload == 'image':
            last.crop.data[0] = 123
            assert entry.evidence.image[-1].crop.data[0] == 0
            last.crop.step = 1
        else:
            last.data[0] = 123
            assert entry.evidence.point_cloud[-1].data[0] == 0
            last.fields[0].offset = 1
        with pytest.raises(ValueError):
            sanity_check_evidence(localized.evidence)
        localized.evidence = deepcopy(entry.evidence)


def test_stationary_geometry_supports_pose_dimensions_and_covariance():
    import perception_msgs_utils as access
    from perception_msgs.msg import HEXASTATIC
    obj = Object()
    initialize_state(obj, HEXASTATIC.MODEL_ID)
    expected = dict(x=1.0, y=2.0, z=3.0, roll=0.1, pitch=0.2, yaw=0.3,
                    length=0.02, width=0.6, height=0.8)
    for field, value in expected.items():
        getattr(access, 'set_' + field)(obj, value)
    for field, value in expected.items():
        assert getattr(access, 'get_' + field)(obj) == pytest.approx(value)
    assert access.get_continuous_state_size(obj) == 9
    assert not access.get_discrete_state(obj)
    assert not access.has_vel_lon(HEXASTATIC.MODEL_ID)
    assert not access.has_acc_lon(HEXASTATIC.MODEL_ID)
    access.set_continuous_state_covariance_diagonal(obj, [0.25] * 9)
    access.sanity_check_full_state(obj)
    pose = access.get_pose_with_covariance(obj)
    assert pose.pose.position.x == 1.0
    assert all(pose.covariance[7 * i] == 0.25 for i in range(6))


def test_independently_resized_crop_and_mask():
    entry = image_detection()
    image = entry.evidence.image[0]
    image.mask.header = deepcopy(image.header)
    image.mask.width, image.mask.height, image.mask.step = 20, 10, 20
    image.mask.encoding, image.mask.data = 'mono8', bytes([255]) * 200
    sanity_check_detection2d_with_evidence(entry)


@pytest.mark.parametrize('encoding', ['uyvy', 'yuyv', 'yuv422', 'yuv422_yuy2'])
def test_yuv422_requires_complete_pixel_pairs(encoding):
    image = image_detection().evidence.image[0]
    image.crop.encoding = encoding
    sanity_check_image_evidence(image)
    image.crop.width = 9
    with pytest.raises(ValueError):
        sanity_check_image_evidence(image)


@pytest.mark.parametrize('nanosec', [0, 999_999_999])
def test_normalized_timestamps_allow_the_full_seconds_range(nanosec):
    entry = image_detection()
    entry.detection.detection.header.stamp.sec = -1
    entry.detection.detection.header.stamp.nanosec = nanosec
    image = entry.evidence.image[0]
    image.header = deepcopy(entry.detection.detection.header)
    image.crop.header = deepcopy(image.header)
    sanity_check_detection2d_with_evidence(entry)
    detections = Detection2DListWithEvidence(header=deepcopy(entry.detection.detection.header), detections=[entry])
    sanity_check_detection2d_list_with_evidence(detections)
    sanity_check_detection2d_list(to_detection2d_list(detections))


@pytest.mark.parametrize('nanosec', [1_000_000_000, 2**32 - 1])
def test_unnormalized_nanoseconds_are_rejected_across_estimates_and_evidence(nanosec):
    from perception_msgs.msg import Evidence, HEXASTATIC
    entry = image_detection()
    entry.detection.detection.header.stamp.nanosec = nanosec
    with pytest.raises(ValueError):
        sanity_check_detection2d(entry.detection)
    image = entry.evidence.image[0]
    image.header.stamp.nanosec = nanosec
    image.crop.header = deepcopy(image.header)
    with pytest.raises(ValueError):
        sanity_check_image_evidence(image)
    for list_type, validate in ((Detection2DList, sanity_check_detection2d_list),
                                (Detection2DListWithEvidence, sanity_check_detection2d_list_with_evidence)):
        with pytest.raises(ValueError):
            validate(list_type(header=deepcopy(entry.detection.detection.header)))
    cloud = PointCloud2()
    cloud.header.frame_id = 'lidar'
    cloud.header.stamp.nanosec = nanosec
    with pytest.raises(ValueError):
        sanity_check_evidence(Evidence(point_cloud=[cloud]))
    localized = Object()
    initialize_state(localized, HEXASTATIC.MODEL_ID)
    localized.state.header.frame_id = 'map'
    localized.state.header.stamp.nanosec = nanosec
    with pytest.raises(ValueError):
        localize_detection(image_detection().detection, localized)


@pytest.mark.parametrize('change', [
    lambda e: setattr(e.detection, 'existence_probability', math.nan),
    lambda e: setattr(e.detection, 'existence_probability', 1.1),
    lambda e: setattr(e.detection.detection.bbox, 'size_x', 0.0),
    lambda e: setattr(e.detection.detection.bbox.center, 'theta', math.inf),
    lambda e: setattr(e.evidence.image[0].header.stamp, 'sec', 8),
    lambda e: setattr(e.evidence.image[0].roi, 'x_offset', 2**32 - 1),
    lambda e: setattr(e.evidence.image[0].roi, 'do_rectify', True),
    lambda e: setattr(e.evidence.image[0].crop, 'step', 29),
    lambda e: setattr(e.evidence.image[0].crop, 'data', bytes()),
    lambda e: setattr(e.evidence.image[0].crop, 'encoding', 'invalid'),
    lambda e: setattr(e.evidence, 'point_cloud', [PointCloud2()]),
])
def test_invalid_detection_or_evidence(change):
    entry = image_detection()
    change(entry)
    with pytest.raises((ValueError, RuntimeError)):
        sanity_check_detection2d_with_evidence(entry)


def test_box_only_detection_before_classification_or_tracking():
    entry = image_detection()
    entry.evidence.image = []
    entry.detection.existence_probability = -1.0
    entry.detection.quality = DetectionQuality()
    sanity_check_detection2d_with_evidence(entry)
    assert not entry.detection.detection.id
    assert not entry.detection.detection.results


@pytest.mark.parametrize('metric,value', [('', 0.5), ('mask_iou', -1.0), ('mask_iou', math.nan),
                                          ('box_iou_2d', 1.1)])
def test_quality_requires_metric_and_valid_value(metric, value):
    with pytest.raises(ValueError):
        sanity_check_detection_quality(DetectionQuality(metric=metric, value=value))


def test_cloud_evidence_on_image_detection():
    entry = image_detection()
    cloud = point_cloud()
    entry.evidence.point_cloud = [cloud]
    sanity_check_detection2d_with_evidence(entry)
    cloud.fields[0].offset = 1
    with pytest.raises(ValueError):
        sanity_check_evidence(entry.evidence)


def test_standard_conversion_preserves_declared_class_scores():
    entry = image_detection()
    entry.detection.detection.id = 'sign-1'
    names = ['TRAFFIC_SIGN_STOP', 'TRAFFIC_SIGN_GIVE_WAY', 'TRAFFIC_LIGHT_RED']
    entry.detection.detection.results = [ObjectHypothesisWithPose() for _ in names]
    for name, result in zip(names, entry.detection.detection.results):
        result.hypothesis.class_id = name
        result.hypothesis.score = 1.0 / len(names)
    detections = Detection2DListWithEvidence(header=deepcopy(entry.detection.detection.header), detections=[entry])
    sanity_check_detection2d_list_with_evidence(detections)
    plain = to_detection2d_array(detections)
    assert plain.detections[0] == entry.detection.detection
    plain.detections[0].id = 'changed'
    assert entry.detection.detection.id == 'sign-1'
    detections.header.stamp.sec = 8
    with pytest.raises(ValueError):
        sanity_check_detection2d_list_with_evidence(detections)


def test_plain_object_conversion_keeps_full_object_and_copies():
    entry = ObjectWithEvidence()
    entry.object.id = 2**40 + 1
    entry.object.state_history = [ObjectState()]
    entry.object.state_predictions = [ObjectStatePrediction()]
    objects = ObjectListWithEvidence(objects=[entry])
    objects.header.frame_id = 'map'
    plain = to_object_list(objects)
    assert plain.header == objects.header
    assert plain.objects[0] == entry.object
    plain.objects[0].id = 0
    assert entry.object.id == 2**40 + 1


def test_serialization_preserves_evidence_and_independent_scores():
    entry = image_detection()
    hypothesis = ObjectHypothesisWithPose()
    hypothesis.hypothesis.class_id = 'TRAFFIC_SIGN'
    hypothesis.hypothesis.score = 0.75
    entry.detection.detection.results = [hypothesis]
    restored = deserialize_message(serialize_message(entry), Detection2DWithEvidence)
    assert restored == entry
    assert restored.detection.existence_probability == 0.9
    assert restored.detection.detection.results[0].hypothesis.score == 0.75
    assert restored.detection.quality.value == 0.6


@pytest.mark.parametrize('encoding,size', [
    ('mono8', 1), ('mono16', 2), ('rgb8', 3), ('bgr8', 3), ('rgba8', 4), ('bgra8', 4),
    ('rgb16', 6), ('bgr16', 6), ('rgba16', 8), ('bgra16', 8), ('yuv422', 2), ('yuv422_yuy2', 2),
    ('uyvy', 2), ('yuyv', 2), ('bayer_rggb8', 1), ('bayer_bggr16', 2),
    ('8UC1', 1), ('16SC3', 6), ('32FC2', 8), ('64FC1', 8),
])
def test_packed_encodings_with_row_padding(encoding, size):
    entry = image_detection()
    pixels = entry.evidence.image[0].crop
    pixels.encoding = encoding
    pixels.step = pixels.width * size + 8
    pixels.data = bytes(pixels.step * pixels.height)
    sanity_check_detection2d_with_evidence(entry)


@pytest.mark.parametrize('encoding', ['8UC0', '8UC', '8UC-1', '32FC0', 'nv21', 'nv24', 'unknown'])
def test_invalid_or_planar_encoding(encoding):
    entry = image_detection()
    entry.evidence.image[0].crop.encoding = encoding
    with pytest.raises(ValueError):
        sanity_check_detection2d_with_evidence(entry)


def test_binary_mask_padding_is_not_part_of_the_mask():
    entry = image_detection()
    mask = entry.evidence.image[0].mask
    mask.header = deepcopy(entry.detection.detection.header)
    mask.width, mask.height, mask.step, mask.encoding = 1, 2, 3, 'mono8'
    mask.data = bytes([0, 7, 9, 255, 7, 9])
    sanity_check_detection2d_with_evidence(entry)
    mask.data[3] = 127
    with pytest.raises(ValueError):
        sanity_check_detection2d_with_evidence(entry)


@pytest.mark.parametrize('value', [0.0, 1.0, -1.0])
def test_existence_boundaries(value):
    entry = image_detection()
    entry.detection.existence_probability = value
    sanity_check_detection2d_with_evidence(entry)


def test_metric_wrapper_scores_and_optional_evidence():
    from perception_msgs.msg import ObjectClassification
    from perception_msgs_utils import sanity_check_object_with_evidence
    entry = ObjectWithEvidence()
    entry.object.existence_probability = 1.0
    entry.object.state.classifications = [ObjectClassification(type=4, probability=0.7)]
    sanity_check_object_with_evidence(entry)
    entry.object.state.classifications[0].probability = math.inf
    with pytest.raises(ValueError):
        sanity_check_object_with_evidence(entry)
    entry.object.state.classifications = []
    entry.object.existence_probability = -1.0
    with pytest.raises(ValueError):
        sanity_check_object_with_evidence(entry)


def test_empty_lists_convert_without_inventing_entries():
    assert not to_object_list(ObjectListWithEvidence()).objects
    assert not to_detection2d_array(Detection2DListWithEvidence()).detections


def test_plain_detections_retain_scores_without_evidence_and_copy_independently():
    entry = image_detection()
    source = Detection2DListWithEvidence(header=deepcopy(entry.detection.detection.header), detections=[entry])
    plain = to_detection2d_list(source)
    sanity_check_detection2d_list(plain)
    assert plain.header == source.header
    assert plain.detections == [entry.detection]
    assert plain.detections[0].existence_probability == 0.9
    assert plain.detections[0].quality.value == 0.6
    assert deserialize_message(serialize_message(plain), Detection2DList) == plain
    assert to_detection2d_array(plain) == to_detection2d_array(source)
    plain.detections[0].quality.value = 0.2
    plain.detections[0].detection.header.stamp.sec += 1
    assert entry.detection.quality.value == 0.6
    assert entry.detection.detection.header.stamp.sec == 7
    with pytest.raises(ValueError):
        sanity_check_detection2d_list(plain)


@pytest.mark.parametrize('wrapped', [False, True])
def test_plain_and_enriched_detection_validation_agree(wrapped):
    entry = image_detection()
    entry.detection.quality.value = math.nan
    validate = sanity_check_detection2d_with_evidence if wrapped else sanity_check_detection2d
    with pytest.raises(ValueError):
        validate(entry if wrapped else entry.detection)


def test_evidence_validation_does_not_depend_on_the_current_estimate():
    entry = image_detection()
    entry.detection.detection.bbox.size_x = -1.0
    sanity_check_image_evidence(entry.evidence.image[0])
    sanity_check_evidence(entry.evidence)
    with pytest.raises(ValueError):
        sanity_check_detection2d_with_evidence(entry)
    entry.evidence.image[0].mask.width = 1  # dimensions without data are invalid
    with pytest.raises(ValueError):
        sanity_check_image_evidence(entry.evidence.image[0])


@pytest.mark.parametrize('wrapped', [False, True])
def test_metric_list_validation_keeps_independent_state_times(wrapped):
    first = Object(existence_probability=0.8)
    second = Object(existence_probability=0.9)
    first.state.header.stamp.sec, second.state.header.stamp.sec = 7, 9
    plain = ObjectList(objects=[first, second])
    enriched = ObjectListWithEvidence(objects=[ObjectWithEvidence(object=o) for o in plain.objects])
    validate = sanity_check_object_list_with_evidence if wrapped else sanity_check_object_list
    validate(enriched if wrapped else plain)
    second.existence_probability = -1.0
    with pytest.raises(ValueError):
        validate(enriched if wrapped else plain)


def test_plain_localization_matches_enriched_localization_and_does_not_mutate():
    from perception_msgs.msg import HEXASTATIC
    entry = image_detection()
    obj = Object(id=42)
    initialize_state(obj, HEXASTATIC.MODEL_ID)
    obj.state.header.frame_id = 'map'
    original = deepcopy(entry.detection)
    plain = localize_detection(entry.detection, obj)
    sanity_check_object(plain)
    assert plain == localize_detection(entry, obj).object
    assert obj.existence_probability == 0.0
    assert entry.detection == original


def test_empty_plain_lists_preserve_headers_and_optional_existence():
    enriched = Detection2DListWithEvidence()
    enriched.header.frame_id = 'camera'
    plain = to_detection2d_list(enriched)
    sanity_check_detection2d_list(plain)
    assert plain.header == enriched.header and not plain.detections
    assert not to_detection2d_array(plain).detections
    sanity_check_object_list(ObjectList())
    sanity_check_object_list_with_evidence(ObjectListWithEvidence())
    plain.header.frame_id = ''
    with pytest.raises(ValueError):
        sanity_check_detection2d_list(plain)
    entry = image_detection().detection
    entry.existence_probability = -1.0
    sanity_check_detection2d(entry)


def test_composed_detection_defaults_and_checked_construction():
    from perception_msgs.msg import Detection2D
    from vision_msgs.msg import Detection2D as VisionDetection2D
    # Older generators always check fields; newer ones expose a switch.
    checked = {'check_fields': True} if '_check_fields' in Detection2D.__slots__ else {}
    entry = Detection2D(**checked)
    assert isinstance(entry.detection, VisionDetection2D)
    assert entry.existence_probability == -1.0
    assert entry.quality.value == -1.0
    entry.detection.id = 'native-default'
    assert deserialize_message(serialize_message(entry), Detection2D) == entry
    explicit = Detection2D(detection=VisionDetection2D(id='explicit'),
                           existence_probability=0.8, **checked)
    assert explicit.detection.id == 'explicit' and explicit.existence_probability == 0.8
    with pytest.raises(AssertionError):
        Detection2D(detection=Object(), **checked)


@pytest.mark.parametrize('model_name', ['HEXASTATIC', 'HEXAMOTION', 'ISCACTR'])
def test_localization_uses_existing_state_checks(model_name):
    from perception_msgs import msg
    from perception_msgs_utils import set_x
    from perception_msgs_utils.checks import (
        InvalidStateSizeError, InvalidDiscreteStateSizeError, InvalidStateCovarianceSizeError,
    )
    model = getattr(msg, model_name)
    obj = Object()
    initialize_state(obj, model.MODEL_ID)
    obj.state.header.frame_id = 'map'
    source = image_detection().detection
    localize_detection(source, obj)
    original = deepcopy(obj)
    obj.state.continuous_state.pop()
    with pytest.raises(InvalidStateSizeError):
        localize_detection(source, obj)
    obj = deepcopy(original)
    obj.state.discrete_state.append(0)
    with pytest.raises(InvalidDiscreteStateSizeError):
        localize_detection(source, obj)
    obj = deepcopy(original)
    obj.state.continuous_state_covariance = [1.0]
    with pytest.raises(InvalidStateCovarianceSizeError):
        localize_detection(source, obj)
    obj = deepcopy(original)
    obj.state.continuous_state_covariance = [1.0] * model.CONTINUOUS_STATE_SIZE**2
    localize_detection(source, obj)
    set_x(obj, math.nan)
    with pytest.raises(ValueError):
        localize_detection(source, obj)
