# Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
# SPDX-License-Identifier: MIT

from copy import deepcopy
import math
import os
import subprocess
import pytest
from perception_msgs.msg import ObjectClassification, Object, ObjectState, HEXASTATIC
from vision_msgs.msg import ObjectHypothesis, ObjectHypothesisWithPose
from perception_msgs_utils import (
    class_name, class_id, traffic_sign_class, traffic_light_class,
    traffic_light_color, refine_classification, localize_detection, initialize_state,
    sanity_check_object_with_evidence, get_x, get_width, set_width, has_vel_lon,
    to_object_list, to_object_classifications,
    is_traffic_light_class, is_traffic_sign_class,
)
from test_evidence_access import image_detection


def test_class_names_match_the_message_in_both_languages():
    names = {name: getattr(ObjectClassification, name) for name in dir(ObjectClassification)
             if name.isupper() and isinstance(getattr(ObjectClassification, name), int)}
    for name, code in names.items():
        assert class_id(name) == code
        assert class_id(class_name(code)) == code
    assert class_name(ObjectClassification.MOTORBIKE) == 'MOTORCYCLE'
    assert class_name(ObjectClassification.TRUCK) == 'UTILITY'
    binary = os.environ['EVIDENCE_TEST_PUBLISHER']
    output = subprocess.check_output([binary, '--class-names'], text=True, timeout=10)
    actual = {int(code): name for code, name in (line.split('\t') for line in output.splitlines())}
    assert actual == {code: class_name(code) for code in range(256)}
    inputs = list(names) + ['', '169', 'traffic_sign_stop', 'country:v2/sign/custom', '例:v1/sign/new']
    output = subprocess.check_output([binary, '--numeric-class-ids', *inputs], text=True, timeout=10)
    assert [int(line.split('\t')[1]) for line in output.splitlines()] == [names.get(name, -1) for name in inputs]


def test_constant_names_are_the_only_builtin_string_ids():
    assert class_name(169) == 'TRAFFIC_SIGN_SPEED_LIMIT_100_KMH'
    assert class_id('TRAFFIC_SIGN_SPEED_LIMIT_100_KMH') == 169


def test_class_groups_match_in_both_languages():
    output = subprocess.check_output([os.environ['EVIDENCE_TEST_PUBLISHER'], '--class-groups'],
                                     text=True, timeout=10)
    actual = [tuple(map(int, line.split())) for line in output.splitlines()]
    expected = [(code, int(is_traffic_light_class(code)), int(is_traffic_sign_class(code)),
                 traffic_light_color(code)) for code in range(256)]
    assert actual == expected


def test_python_lookup_accepts_new_constants_without_a_second_registry(monkeypatch):
    import importlib
    from perception_msgs_utils import class_taxonomy
    try:
        with monkeypatch.context() as patch:
            patch.setattr(ObjectClassification, 'OLD_SIGN_NAME', 194, raising=False)
            patch.setattr(ObjectClassification, 'TRAFFIC_SIGN_NEW', 194, raising=False)
            patch.setattr(ObjectClassification, 'TRAFFIC_LIGHT_GREEN_NEW', 249, raising=False)
            patch.setattr(ObjectClassification, 'TRAFFIC_LIGHT_OFF_NEW', 250, raising=False)
            importlib.reload(class_taxonomy)
            assert class_taxonomy.class_id('OLD_SIGN_NAME') == 194
            assert class_taxonomy.class_name(194) == 'TRAFFIC_SIGN_NEW'
            assert class_taxonomy.traffic_sign_class(44) == 194
            assert class_taxonomy.is_traffic_light_class(249)
            assert class_taxonomy.traffic_light_color(249) == 4
            assert class_taxonomy.traffic_light_color(250) == 255
    finally:
        importlib.reload(class_taxonomy)


def test_all_sign_and_light_class_ids_and_sign_subtype_mapping():
    for code in list(range(101, 141)) + list(range(150, 194)):
        assert class_name(code)
        assert class_id(class_name(code)) == code
    for subtype in range(44):
        assert traffic_sign_class(subtype) == 150 + subtype
    assert class_name(169) == 'TRAFFIC_SIGN_SPEED_LIMIT_100_KMH'
    assert class_id('other-country:v2/traffic_sign/new_sign') is None
    assert class_name(255) == ''
    with pytest.raises(ValueError):
        traffic_sign_class(44)


def test_light_configurations_are_not_reduced_to_a_driving_decision():
    assert traffic_light_class('red,yellow') == ObjectClassification.TRAFFIC_LIGHT_RED_YELLOW
    assert traffic_light_class('left,red') == ObjectClassification.TRAFFIC_LIGHT
    assert traffic_light_color(ObjectClassification.TRAFFIC_LIGHT_GREEN_BICYCLE) == 4
    assert traffic_light_color(ObjectClassification.TRAFFIC_LIGHT_OFF) == 255


@pytest.mark.parametrize('conditional', [-0.1, 1.1, math.nan, math.inf])
def test_invalid_conditional_probabilities(conditional):
    with pytest.raises(ValueError):
        refine_classification(ObjectHypothesis(class_id='TRAFFIC_SIGN', score=0.9),
                              'TRAFFIC_SIGN_STOP', conditional)


@pytest.mark.parametrize('parent_score', [-0.1, 1.1, math.nan, math.inf])
def test_invalid_parent_probabilities(parent_score):
    with pytest.raises(ValueError):
        refine_classification(ObjectHypothesis(class_id='TRAFFIC_SIGN', score=parent_score),
                              'TRAFFIC_SIGN_STOP', 0.8)


@pytest.mark.parametrize('parent_id,child_id', [('', 'TRAFFIC_SIGN_STOP'), ('TRAFFIC_SIGN', ''),
                                               ('TRAFFIC_SIGN', 'TRAFFIC_SIGN')])
def test_refinement_rejects_missing_or_unchanged_class_ids(parent_id, child_id):
    with pytest.raises(ValueError):
        refine_classification(ObjectHypothesis(class_id=parent_id, score=0.9), child_id, 0.8)


@pytest.mark.parametrize('parent_score,conditional', [(0.0, 0.8), (0.9, 0.0), (1.0, 1.0), (0.9, 0.8)])
def test_refinement_supports_declared_names_and_score_boundaries(parent_score, conditional):
    result = refine_classification(ObjectHypothesis(class_id='TRAFFIC_SIGN', score=parent_score),
                                   'TRAFFIC_SIGN_STOP', conditional)
    assert result.class_id == 'TRAFFIC_SIGN_STOP'
    assert result.score == pytest.approx(parent_score * conditional)


def test_refinement_localization_and_numeric_classifications():
    detection = image_detection()
    parent = ObjectHypothesis(class_id='TRAFFIC_SIGN', score=0.9)
    child = refine_classification(parent, 'TRAFFIC_SIGN_SPEED_LIMIT_100_KMH', 0.8)
    alternative = ObjectHypothesis(class_id='TRAFFIC_SIGN_SPEED_LIMIT_120_KMH', score=0.1)
    detection.detection.detection.results = [ObjectHypothesisWithPose(hypothesis=child),
                                    ObjectHypothesisWithPose(hypothesis=alternative)]
    detection.detection.detection.id = 'camera/sign-7'
    localized = Object(id=42)
    initialize_state(localized, HEXASTATIC.MODEL_ID)
    localized.state.header.frame_id = 'base_link'
    localized.state.header.stamp.sec = 9  # the retained image was acquired at t=7
    set_width(localized, 0.6)
    original = deepcopy(detection)
    result = localize_detection(detection, localized)
    assert to_object_classifications(detection.detection.detection) == result.object.state.classifications
    sanity_check_object_with_evidence(result)
    assert result.object.id == 42
    assert result.object.state.classifications == [ObjectClassification(type=169, probability=child.score),
                                                   ObjectClassification(type=170, probability=alternative.score)]
    assert child.score == pytest.approx(0.72)
    assert result.object.existence_probability == 0.9
    assert not has_vel_lon(HEXASTATIC.MODEL_ID)
    assert get_width(result.object) == pytest.approx(0.6)
    assert detection == original


def test_localization_rejects_missing_metric_geometry_and_unknown_presence():
    detection = image_detection()
    with pytest.raises(ValueError):
        localize_detection(detection, Object())
    obj = Object()
    initialize_state(obj, HEXASTATIC.MODEL_ID)
    obj.state.header.frame_id = 'map'
    detection.detection.existence_probability = -1.0
    with pytest.raises(ValueError):
        localize_detection(detection, obj)


def test_metric_evidence_acquisition_is_self_contained():
    detection = image_detection()
    obj = Object()
    initialize_state(obj, HEXASTATIC.MODEL_ID)
    obj.state.header.frame_id = 'map'
    obj.state.header.stamp.sec = 9
    result = localize_detection(detection, obj)
    image = result.evidence.image[0]
    assert image.header == detection.evidence.image[0].header
    assert image.header.stamp.sec == 7
    image.header.stamp.sec = 8
    image.crop.header = deepcopy(image.header)
    sanity_check_object_with_evidence(result)
    result.object.state.header.frame_id = 'odom'
    result.object.state.header.stamp.sec = 12
    sanity_check_object_with_evidence(result)
    image.crop.header.stamp.sec = 10
    with pytest.raises(ValueError):
        sanity_check_object_with_evidence(result)


def test_plain_list_copies_numeric_classes_without_renormalizing():
    from perception_msgs.msg import ObjectListWithEvidence, ObjectWithEvidence
    entry = ObjectWithEvidence()
    entry.object.state.classifications = [ObjectClassification(type=151, probability=0.7),
                                         ObjectClassification(type=152, probability=0.2)]
    converted = to_object_list(ObjectListWithEvidence(objects=[entry]))
    assert converted.objects[0].state.classifications == entry.object.state.classifications
    converted.objects[0].state.classifications[0].probability = 0.1
    assert entry.object.state.classifications[0].probability == 0.7


def test_2d_tracking_keeps_evidence_in_its_acquisition_frame():
    from perception_msgs_utils import sanity_check_detection2d_with_evidence, to_detection2d_array
    from perception_msgs.msg import Detection2DListWithEvidence
    entry = image_detection()
    original_evidence = deepcopy(entry.evidence)
    entry.detection.detection.header.stamp.sec += 2
    entry.detection.detection.bbox.center.position.x += 5.0
    entry.detection.detection.id = 'track-7'
    sanity_check_detection2d_with_evidence(entry)
    assert entry.evidence == original_evidence
    obj = Object(id=123)
    initialize_state(obj, HEXASTATIC.MODEL_ID)
    obj.state.header.frame_id = 'map'
    localized = localize_detection(entry, obj)
    assert localized.evidence == original_evidence
    plain = to_detection2d_array(Detection2DListWithEvidence(header=entry.detection.detection.header, detections=[entry]))
    assert plain.detections[0] == entry.detection.detection
    entry.evidence.image[0].crop.header.stamp.sec += 1
    with pytest.raises(ValueError):
        sanity_check_detection2d_with_evidence(entry)


def test_class_conversion_is_atomic_and_supports_empty_classifications():
    from perception_msgs.msg import ObjectWithEvidence, ObjectListWithEvidence
    entry = ObjectWithEvidence()
    hypotheses = [ObjectHypothesis(class_id='TRAFFIC_SIGN_STOP', score=0.7)]
    entry.object.state.classifications = to_object_classifications(iter(hypotheses))
    assert entry.object.state.classifications[0].type == 151
    original = deepcopy(entry)
    with pytest.raises(ValueError):
        entry.object.state.classifications = to_object_classifications([
            hypotheses[0], ObjectHypothesis(class_id='CAR', score=math.nan)])
    assert entry == original
    entry.object.state.classifications = to_object_classifications([])
    assert not to_object_list(ObjectListWithEvidence(objects=[entry])).objects[0].state.classifications


def test_generic_localization_does_not_assign_a_sign_to_the_legacy_light_model():
    obj = Object()
    obj.state.model_id = 20  # retired; never infer its category-specific state
    obj.state.header.frame_id = 'map'
    with pytest.raises(ValueError):
        localize_detection(image_detection(), obj)


def test_retired_model_has_no_generated_type_or_access_helpers():
    import perception_msgs.msg as messages
    import perception_msgs_utils as access
    from perception_msgs_utils.utils import UnknownModelError
    assert not hasattr(messages, 'TRAFFICLIGHT')
    for name in ('get_state', 'get_type', 'set_state', 'set_type', 'index_state', 'index_type',
                 'has_state', 'has_type', 'TRAFFICLIGHT_MODEL_ID'):
        assert not hasattr(access, name)
    with pytest.raises(UnknownModelError):
        access.get_continuous_state_size(20)
    assert not access.has_x(20)


@pytest.mark.parametrize('name', ['', '169', 'traffic_sign_stop', 'NEW_CLASS', 'country:v2/sign/custom', '例:v1/sign/new'])
def test_undeclared_names_are_rejected_at_each_classification_boundary(name):
    from perception_msgs.msg import Detection2DListWithEvidence
    from perception_msgs_utils import sanity_check_detection2d_with_evidence, to_detection2d_array
    hypothesis = ObjectHypothesis(class_id=name, score=0.7)
    with pytest.raises(ValueError):
        to_object_classifications([hypothesis])
    with pytest.raises(ValueError):
        refine_classification(ObjectHypothesis(class_id='TRAFFIC_SIGN', score=0.9), name, 0.8)
    with pytest.raises(ValueError):
        refine_classification(hypothesis, 'TRAFFIC_SIGN_STOP', 0.8)
    entry = image_detection()
    entry.detection.detection.results = [ObjectHypothesisWithPose(hypothesis=hypothesis)]
    with pytest.raises(ValueError):
        sanity_check_detection2d_with_evidence(entry)
    with pytest.raises(ValueError):
        to_detection2d_array(Detection2DListWithEvidence(header=entry.detection.detection.header, detections=[entry]))
    obj = Object(id=123)
    initialize_state(obj, HEXASTATIC.MODEL_ID)
    obj.state.header.frame_id = 'map'
    with pytest.raises(ValueError):
        localize_detection(entry, obj)


@pytest.mark.parametrize('where', ['current', 'history', 'prediction'])
@pytest.mark.parametrize('code', [14, 99, 141, 149, 194, 255])
def test_undeclared_numeric_codes_are_rejected_in_metric_states(where, code):
    from perception_msgs.msg import ObjectWithEvidence, ObjectListWithEvidence, ObjectStatePrediction
    entry = ObjectWithEvidence()
    state = ObjectState(classifications=[ObjectClassification(type=code, probability=0.5)])
    if where == 'current':
        entry.object.state = state
    elif where == 'history':
        entry.object.state_history = [state]
    else:
        entry.object.state_predictions = [ObjectStatePrediction(states=[state])]
    with pytest.raises(ValueError):
        sanity_check_object_with_evidence(entry)
    with pytest.raises(ValueError):
        to_object_list(ObjectListWithEvidence(objects=[entry]))


def test_refinement_rejects_aliases_of_the_same_class():
    with pytest.raises(ValueError):
        refine_classification(ObjectHypothesis(class_id='MOTORCYCLE', score=0.9), 'MOTORBIKE', 0.8)


@pytest.mark.parametrize('code', [ObjectClassification.TRAFFIC_LIGHT_RED,
                                 ObjectClassification.TRAFFIC_SIGN_SPEED_LIMIT_100_KMH])
def test_direct_3d_light_and_sign_need_no_2d_source(code):
    from perception_msgs.msg import ObjectWithEvidence, ObjectListWithEvidence
    from rclpy.serialization import serialize_message, deserialize_message
    entry = ObjectWithEvidence(object=Object(id=42, existence_probability=0.9))
    initialize_state(entry.object, HEXASTATIC.MODEL_ID)
    entry.object.state.header.frame_id = 'map'
    entry.object.state.continuous_state = [1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.2, 0.6, 0.8]
    entry.object.state.classifications = [ObjectClassification(type=code, probability=0.8)]
    sanity_check_object_with_evidence(entry)
    assert not entry.evidence.image and not entry.evidence.point_cloud
    assert deserialize_message(serialize_message(entry), ObjectWithEvidence) == entry
    assert to_object_list(ObjectListWithEvidence(objects=[entry])).objects == [entry.object]


def test_localization_preserves_independent_point_cloud_acquisition():
    import struct
    from sensor_msgs.msg import PointCloud2, PointField
    from rclpy.serialization import serialize_message, deserialize_message
    from perception_msgs.msg import ObjectWithEvidence
    entry = image_detection()
    entry.evidence.image = []
    cloud = PointCloud2(width=1, height=1, point_step=4, row_step=4,
                        fields=[PointField(name='x', datatype=PointField.FLOAT32, count=1)],
                        data=struct.pack('<f', 1.25))
    cloud.header.frame_id = 'lidar'
    cloud.header.stamp.sec = 6
    entry.evidence.point_cloud = [cloud]
    obj = Object(id=42, existence_probability=0.9)
    initialize_state(obj, HEXASTATIC.MODEL_ID)
    obj.state.header.frame_id = 'map'
    obj.state.header.stamp.sec = 9
    result = localize_detection(entry, obj)
    sanity_check_object_with_evidence(result)
    assert result.evidence.point_cloud == [cloud]
    assert deserialize_message(serialize_message(result), ObjectWithEvidence) == result
    entry.evidence.point_cloud[0].data[0] ^= 1
    assert result.evidence.point_cloud[0] != entry.evidence.point_cloud[0]
