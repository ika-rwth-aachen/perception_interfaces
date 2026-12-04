# Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
# SPDX-License-Identifier: MIT

"""Tests for dimensions, source geometry and payload layout of object observations."""

import copy
import math

import pytest
from perception_msgs.msg import (
    BOX2D,
    HEXAMOTION,
    ImageObservation,
    ObjectClassification,
    ObjectWithObservation,
)
from sensor_msgs.msg import PointCloud2
from perception_msgs_utils import (
    best_class,
    initialize_state,
    sanity_check_object_observation,
    traffic_light_class,
    traffic_light_color,
)


def image_object():
    entry = ObjectWithObservation()
    entry.object.id = 2**40 + 7
    entry.object.existence_probability = 0.75
    initialize_state(entry.object, BOX2D.MODEL_ID)
    state = entry.object.state
    state.header.frame_id = "camera_optical"
    state.header.stamp.sec = 5
    state.sensor_id = [11]
    state.continuous_state = [320.0, 200.0, 60.0, 180.0, 0.0]
    state.discrete_state = [640, 480]
    entry.observation.image = [ImageObservation()]
    roi = entry.observation.image[0].roi
    roi.x_offset, roi.y_offset, roi.width, roi.height = 290, 110, 60, 180
    pixels = entry.observation.image[0].crop
    pixels.header = copy.deepcopy(state.header)
    pixels.width, pixels.height, pixels.step, pixels.encoding = 30, 90, 90, "bgr8"
    pixels.data = bytes([7]) * 8100
    return entry


def test_resized_payload_preserves_original_pixel_geometry():
    entry = image_object()
    sanity_check_object_observation(entry)
    roi = entry.observation.image[0].roi
    assert (roi.width, roi.height) == (60, 180)
    assert entry.observation.image[0].crop.width == 30
    assert entry.object.id > 2**32


@pytest.mark.parametrize(
    "change",
    [
        lambda e: setattr(e.object, "existence_probability", math.nan),
        lambda e: setattr(e.object.state, "model_id", HEXAMOTION.MODEL_ID),
        lambda e: setattr(e.object.state, "sensor_id", [11, 12]),
        lambda e: setattr(e.observation.image[0].roi, "x_offset", 1000),
        lambda e: setattr(e.observation.image[0].roi, "width", 0),
        lambda e: setattr(e.observation.image[0].roi, "do_rectify", True),
        lambda e: e.object.state.discrete_state.__setitem__(0, 0),
        lambda e: e.object.state.continuous_state.__setitem__(2, math.nan),
        lambda e: setattr(e.observation.image[0].crop, "step", 89),
        lambda e: setattr(e.observation.image[0].crop.header, "frame_id", "other_camera"),
        lambda e: setattr(e.observation, "point_cloud", [PointCloud2()]),
        lambda e: setattr(e.observation, "image", []),
    ],
)
def test_rejects_invalid_observation(change):
    entry = image_object()
    change(entry)
    with pytest.raises(ValueError):
        sanity_check_object_observation(entry)


def test_cloud_requires_metric_state_and_valid_fields():
    entry = image_object()
    entry.observation.image = []
    entry.observation.point_cloud = [PointCloud2()]
    points = entry.observation.point_cloud[0]
    points.header = copy.deepcopy(entry.object.state.header)
    with pytest.raises(ValueError):
        sanity_check_object_observation(entry)
    initialize_state(entry.object, HEXAMOTION.MODEL_ID, math.nan)
    sanity_check_object_observation(entry)
    points.width, points.height, points.point_step, points.row_step = 1, 1, 12, 12
    points.data = bytes(11)
    with pytest.raises(ValueError):
        sanity_check_object_observation(entry)


def test_taxonomy_maps_compound_labels_to_the_red_circle():
    assert traffic_light_class("green") == ObjectClassification.TRAFFIC_LIGHT_GREEN
    assert traffic_light_class("left,red") == ObjectClassification.TRAFFIC_LIGHT_RED
    assert traffic_light_class("red,right,straight") == ObjectClassification.TRAFFIC_LIGHT_RED
    assert traffic_light_class("unknown") == ObjectClassification.TRAFFIC_LIGHT
    assert traffic_light_class("unknown") != traffic_light_class("off")


def test_taxonomy_color_groups_cover_pictograms_and_flashing_lights():
    c = ObjectClassification
    assert traffic_light_color(c.TRAFFIC_LIGHT_RED_STRAIGHT_RIGHT) == traffic_light_color(c.TRAFFIC_LIGHT_RED) == 1
    assert traffic_light_color(c.TRAFFIC_LIGHT_RED_FLASHING) == 1
    assert traffic_light_color(c.TRAFFIC_LIGHT_RED_YELLOW_BICYCLE) == 2
    assert traffic_light_color(c.TRAFFIC_LIGHT_YELLOW_FLASHING) == traffic_light_color(c.TRAFFIC_LIGHT_YELLOW_OTHER) == 3
    assert traffic_light_color(c.TRAFFIC_LIGHT_GREEN_PEDESTRIAN_BICYCLE) == 4
    assert traffic_light_color(c.TRAFFIC_LIGHT_OFF) == 255
    assert traffic_light_color(c.TRAFFIC_LIGHT) == traffic_light_color(c.TRAFFIC_SIGN) == 0


def test_semantic_classes_are_independent_of_geometry_models():
    entry = image_object()
    assert best_class(entry.object.state) == ObjectClassification.UNCLASSIFIED
    classification = ObjectClassification(type=ObjectClassification.TRAFFIC_LIGHT_GREEN, probability=0.9)
    entry.object.state.classifications = [classification]
    sanity_check_object_observation(entry)
    assert best_class(entry.object.state) == ObjectClassification.TRAFFIC_LIGHT_GREEN
