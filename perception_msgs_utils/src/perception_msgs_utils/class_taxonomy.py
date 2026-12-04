# Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
# SPDX-License-Identifier: MIT

"""
Traffic-light and traffic-sign classifications.

This module provides labels and groups of ObjectClassification types.
"""

from perception_msgs.msg import ObjectClassification

LABELS = {
    ObjectClassification.TRAFFIC_LIGHT: "traffic_light",
    ObjectClassification.TRAFFIC_LIGHT_OFF: "traffic_light_off",
    ObjectClassification.TRAFFIC_LIGHT_RED_FLASHING: "traffic_light_red_flashing",
    ObjectClassification.TRAFFIC_LIGHT_YELLOW_FLASHING: "traffic_light_yellow_flashing",
    ObjectClassification.TRAFFIC_LIGHT_RED: "traffic_light_red",
    ObjectClassification.TRAFFIC_LIGHT_RED_STRAIGHT: "traffic_light_red_straight",
    ObjectClassification.TRAFFIC_LIGHT_RED_LEFT: "traffic_light_red_left",
    ObjectClassification.TRAFFIC_LIGHT_RED_RIGHT: "traffic_light_red_right",
    ObjectClassification.TRAFFIC_LIGHT_RED_STRAIGHT_LEFT: "traffic_light_red_straight_left",
    ObjectClassification.TRAFFIC_LIGHT_RED_STRAIGHT_RIGHT: "traffic_light_red_straight_right",
    ObjectClassification.TRAFFIC_LIGHT_RED_PEDESTRIAN: "traffic_light_red_pedestrian",
    ObjectClassification.TRAFFIC_LIGHT_RED_BICYCLE: "traffic_light_red_bicycle",
    ObjectClassification.TRAFFIC_LIGHT_RED_PEDESTRIAN_BICYCLE: "traffic_light_red_pedestrian_bicycle",
    ObjectClassification.TRAFFIC_LIGHT_RED_OTHER: "traffic_light_red_other",
    ObjectClassification.TRAFFIC_LIGHT_RED_YELLOW: "traffic_light_red_yellow",
    ObjectClassification.TRAFFIC_LIGHT_RED_YELLOW_STRAIGHT: "traffic_light_red_yellow_straight",
    ObjectClassification.TRAFFIC_LIGHT_RED_YELLOW_LEFT: "traffic_light_red_yellow_left",
    ObjectClassification.TRAFFIC_LIGHT_RED_YELLOW_RIGHT: "traffic_light_red_yellow_right",
    ObjectClassification.TRAFFIC_LIGHT_RED_YELLOW_STRAIGHT_LEFT: "traffic_light_red_yellow_straight_left",
    ObjectClassification.TRAFFIC_LIGHT_RED_YELLOW_STRAIGHT_RIGHT: "traffic_light_red_yellow_straight_right",
    ObjectClassification.TRAFFIC_LIGHT_RED_YELLOW_BICYCLE: "traffic_light_red_yellow_bicycle",
    ObjectClassification.TRAFFIC_LIGHT_RED_YELLOW_OTHER: "traffic_light_red_yellow_other",
    ObjectClassification.TRAFFIC_LIGHT_YELLOW: "traffic_light_yellow",
    ObjectClassification.TRAFFIC_LIGHT_YELLOW_STRAIGHT: "traffic_light_yellow_straight",
    ObjectClassification.TRAFFIC_LIGHT_YELLOW_LEFT: "traffic_light_yellow_left",
    ObjectClassification.TRAFFIC_LIGHT_YELLOW_RIGHT: "traffic_light_yellow_right",
    ObjectClassification.TRAFFIC_LIGHT_YELLOW_STRAIGHT_LEFT: "traffic_light_yellow_straight_left",
    ObjectClassification.TRAFFIC_LIGHT_YELLOW_STRAIGHT_RIGHT: "traffic_light_yellow_straight_right",
    ObjectClassification.TRAFFIC_LIGHT_YELLOW_BICYCLE: "traffic_light_yellow_bicycle",
    ObjectClassification.TRAFFIC_LIGHT_YELLOW_OTHER: "traffic_light_yellow_other",
    ObjectClassification.TRAFFIC_LIGHT_GREEN: "traffic_light_green",
    ObjectClassification.TRAFFIC_LIGHT_GREEN_STRAIGHT: "traffic_light_green_straight",
    ObjectClassification.TRAFFIC_LIGHT_GREEN_LEFT: "traffic_light_green_left",
    ObjectClassification.TRAFFIC_LIGHT_GREEN_RIGHT: "traffic_light_green_right",
    ObjectClassification.TRAFFIC_LIGHT_GREEN_STRAIGHT_LEFT: "traffic_light_green_straight_left",
    ObjectClassification.TRAFFIC_LIGHT_GREEN_STRAIGHT_RIGHT: "traffic_light_green_straight_right",
    ObjectClassification.TRAFFIC_LIGHT_GREEN_PEDESTRIAN: "traffic_light_green_pedestrian",
    ObjectClassification.TRAFFIC_LIGHT_GREEN_BICYCLE: "traffic_light_green_bicycle",
    ObjectClassification.TRAFFIC_LIGHT_GREEN_PEDESTRIAN_BICYCLE: "traffic_light_green_pedestrian_bicycle",
    ObjectClassification.TRAFFIC_LIGHT_GREEN_OTHER: "traffic_light_green_other",
    ObjectClassification.TRAFFIC_SIGN: "traffic_sign",
    ObjectClassification.TRAFFIC_SIGN_STOP: "traffic_sign_stop",
    ObjectClassification.TRAFFIC_SIGN_GIVE_WAY: "traffic_sign_give_way",
    ObjectClassification.TRAFFIC_SIGN_PRIORITY_ROAD: "traffic_sign_priority_road",
    ObjectClassification.TRAFFIC_SIGN_PRIORITY_AT_NEXT_INTERSECTION: "traffic_sign_priority_at_next_intersection",
    ObjectClassification.TRAFFIC_SIGN_NO_ENTRY: "traffic_sign_no_entry",
    ObjectClassification.TRAFFIC_SIGN_NO_VEHICLES: "traffic_sign_no_vehicles",
    ObjectClassification.TRAFFIC_SIGN_NO_GOODS_VEHICLES_OVER_3_5_T: "traffic_sign_no_goods_vehicles_over_3_5_t",
    ObjectClassification.TRAFFIC_SIGN_NO_OVERTAKING: "traffic_sign_no_overtaking",
    ObjectClassification.TRAFFIC_SIGN_NO_OVERTAKING_GOODS_VEHICLES: "traffic_sign_no_overtaking_goods_vehicles",
    ObjectClassification.TRAFFIC_SIGN_END_NO_OVERTAKING: "traffic_sign_end_no_overtaking",
    ObjectClassification.TRAFFIC_SIGN_END_NO_OVERTAKING_GOODS_VEHICLES: "traffic_sign_end_no_overtaking_goods_vehicles",
    ObjectClassification.TRAFFIC_SIGN_END_ALL_SPEED_AND_OVERTAKING_RESTRICTIONS: "traffic_sign_end_all_speed_and_overtaking_restrictions",
    ObjectClassification.TRAFFIC_SIGN_SPEED_LIMIT_20_KMH: "traffic_sign_speed_limit_20_kmh",
    ObjectClassification.TRAFFIC_SIGN_SPEED_LIMIT_30_KMH: "traffic_sign_speed_limit_30_kmh",
    ObjectClassification.TRAFFIC_SIGN_SPEED_LIMIT_50_KMH: "traffic_sign_speed_limit_50_kmh",
    ObjectClassification.TRAFFIC_SIGN_SPEED_LIMIT_60_KMH: "traffic_sign_speed_limit_60_kmh",
    ObjectClassification.TRAFFIC_SIGN_SPEED_LIMIT_70_KMH: "traffic_sign_speed_limit_70_kmh",
    ObjectClassification.TRAFFIC_SIGN_SPEED_LIMIT_80_KMH: "traffic_sign_speed_limit_80_kmh",
    ObjectClassification.TRAFFIC_SIGN_SPEED_LIMIT_100_KMH: "traffic_sign_speed_limit_100_kmh",
    ObjectClassification.TRAFFIC_SIGN_SPEED_LIMIT_120_KMH: "traffic_sign_speed_limit_120_kmh",
    ObjectClassification.TRAFFIC_SIGN_END_SPEED_LIMIT_80_KMH: "traffic_sign_end_speed_limit_80_kmh",
    ObjectClassification.TRAFFIC_SIGN_DANGER: "traffic_sign_danger",
    ObjectClassification.TRAFFIC_SIGN_CURVE_LEFT: "traffic_sign_curve_left",
    ObjectClassification.TRAFFIC_SIGN_CURVE_RIGHT: "traffic_sign_curve_right",
    ObjectClassification.TRAFFIC_SIGN_DOUBLE_CURVE_FIRST_LEFT: "traffic_sign_double_curve_first_left",
    ObjectClassification.TRAFFIC_SIGN_UNEVEN_ROAD: "traffic_sign_uneven_road",
    ObjectClassification.TRAFFIC_SIGN_SLIPPERY_ROAD: "traffic_sign_slippery_road",
    ObjectClassification.TRAFFIC_SIGN_ROAD_NARROWS_RIGHT: "traffic_sign_road_narrows_right",
    ObjectClassification.TRAFFIC_SIGN_ROAD_WORKS: "traffic_sign_road_works",
    ObjectClassification.TRAFFIC_SIGN_TRAFFIC_SIGNALS: "traffic_sign_traffic_signals",
    ObjectClassification.TRAFFIC_SIGN_PEDESTRIANS: "traffic_sign_pedestrians",
    ObjectClassification.TRAFFIC_SIGN_CHILDREN: "traffic_sign_children",
    ObjectClassification.TRAFFIC_SIGN_CYCLISTS: "traffic_sign_cyclists",
    ObjectClassification.TRAFFIC_SIGN_ICE_OR_SNOW: "traffic_sign_ice_or_snow",
    ObjectClassification.TRAFFIC_SIGN_WILD_ANIMALS: "traffic_sign_wild_animals",
    ObjectClassification.TRAFFIC_SIGN_TURN_RIGHT: "traffic_sign_turn_right",
    ObjectClassification.TRAFFIC_SIGN_TURN_LEFT: "traffic_sign_turn_left",
    ObjectClassification.TRAFFIC_SIGN_STRAIGHT_AHEAD: "traffic_sign_straight_ahead",
    ObjectClassification.TRAFFIC_SIGN_STRAIGHT_OR_RIGHT: "traffic_sign_straight_or_right",
    ObjectClassification.TRAFFIC_SIGN_STRAIGHT_OR_LEFT: "traffic_sign_straight_or_left",
    ObjectClassification.TRAFFIC_SIGN_KEEP_RIGHT: "traffic_sign_keep_right",
    ObjectClassification.TRAFFIC_SIGN_KEEP_LEFT: "traffic_sign_keep_left",
    ObjectClassification.TRAFFIC_SIGN_ROUNDABOUT: "traffic_sign_roundabout",
}


# Compound labels (red circle with green arrows) map to the most restrictive lamp, the red circle.
LIGHT_LABELS = {
    "red": ObjectClassification.TRAFFIC_LIGHT_RED,
    "left,red": ObjectClassification.TRAFFIC_LIGHT_RED,
    "left,red,straight": ObjectClassification.TRAFFIC_LIGHT_RED,
    "red,right": ObjectClassification.TRAFFIC_LIGHT_RED,
    "red,straight": ObjectClassification.TRAFFIC_LIGHT_RED,
    "red,right,straight": ObjectClassification.TRAFFIC_LIGHT_RED,
    "red,up_left": ObjectClassification.TRAFFIC_LIGHT_RED,
    "red,up_right": ObjectClassification.TRAFFIC_LIGHT_RED,
    "yellow": ObjectClassification.TRAFFIC_LIGHT_YELLOW,
    "red,yellow": ObjectClassification.TRAFFIC_LIGHT_RED_YELLOW,
    "green": ObjectClassification.TRAFFIC_LIGHT_GREEN,
    "off": ObjectClassification.TRAFFIC_LIGHT_OFF,
}


def taxonomy_label(class_id: int) -> str:
    """Get the lower-case constant name of a traffic-light or traffic-sign class, empty for all other classes."""
    return LABELS.get(class_id, "")


def traffic_light_class(label: str) -> int:
    """Get the traffic-light class of a classifier label such as "red", TRAFFIC_LIGHT for unknown labels."""
    return LIGHT_LABELS.get(label, ObjectClassification.TRAFFIC_LIGHT)


def traffic_light_color(class_id: int) -> int:
    """
    Get the color group of a traffic-light class.

    Classes with a pictogram and flashing lights belong to the group of their color.

    Returns:
        0 unknown, 1 red, 2 red-yellow, 3 yellow, 4 green, 255 off
    """
    c = ObjectClassification
    if class_id == c.TRAFFIC_LIGHT_OFF:
        return 255
    if class_id == c.TRAFFIC_LIGHT_RED_FLASHING or c.TRAFFIC_LIGHT_RED <= class_id <= c.TRAFFIC_LIGHT_RED_OTHER:
        return 1
    if c.TRAFFIC_LIGHT_RED_YELLOW <= class_id <= c.TRAFFIC_LIGHT_RED_YELLOW_OTHER:
        return 2
    if class_id == c.TRAFFIC_LIGHT_YELLOW_FLASHING or c.TRAFFIC_LIGHT_YELLOW <= class_id <= c.TRAFFIC_LIGHT_YELLOW_OTHER:
        return 3
    if c.TRAFFIC_LIGHT_GREEN <= class_id <= c.TRAFFIC_LIGHT_GREEN_OTHER:
        return 4
    return 0
