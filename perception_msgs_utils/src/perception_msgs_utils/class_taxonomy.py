# Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
# SPDX-License-Identifier: MIT

"""Class names, numeric codes and traffic-light/sign groups."""

import math

from perception_msgs.msg import ObjectClassification
from vision_msgs.msg import ObjectHypothesis

__all__ = [
    'class_name', 'class_id', 'is_traffic_light_class', 'is_traffic_sign_class',
    'traffic_light_class', 'traffic_light_color', 'traffic_sign_class', 'refine_classification',
]

# Generated constants retain declaration order. The last name for a code is canonical.
_CLASS_IDS = {name: value for name, value in vars(ObjectClassification).items()
              if name.isupper() and isinstance(value, int)}
_CLASS_NAMES = {code: name for name, code in _CLASS_IDS.items()}


# Exact configurations only; unsupported compound signals remain unclassified.
_LIGHT_LABELS = {
    "red": ObjectClassification.TRAFFIC_LIGHT_RED,
    "yellow": ObjectClassification.TRAFFIC_LIGHT_YELLOW,
    "red,yellow": ObjectClassification.TRAFFIC_LIGHT_RED_YELLOW,
    "green": ObjectClassification.TRAFFIC_LIGHT_GREEN,
    "off": ObjectClassification.TRAFFIC_LIGHT_OFF,
}


def traffic_light_class(label: str) -> int:
    """Get the traffic-light class of a classifier label such as "red", TRAFFIC_LIGHT for unknown labels."""
    return _LIGHT_LABELS.get(label, ObjectClassification.TRAFFIC_LIGHT)


def traffic_light_color(class_id: int) -> int:
    """
    Get the color group of a traffic-light class.

    Classes with a pictogram and flashing lights belong to the group of their color.

    Returns:
        0 unknown, 1 red, 2 red-yellow, 3 yellow, 4 green, 255 off
    """
    name = class_name(class_id)
    for prefix, color in (('TRAFFIC_LIGHT_RED_YELLOW', 2), ('TRAFFIC_LIGHT_RED', 1),
                          ('TRAFFIC_LIGHT_YELLOW', 3), ('TRAFFIC_LIGHT_GREEN', 4),
                          ('TRAFFIC_LIGHT_OFF', 255)):
        if name == prefix or name.startswith(prefix + '_'):
            return color
    return 0


def class_name(class_id: int) -> str:
    """Return the canonical string ID, or empty for an unregistered numeric class."""
    return _CLASS_NAMES.get(class_id, '')


def class_id(name: str):
    """Return the exact numeric projection, or None for an undeclared name."""
    return _CLASS_IDS.get(name)


def is_traffic_light_class(class_id: int) -> bool:
    name = class_name(class_id)
    return name == 'TRAFFIC_LIGHT' or name.startswith('TRAFFIC_LIGHT_')


def is_traffic_sign_class(class_id: int) -> bool:
    name = class_name(class_id)
    return name == 'TRAFFIC_SIGN' or name.startswith('TRAFFIC_SIGN_')


def traffic_sign_class(subtype: int) -> int:
    """Map an ordered subtype offset to a declared sign class; 0 means TRAFFIC_SIGN."""
    if (not isinstance(subtype, int) or subtype < 0 or
            not is_traffic_sign_class(ObjectClassification.TRAFFIC_SIGN + subtype)):
        raise ValueError('Unknown traffic-sign subtype')
    return ObjectClassification.TRAFFIC_SIGN + subtype


def refine_classification(parent: ObjectHypothesis, child_id: str, conditional_probability: float) -> ObjectHypothesis:
    """Combine parent and conditional subtype probabilities; the caller defines ancestry."""
    parent_type = class_id(parent.class_id)
    child_type = class_id(child_id) if isinstance(child_id, str) else None
    if (parent_type is None or child_type is None or parent_type == child_type or
            not math.isfinite(parent.score) or not 0 <= parent.score <= 1 or
            not math.isfinite(conditional_probability) or not 0 <= conditional_probability <= 1):
        raise ValueError('Invalid conditional classification')
    return ObjectHypothesis(class_id=child_id, score=parent.score * conditional_probability)
