# Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
# SPDX-License-Identifier: MIT

"""Compile the generated lookup against an independently extended class catalogue."""

from pathlib import Path
import subprocess

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
GENERATOR = PACKAGE / 'cmake' / 'generate_class_names.cmake'


def generate(source, output):
    return subprocess.run(['cmake', f'-DCLASSIFICATION_MSG={source}', f'-DCLASS_NAMES_HEADER={output}',
                           '-P', str(GENERATOR)], check=True, capture_output=True, text=True)


def test_extended_catalogue_and_aliases_compile_and_resolve(tmp_path):
    constants = dict(UNCLASSIFIED=0, OLD_NAME=3, PREFERRED_NAME=3, TRAFFIC_SIGN=150, TRAFFIC_SIGN_NEW=194,
                     TRAFFIC_LIGHT=101, TRAFFIC_LIGHT_RED=105, TRAFFIC_LIGHT_YELLOW=123,
                     TRAFFIC_LIGHT_RED_YELLOW=115, TRAFFIC_LIGHT_GREEN=131, TRAFFIC_LIGHT_OFF=102,
                     TRAFFIC_LIGHT_GREEN_NEW=249, TRAFFIC_LIGHT_OFF_NEW=250, DEPRECATED_CLASS=254, NEW_CLASS=255)
    source = tmp_path / 'ObjectClassification.msg'
    source.write_text('# uint8 COMMENT_ONLY=12\n# comment; uint8 NOT_A_CLASS=17\n' + ''.join(
        f'  uint8\t{name} = {code} # {"DEPRECATED" if name in ("OLD_NAME", "DEPRECATED_CLASS") else "class constant"}\n'
        for name, code in constants.items()) +
        'uint8 type\nfloat64 probability\n')
    output = tmp_path / 'perception_msgs_utils' / 'detail' / 'class_names.hpp'
    generate(source, output)
    (tmp_path / 'perception_msgs_utils' / 'class_taxonomy.hpp').write_bytes(
        (PACKAGE / 'include' / 'perception_msgs_utils' / 'class_taxonomy.hpp').read_bytes())
    messages = tmp_path / 'perception_msgs' / 'msg'
    messages.mkdir(parents=True)
    (messages / 'object_classification.hpp').write_text(
        '#pragma once\n#include <cstdint>\nnamespace perception_msgs { namespace msg {\n'
        'struct ObjectClassification {\n' + ''.join(
            f'static constexpr uint8_t {name} = {code};\n' for name, code in constants.items()) + '}; }}\n')
    vision = tmp_path / 'vision_msgs' / 'msg'
    vision.mkdir(parents=True)
    (vision / 'object_hypothesis.hpp').write_text(
        '#pragma once\n#include <string>\nnamespace vision_msgs { namespace msg {\n'
        'struct ObjectHypothesis { std::string class_id; double score; }; }}\n')
    program = tmp_path / 'lookup.cpp'
    program.write_text('''
#include <cassert>
#include <limits>
#include <perception_msgs_utils/class_taxonomy.hpp>
int main() {
  using namespace perception_msgs::object_access;
  assert(className(3) == "PREFERRED_NAME");
  assert(className(255) == "NEW_CLASS");
  assert(isDeprecatedClass(254));
  assert(!isDeprecatedClass(3));
  assert(!isDeprecatedClass(12));
  assert(className(12).empty());
  uint8_t code = 0;
  assert(classId("OLD_NAME", code) && code == 3);
  assert(classId("PREFERRED_NAME", code) && code == 3);
  assert(classId("NEW_CLASS", code) && code == 255);
  assert(!classId("COMMENT_ONLY", code) && code == 255);
  assert(!classId("", code) && code == 255);
  assert(isTrafficSignClass(194));
  assert(!isTrafficSignClass(193));
  assert(trafficSignClass(44) == 194);
  assert(isTrafficLightClass(249));
  assert(trafficLightColor(249) == 4);
  assert(trafficLightColor(250) == 255);
  assert(trafficLightColor(115) == 2);
  assert(!isTrafficLightClass(140));
  try { trafficSignClass(std::numeric_limits<unsigned int>::max()); assert(false); }
  catch (const std::invalid_argument&) {}
}
''')
    binary = tmp_path / 'lookup'
    subprocess.run(['c++', '-std=c++17', '-I', str(tmp_path), str(program), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True, timeout=10)


def test_catalogue_without_class_constants_fails_clearly(tmp_path):
    source = tmp_path / 'ObjectClassification.msg'
    source.write_text('uint8 type\nfloat64 probability\n')
    with pytest.raises(subprocess.CalledProcessError) as error:
        generate(source, tmp_path / 'class_names.hpp')
    assert 'No uint8 class constants found' in error.value.stderr
