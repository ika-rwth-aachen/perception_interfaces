# Resolve Python defaults through the instance type: an embedded message import
# can shadow its enclosing class (Detection2D contains vision_msgs/Detection2D).
# Use a private template copy; leave the installed ROS generator unchanged.
if(NOT rosidl_generator_py_FOUND)
  find_package(rosidl_generator_py REQUIRED)
endif()

file(READ "${rosidl_generator_py_TEMPLATE_DIR}/_msg.py.em" _message_template)
string(REPLACE
  "@(message.structure.namespaced_type.name).@(member.name.upper())__DEFAULT"
  "type(self).@(member.name.upper())__DEFAULT"
  _fixed_message_template "${_message_template}")
if(NOT _fixed_message_template STREQUAL _message_template)
  set(_template_copy "${CMAKE_CURRENT_BINARY_DIR}/python_message_templates")
  file(COPY "${rosidl_generator_py_TEMPLATE_DIR}/" DESTINATION "${_template_copy}")
  file(WRITE "${_template_copy}/_msg.py.em" "${_fixed_message_template}")
  set(rosidl_generator_py_TEMPLATE_DIR "${_template_copy}")
endif()
