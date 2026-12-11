# Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
# SPDX-License-Identifier: MIT

# Values come from the generated message constants; only their names are extracted.
file(STRINGS "${CLASSIFICATION_MSG}" _classification_lines)
set(_class_names "")
foreach(_line IN LISTS _classification_lines)
    if(_line MATCHES "^[ \t]*uint8[ \t]+([A-Z][A-Z0-9_]*)[ \t]*=")
        set(_name "${CMAKE_MATCH_1}")
        set(_deprecated false)
        if(_line MATCHES "#.*DEPRECATED")
            set(_deprecated true)
        endif()
        string(APPEND _class_names "    {msg::ObjectClassification::${_name}, \"${_name}\", ${_deprecated}},\n")
    endif()
endforeach()
if(_class_names STREQUAL "")
    message(FATAL_ERROR "No uint8 class constants found in ${CLASSIFICATION_MSG}")
endif()
configure_file("${CMAKE_CURRENT_LIST_DIR}/class_names.hpp.in" "${CLASS_NAMES_HEADER}" @ONLY)
