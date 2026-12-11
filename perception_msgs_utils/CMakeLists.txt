cmake_minimum_required(VERSION 3.12.0 FATAL_ERROR)
project(perception_msgs_utils)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(perception_msgs 1.3.0 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

set(CLASSIFICATION_MSG "${perception_msgs_DIR}/../msg/ObjectClassification.msg")
set(CLASS_NAMES_HEADER "${CMAKE_CURRENT_BINARY_DIR}/include/${PROJECT_NAME}/detail/class_names.hpp")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CLASSIFICATION_MSG}")
include(cmake/generate_class_names.cmake)

ament_package_xml()
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/_version.py"
    CONTENT "# Generated from package.xml.\n__version__ = '${${PROJECT_NAME}_VERSION}'\n")

ament_python_install_package(${PROJECT_NAME}
    PACKAGE_DIR src/${PROJECT_NAME})
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/_version.py"
    DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")

add_library(${PROJECT_NAME} INTERFACE)

target_include_directories(${PROJECT_NAME} INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(${PROJECT_NAME} INTERFACE
    ${geometry_msgs_TARGETS}
    ${perception_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${vision_msgs_TARGETS}
    ${tf2_geometry_msgs_TARGETS}
)

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)

ament_export_dependencies(
    geometry_msgs
    perception_msgs
    sensor_msgs
    vision_msgs
    tf2_geometry_msgs
)

install(DIRECTORY include/
    DESTINATION include/${PROJECT_NAME}
)
install(DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/include/"
    DESTINATION include/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}
    EXPORT ${PROJECT_NAME}Targets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib
    INCLUDES DESTINATION include
)

if(BUILD_TESTING)
    find_package(rclcpp REQUIRED)
    add_executable(evidence_test_publisher test/test_evidence_publisher.cpp)
    ament_target_dependencies(evidence_test_publisher rclcpp)
    target_link_libraries(evidence_test_publisher ${PROJECT_NAME})
    # C++ tests
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(${PROJECT_NAME}-test test/test_object_access.cpp test/test_evidence_access.cpp)
    target_include_directories(${PROJECT_NAME}-test PUBLIC test)
    target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
    # Python tests
    find_package(ament_cmake_pytest REQUIRED)
    set(_pytest_tests
        test/test_object_access.py
        test/test_evidence_access.py
        test/test_class_taxonomy.py
        test/test_generate_class_names.py
        test/test_evidence_transport.py
    )
    foreach(_test_path ${_pytest_tests})
        get_filename_component(_test_name ${_test_path} NAME_WE)
        ament_add_pytest_test(${_test_name} ${_test_path}
            APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}
            ENV EVIDENCE_TEST_PUBLISHER=$<TARGET_FILE:evidence_test_publisher>
            TIMEOUT 60
            WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        )
    endforeach()
endif()

ament_package()
