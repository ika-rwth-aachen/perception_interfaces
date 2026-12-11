// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: MIT

/**
 * @file constants.hpp
 * @brief Object state constants
 */

#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include <perception_msgs/msg/ego.hpp>
#include <perception_msgs/msg/egorws.hpp>
#include <perception_msgs/msg/hexamotion.hpp>
#include <perception_msgs/msg/hexastatic.hpp>
#include <perception_msgs/msg/iscactr.hpp>
#include <perception_msgs/msg/object_state.hpp>


namespace perception_msgs {

namespace object_access {

    using msg::EGO;
    using msg::EGORWS;
    using msg::HEXAMOTION;
    using msg::HEXASTATIC;
    using msg::ISCACTR;
    using msg::ObjectState;

    const double CONTINUOUS_STATE_INIT = 0;

    const long int DISCRETE_STATE_INIT = 0;

    const double CONTINUOUS_STATE_COVARIANCE_INIT = ObjectState::CONTINUOUS_STATE_COVARIANCE_INIT;
    const double CONTINUOUS_STATE_COVARIANCE_INVALID = ObjectState::CONTINUOUS_STATE_COVARIANCE_INVALID;
    const double CONTINUOUS_STATE_COVARIANCE_UNKNOWN = ObjectState::CONTINUOUS_STATE_COVARIANCE_UNKNOWN;

} // namespace object_access

} // namespace perception_msgs
