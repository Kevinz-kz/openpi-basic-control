#pragma once

#include <array>
#include <map>
#include <string>

#include "pi_fr3_controller.hpp"

// Validated FR3 parameters supplied directly through named command-line options.
struct FR3Law {
    FR3ControllerGains gains;
    FR3ControllerLimits limits;
    // libfranka's conditioning of the commanded torque: a first-order low-pass
    // at this cutoff (1000 Hz or more disables it) and, when enabled, its
    // fixed 1 Nm per millisecond rate limit.
    double torque_filter_cutoff_hz = 0.0;
    bool torque_rate_limit = true;
    // Each new target ramps linearly over this time (s) from the reference in
    // force; 0 applies it at once.
    double target_interpolation_s = 0.0;
    // One reflex threshold per joint and per Cartesian axis, applied to both
    // the acceleration and the nominal phase and to both bounds.
    std::array<double, 7> collision_torque_thresholds{};
    std::array<double, 6> collision_force_thresholds{};
    // Where the values came from, for the startup log.
    std::string source;

    static FR3Law parse(const std::map<std::string, std::string>& values);
};
