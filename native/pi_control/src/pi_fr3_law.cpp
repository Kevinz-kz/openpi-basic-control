#include "pi_fr3_law.hpp"

#include <cmath>
#include <initializer_list>
#include <set>
#include <sstream>
#include <stdexcept>


namespace {

using Parameters = std::map<std::string, std::string>;

[[noreturn]] void fail(const std::string& source, const std::string& what) {
    throw std::runtime_error("FR3 law " + source + ": " + what);
}

const std::string& field(const Parameters& root, const char* key, const std::string& source) {
    const auto it = root.find(key);
    if (it == root.end()) fail(source, std::string("missing ") + key);
    return it->second;
}

double finite_number(const std::string& value, const std::string& key, const std::string& source) {
    size_t consumed = 0;
    double number = 0.0;
    try {
        number = std::stod(value, &consumed);
    } catch (const std::exception&) {
        fail(source, key + " must be a number");
    }
    if (consumed != value.size() || !std::isfinite(number)) {
        fail(source, key + " must be finite and numeric");
    }
    return number;
}

double number(const Parameters& root, const char* key, const std::string& source) {
    return finite_number(field(root, key, source), key, source);
}

bool boolean(const Parameters& root, const char* key, const std::string& source) {
    const auto& value = field(root, key, source);
    if (value != "true" && value != "false") fail(source, std::string(key) + " must be true or false");
    return value == "true";
}

template <size_t N>
std::array<double, N> numbers(const Parameters& root, const char* key, const std::string& source) {
    const auto& value = field(root, key, source);
    std::istringstream stream(value);
    std::array<double, N> result{};
    std::string token;
    size_t count = 0;
    while (std::getline(stream, token, ',')) {
        if (count == N) fail(source, std::string(key) + " has too many values");
        result[count++] = finite_number(token, key, source);
    }
    if (count != N || value.empty() || value.back() == ',') {
        fail(source, std::string(key) + " must contain " + std::to_string(N) + " numbers");
    }
    return result;
}

template <size_t N>
void require_positive(const std::array<double, N>& values, const char* key,
                      const std::string& source) {
    for (const double value : values) {
        if (!(value > 0.0)) fail(source, std::string(key) + " must be positive");
    }
}

template <size_t N>
void require_ordered(const std::array<double, N>& lower, const std::array<double, N>& upper,
                     const char* key, const std::string& source) {
    for (size_t i = 0; i < N; ++i) {
        if (!(lower[i] < upper[i])) fail(source, std::string(key) + " lower must be below upper");
    }
}

std::set<std::string> known_keys() {
    return {
        "joint_stiffness",
        "joint_damping",
        "cartesian_stiffness",
        "cartesian_damping",
        "joint_lower",
        "joint_upper",
        "joint_margin",
        "joint_limit_stiffness",
        "velocity_limit",
        "velocity_margin",
        "velocity_limit_stiffness",
        "elbow_velocity_limit",
        "cartesian_lower",
        "cartesian_upper",
        "cartesian_margin",
        "cartesian_limit_stiffness",
        "torque_limit",
        "torque_filter_cutoff_hz",
        "torque_rate_limit",
        "target_interpolation_s",
        "collision_torque_thresholds",
        "collision_force_thresholds",
    };
}

}  // namespace

FR3Law FR3Law::parse(const std::map<std::string, std::string>& root) {
    const std::string source = "command-line parameters";
    const auto keys = known_keys();
    for (const auto& item : root) {
        if (keys.count(item.first) == 0) fail(source, "unknown key " + item.first);
    }

    FR3Law law;
    law.source = source;
    law.gains.joint_stiffness = numbers<7>(root, "joint_stiffness", source);
    law.gains.joint_damping = numbers<7>(root, "joint_damping", source);
    law.gains.cartesian_stiffness = numbers<6>(root, "cartesian_stiffness", source);
    law.gains.cartesian_damping = numbers<6>(root, "cartesian_damping", source);
    law.limits.joint_lower = numbers<7>(root, "joint_lower", source);
    law.limits.joint_upper = numbers<7>(root, "joint_upper", source);
    law.limits.joint_margin = number(root, "joint_margin", source);
    law.limits.joint_stiffness = number(root, "joint_limit_stiffness", source);
    law.limits.velocity = numbers<7>(root, "velocity_limit", source);
    law.limits.velocity_margin = number(root, "velocity_margin", source);
    law.limits.velocity_stiffness = number(root, "velocity_limit_stiffness", source);
    law.limits.elbow_velocity = number(root, "elbow_velocity_limit", source);
    law.limits.cartesian_lower = numbers<3>(root, "cartesian_lower", source);
    law.limits.cartesian_upper = numbers<3>(root, "cartesian_upper", source);
    law.limits.cartesian_margin = number(root, "cartesian_margin", source);
    law.limits.cartesian_stiffness = number(root, "cartesian_limit_stiffness", source);
    law.limits.torque = numbers<7>(root, "torque_limit", source);
    law.torque_filter_cutoff_hz = number(root, "torque_filter_cutoff_hz", source);
    law.torque_rate_limit = boolean(root, "torque_rate_limit", source);
    law.target_interpolation_s = number(root, "target_interpolation_s", source);
    law.collision_torque_thresholds = numbers<7>(root, "collision_torque_thresholds", source);
    law.collision_force_thresholds = numbers<6>(root, "collision_force_thresholds", source);

    require_ordered(law.limits.joint_lower, law.limits.joint_upper, "joint", source);
    require_ordered(law.limits.cartesian_lower, law.limits.cartesian_upper, "cartesian", source);
    require_positive(law.limits.velocity, "velocity_limit", source);
    require_positive(law.limits.torque, "torque_limit", source);
    require_positive(law.collision_torque_thresholds, "collision_torque_thresholds", source);
    require_positive(law.collision_force_thresholds, "collision_force_thresholds", source);
    if (!(law.limits.elbow_velocity > 0.0)) fail(source, "elbow_velocity_limit must be positive");
    if (!(law.torque_filter_cutoff_hz > 0.0)) {
        fail(source, "torque_filter_cutoff_hz must be positive");
    }
    if (law.target_interpolation_s < 0.0) {
        fail(source, "target_interpolation_s must not be negative");
    }
    for (const double margin :
         {law.limits.joint_margin, law.limits.velocity_margin, law.limits.cartesian_margin}) {
        if (margin < 0.0) fail(source, "margins must not be negative");
    }
    return law;
}
