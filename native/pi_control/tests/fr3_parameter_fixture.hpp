#pragma once
#include <map>
#include <string>

inline std::map<std::string, std::string> fr3_parameter_values() {
    return {
        {"joint_stiffness", "40,30,50,25,35,25,10"},
        {"joint_damping", "4,6,5,5,3,2,1"},
        {"cartesian_stiffness", "400,400,400,15,15,15"},
        {"cartesian_damping", "37,37,37,2,2,2"},
        {"joint_lower", "-2.65,-1.68,-2.8,-2.95,-2.7,0.45,-2.9"},
        {"joint_upper", "2.65,1.68,2.8,-0.16,2.7,4.4,2.9"},
        {"joint_margin", "0.2"},
        {"joint_limit_stiffness", "50"},
        {"velocity_limit", "2.075,2.075,2.075,2.075,2.51,2.51,2.51"},
        {"velocity_margin", "0.5"},
        {"velocity_limit_stiffness", "20"},
        {"elbow_velocity_limit", "2.075"},
        {"cartesian_lower", "-1,-1,-1"},
        {"cartesian_upper", "1,1,1"},
        {"cartesian_margin", "0.05"},
        {"cartesian_limit_stiffness", "200"},
        {"torque_limit", "86,86,86,86,11.5,11.5,11.5"},
        {"torque_filter_cutoff_hz", "100"},
        {"torque_rate_limit", "true"},
        {"target_interpolation_s", "0"},
        {"collision_torque_thresholds", "40,40,40,40,40,40,40"},
        {"collision_force_thresholds", "40,40,40,40,40,40"},
    };
}
