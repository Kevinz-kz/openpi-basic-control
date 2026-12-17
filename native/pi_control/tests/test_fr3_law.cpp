#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "pi_fr3_law.hpp"
#include "fr3_parameter_fixture.hpp"

namespace {

// Rejected parameters identify the offending field.
void expect_rejected(const std::map<std::string, std::string>& law, const std::string& key) {
    try {
        FR3Law::parse(law);
        FAIL() << "accepted a law with a bad " << key;
    } catch (const std::runtime_error& error) {
        EXPECT_NE(std::string(error.what()).find(key), std::string::npos) << error.what();
    }
}

}  // namespace

TEST(FR3Law, LoadsDirectParameters) {
    const FR3Law law = FR3Law::parse(fr3_parameter_values());
    EXPECT_EQ(law.source, "command-line parameters");
    for (size_t i = 0; i < 7; ++i) {
        EXPECT_LT(law.limits.joint_lower[i], law.limits.joint_upper[i]);
        EXPECT_GT(law.limits.velocity[i], 0.0);
        EXPECT_GT(law.limits.torque[i], 0.0);
        EXPECT_GT(law.collision_torque_thresholds[i], 0.0);
    }
    EXPECT_GT(law.limits.elbow_velocity, 0.0);
    EXPECT_GT(law.torque_filter_cutoff_hz, 0.0);
    EXPECT_TRUE(law.torque_rate_limit);
    EXPECT_EQ(law.target_interpolation_s, 0.0);
}

TEST(FR3Law, RejectsMalformedParameters) {
    auto missing = fr3_parameter_values();
    missing.erase("joint_stiffness");
    expect_rejected(missing, "joint_stiffness");

    // Extra entries must not be silently truncated.
    auto too_long = fr3_parameter_values();
    too_long["joint_damping"] = "4,6,5,5,3,2,1,1";
    expect_rejected(too_long, "joint_damping");

    auto too_short = fr3_parameter_values();
    too_short["torque_limit"] = "86,86,86";
    expect_rejected(too_short, "torque_limit");

    auto boolean_number = fr3_parameter_values();
    boolean_number["joint_margin"] = "true";
    expect_rejected(boolean_number, "joint_margin");

    auto unknown = fr3_parameter_values();
    unknown["joint_stiffnes"] = "1";
    expect_rejected(unknown, "joint_stiffnes");

    auto inverted = fr3_parameter_values();
    inverted["joint_lower"] = "3,-1.68,-2.8,-2.95,-2.7,0.45,-2.9";
    expect_rejected(inverted, "joint");

    auto negative_ramp = fr3_parameter_values();
    negative_ramp["target_interpolation_s"] = "-0.01";
    expect_rejected(negative_ramp, "target_interpolation_s");

    EXPECT_THROW(FR3Law::parse({}), std::runtime_error);
}
