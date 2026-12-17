#include <gtest/gtest.h>

#include <string>

#include "pi_fr3_controller.hpp"
#include "pi_fr3_law.hpp"
#include "fr3_parameter_fixture.hpp"

namespace {

FR3Law packaged_law() {
    return FR3Law::parse(fr3_parameter_values());
}

FR3Controller make_controller() {
    return FR3Controller(packaged_law().gains, packaged_law().limits);
}

constexpr double kRamp = 0.04;
constexpr double kCycle = 0.001;

FR3Controller make_ramp_controller() {
    return FR3Controller(packaged_law().gains, packaged_law().limits, kRamp);
}

}  // namespace

TEST(FR3Controller, HoldsMeasuredPositionUntilFirstCommand) {
    FR3Controller controller = make_controller();
    FR3ControllerInput input;
    input.q = {0, -0.6, 0, -2.5, 0, 1.8, 0};
    controller.compute(input);
    EXPECT_EQ(controller.commanded_position(), input.q);
}

TEST(FR3Controller, PositionCommandUsesTunedImpedanceGains) {
    FR3Controller controller = make_controller();
    FR3ControllerInput input;
    input.q = {0, -0.6, 0, -2.5, 0, 1.8, 0};
    const std::array<double, 7> target{0.1, -0.6, 0, -2.5, 0, 1.8, 0};
    controller.set_target(target);
    const auto torque = controller.compute(input);
    EXPECT_NEAR(torque[0], packaged_law().gains.joint_stiffness[0] * 0.1, 1e-9);
    EXPECT_EQ(controller.commanded_position(), target);
}

TEST(FR3Controller, HoldDiscardsPreviousPositionTarget) {
    FR3Controller controller = make_controller();
    FR3ControllerInput input;
    input.q = {0, -0.6, 0, -2.5, 0, 1.8, 0};
    controller.set_target({0.1, -0.6, 0, -2.5, 0, 1.8, 0});
    controller.hold(input.q);
    EXPECT_EQ(controller.commanded_position(), input.q);
}

TEST(FR3Controller, RampsEachTargetOverTheInterpolationTime) {
    FR3Controller controller = make_ramp_controller();
    FR3ControllerInput input;
    input.q = {0, -0.6, 0, -2.5, 0, 1.8, 0};
    controller.compute(input, 0.0);
    auto target = input.q;
    target[0] = 0.1;
    controller.set_target(target);
    EXPECT_EQ(controller.commanded_position(), input.q);
    const auto torque = controller.compute(input, kCycle);
    EXPECT_NEAR(controller.commanded_position()[0], 0.1 * kCycle / kRamp, 1e-12);
    EXPECT_NEAR(torque[0],
                packaged_law().gains.joint_stiffness[0] * 0.1 * kCycle / kRamp, 1e-9);
    for (int i = 0; i < 19; ++i) controller.compute(input, kCycle);
    EXPECT_NEAR(controller.commanded_position()[0], 0.05, 1e-12);
    for (int i = 0; i < 30; ++i) controller.compute(input, kCycle);
    EXPECT_NEAR(controller.commanded_position()[0], 0.1, 1e-12);
}

TEST(FR3Controller, NewTargetRampsFromTheReferenceInForce) {
    FR3Controller controller = make_ramp_controller();
    FR3ControllerInput input;
    input.q = {0, -0.6, 0, -2.5, 0, 1.8, 0};
    controller.compute(input, 0.0);
    auto first = input.q;
    first[0] = 0.1;
    controller.set_target(first);
    for (int i = 0; i < 20; ++i) controller.compute(input, kCycle);
    auto second = input.q;
    second[0] = -0.1;
    controller.set_target(second);
    EXPECT_NEAR(controller.commanded_position()[0], 0.05, 1e-12);
    controller.compute(input, kCycle);
    EXPECT_NEAR(controller.commanded_position()[0], 0.05 - 0.15 * kCycle / kRamp, 1e-12);
}

TEST(FR3Controller, HoldStopsTheRamp) {
    FR3Controller controller = make_ramp_controller();
    FR3ControllerInput input;
    input.q = {0, -0.6, 0, -2.5, 0, 1.8, 0};
    controller.compute(input, 0.0);
    auto target = input.q;
    target[0] = 0.1;
    controller.set_target(target);
    controller.compute(input, kCycle);
    controller.hold(input.q);
    controller.compute(input, kCycle);
    EXPECT_EQ(controller.commanded_position(), input.q);
}

TEST(FR3Controller, RejectsHardJointLimitViolations) {
    FR3Controller controller = make_controller();
    FR3ControllerInput input;
    input.q = {3.0, -0.6, 0, -2.5, 0, 1.8, 0};
    EXPECT_THROW(controller.compute(input), std::runtime_error);
}
