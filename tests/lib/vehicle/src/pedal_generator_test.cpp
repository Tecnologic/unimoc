/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file pedal_generator_test.cpp
 *    @brief ztest coverage of the pedal generator laws: braking torque, pedal power, assist torque.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#include "pedal_generator.hpp"
#include <zephyr/ztest.h>
#include <limits>
#include "unimoc_test.hpp"

namespace unimoc::vehicle::test {

using namespace unit;

namespace {

constexpr Torque kTolerance = 1.0e-4_Nm;
constexpr PedalResistance kResistance{0.1F};
constexpr PedalResistance kHold{2.0F};
constexpr AngularVelocity kNanSpeed{std::numeric_limits<float>::quiet_NaN()};

}  // namespace

ZTEST(pedal_generator, test_the_generator_brakes_against_its_motion) {
  UNIMOC_EXPECT_NEAR(GeneratorTorque(kResistance, 40.0_rad_per_s), -4.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(GeneratorTorque(kResistance, -40.0_rad_per_s), 4.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(GeneratorTorque(kResistance, AngularVelocity{}), 0.0_Nm, kTolerance);
  const AngularVelocity kNan{std::numeric_limits<float>::quiet_NaN()};
  UNIMOC_EXPECT_NEAR(GeneratorTorque(kResistance, kNan), 0.0_Nm, kTolerance);
}

ZTEST(pedal_generator, test_the_pedal_power_counts_braking_only) {
  UNIMOC_EXPECT_NEAR(PedalPower(-4.0_Nm, 40.0_rad_per_s), 160.0_W, 1e-3_W);
  UNIMOC_EXPECT_NEAR(PedalPower(4.0_Nm, -40.0_rad_per_s), 160.0_W, 1e-3_W);
  UNIMOC_EXPECT_NEAR(PedalPower(4.0_Nm, 40.0_rad_per_s), 0.0_W, 1e-3_W);  // motoring is no pedal power
  const Torque kNan{std::numeric_limits<float>::quiet_NaN()};
  UNIMOC_EXPECT_NEAR(PedalPower(kNan, 40.0_rad_per_s), 0.0_W, 1e-3_W);
}

ZTEST(pedal_generator, test_the_assist_brings_the_pedal_power_to_the_wheels) {
  // 160 W at 10 rad/s of the wheels: 16 N m with ratio 1, 8 N m with ratio 0.5.
  UNIMOC_EXPECT_NEAR(AssistTorque(1.0_ratio, 160.0_W, 10.0_rad_per_s, 30.0_Nm), 16.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(AssistTorque(0.5_ratio, 160.0_W, 10.0_rad_per_s, 30.0_Nm), 8.0_Nm, kTolerance);
  // Standing wheels count at the minimum speed, and the limit holds.
  UNIMOC_EXPECT_NEAR(AssistTorque(0.1_ratio, 160.0_W, AngularVelocity{}, 30.0_Nm), 16.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(AssistTorque(1.0_ratio, 160.0_W, AngularVelocity{}, 30.0_Nm), 30.0_Nm, kTolerance);
  // No assist without pedal power, without a ratio, or rolling backward.
  UNIMOC_EXPECT_NEAR(AssistTorque(1.0_ratio, Power{}, 10.0_rad_per_s, 30.0_Nm), 0.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(AssistTorque(Ratio{}, 160.0_W, 10.0_rad_per_s, 30.0_Nm), 0.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(AssistTorque(1.0_ratio, 160.0_W, -5.0_rad_per_s, 30.0_Nm), 0.0_Nm, kTolerance);
}

ZTEST(pedal_generator, test_only_forward_pedaling_counts_for_the_assist) {
  UNIMOC_EXPECT_NEAR(ForwardPedalPower(-4.0_Nm, 40.0_rad_per_s), 160.0_W, 1e-3_W);
  // Backward the generator takes power too, but that asks for the coaster brake.
  UNIMOC_EXPECT_NEAR(ForwardPedalPower(4.0_Nm, -40.0_rad_per_s), 0.0_W, 1e-3_W);
  UNIMOC_EXPECT_NEAR(ForwardPedalPower(Torque{}, AngularVelocity{}), 0.0_W, 1e-3_W);
}

ZTEST(pedal_generator, test_the_coaster_brake_holds_the_cranks_pedaled_backward) {
  const CoasterParameters kCoaster{2.0_rad_per_s, kHold, 5.0_Nm};
  CoasterBrake coaster;
  // Pedaled forward or slowly backward: no coaster brake, the normal resistance.
  coaster.Update(kCoaster, 40.0_rad_per_s);
  zexpect_false(coaster.Active());
  coaster.Update(kCoaster, -1.0_rad_per_s);
  zexpect_false(coaster.Active());
  UNIMOC_EXPECT_NEAR(GeneratorTorque(coaster.ResistanceInEffect(kCoaster, kResistance), 40.0_rad_per_s),
                     -4.0_Nm,
                     kTolerance);
  // Faster backward: the coaster resistance holds the cranks.
  coaster.Update(kCoaster, -3.0_rad_per_s);
  zexpect_true(coaster.Active());
  const Torque kHolding = GeneratorTorque(coaster.ResistanceInEffect(kCoaster, kResistance), -1.0_rad_per_s);
  UNIMOC_EXPECT_NEAR(kHolding, 2.0_Nm, kTolerance);
  // Held slower than the entry speed it stays active; the brake follows the holding torque.
  coaster.Update(kCoaster, -1.0_rad_per_s);
  zexpect_true(coaster.Active());
  UNIMOC_EXPECT_NEAR(coaster.BrakeTravel(kCoaster, kHolding), 0.4_ratio, 1e-5_ratio);
  UNIMOC_EXPECT_NEAR(coaster.BrakeTravel(kCoaster, 10.0_Nm), 1.0_ratio, 1e-5_ratio);
  // Let go: no holding torque, no brake; the first forward turn ends it.
  UNIMOC_EXPECT_NEAR(coaster.BrakeTravel(kCoaster, Torque{}), 0.0_ratio, 1e-5_ratio);
  coaster.Update(kCoaster, 0.5_rad_per_s);
  zexpect_false(coaster.Active());
  UNIMOC_EXPECT_NEAR(coaster.BrakeTravel(kCoaster, kHolding), 0.0_ratio, 1e-5_ratio);
}

ZTEST(pedal_generator, test_the_coaster_brake_is_off_without_a_speed_or_a_valid_signal) {
  CoasterBrake coaster;
  const CoasterParameters kOff{AngularVelocity{}, kHold, 5.0_Nm};
  coaster.Update(kOff, -10.0_rad_per_s);
  zexpect_false(coaster.Active());
  const CoasterParameters kCoaster{};
  coaster.Update(kCoaster, -10.0_rad_per_s);
  zexpect_true(coaster.Active());
  coaster.Update(kCoaster, kNanSpeed);
  zexpect_false(coaster.Active());
  coaster.Update(kCoaster, -10.0_rad_per_s);
  coaster.Reset();
  zexpect_false(coaster.Active());
}

}  // namespace unimoc::vehicle::test

ZTEST_SUITE(pedal_generator, nullptr, nullptr, nullptr, nullptr, nullptr);
