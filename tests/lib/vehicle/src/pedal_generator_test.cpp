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

}  // namespace unimoc::vehicle::test

ZTEST_SUITE(pedal_generator, nullptr, nullptr, nullptr, nullptr, nullptr);
