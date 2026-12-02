/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file pedal_generator.hpp
 *    @brief The pedal generator in the vehicle: its braking torque, the pedal power and the assist.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#pragma once

#include "units.hpp"

namespace unimoc::vehicle {

/// Braking torque per shaft speed of the pedal generator [N m s/rad].
using PedalResistance = decltype(unit::Torque{} / unit::AngularVelocity{});

/// Wheel speed below which the assist counts the wheels as standing (its torque stays finite).
inline constexpr unit::AngularVelocity kAssistMinWheelSpeed{1.0F};

/**
 * @brief The braking torque command of the generator: against its motion, proportional to its speed.
 *
 * The pedal power then rises with the square of the cadence (docs/system_plan.md, section 7.2.3).
 * @param resistance Pedal resistance, >= 0.
 * @param speed Shaft speed of the generator.
 */
[[nodiscard]] constexpr unit::Torque GeneratorTorque(const PedalResistance resistance,
                                                     const unit::AngularVelocity speed) noexcept {
  return unit::IsFinite(speed) ? -(resistance * speed) : unit::Torque{};
}

/**
 * @brief The pedal power the generator takes: its braking torque times its speed, >= 0.
 * @param torque Torque estimate of the generator (its drive status).
 * @param speed Shaft speed of the generator, in the frame of @p torque.
 */
[[nodiscard]] constexpr unit::Power PedalPower(const unit::Torque torque,
                                               const unit::AngularVelocity speed) noexcept {
  if (!unit::IsFinite(torque) || !unit::IsFinite(speed)) {
    return unit::Power{};
  }
  const unit::Power kTaken = -(torque * speed);
  return (kTaken > unit::Power{}) ? kTaken : unit::Power{};
}

/**
 * @brief The forward wheel torque that brings @p ratio of the pedal power to the wheels.
 *
 * Wheel power = ratio × pedal power at the wheel speed, at most @p limit; below
 * kAssistMinWheelSpeed the wheels count as standing at that speed. No assist
 * while the vehicle rolls backward.
 * @param ratio Wheel power per pedal power, >= 0.
 * @param pedal_power Pedal power, >= 0.
 * @param wheel_speed Mean wheel speed, positive forward.
 * @param limit Largest total wheel torque, >= 0.
 */
[[nodiscard]] constexpr unit::Torque AssistTorque(const unit::Ratio ratio,
                                                  const unit::Power pedal_power,
                                                  const unit::AngularVelocity wheel_speed,
                                                  const unit::Torque limit) noexcept {
  if (wheel_speed < -kAssistMinWheelSpeed || !(pedal_power > unit::Power{}) || !(ratio > unit::Ratio{})) {
    return unit::Torque{};
  }
  const unit::AngularVelocity kSpeed = unit::Max(wheel_speed, kAssistMinWheelSpeed);
  return unit::Min((ratio * pedal_power) / kSpeed, limit);
}

}  // namespace unimoc::vehicle
