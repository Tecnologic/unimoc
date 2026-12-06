/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file pedal_generator.hpp
 *    @brief The pedal generator in the vehicle: its braking torque, the pedal power, the assist and the
 *           simulated coaster brake.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#pragma once

#include "units.hpp"

namespace unimoc::vehicle {

using unit::operator""_ratio;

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
 * @brief The pedal power that counts for the assist: the pedal power while the cranks turn forward, else 0.
 *
 * Pedaling backward takes power too (the generator brakes either way), but it asks for the coaster
 * brake, not for drive.
 * @param torque Torque estimate of the generator (its drive status).
 * @param speed Shaft speed of the generator, positive forward.
 */
[[nodiscard]] constexpr unit::Power ForwardPedalPower(const unit::Torque torque,
                                                      const unit::AngularVelocity speed) noexcept {
  return (speed > unit::AngularVelocity{}) ? PedalPower(torque, speed) : unit::Power{};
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

/// Parameters of the simulated coaster brake of the pedal generator.
struct CoasterParameters {
  /// Backward shaft speed from which the cranks count as pedaled backward; zero: no coaster brake.
  unit::AngularVelocity speed{2.0F};
  /// Pedal resistance while the coaster brake holds the cranks: high, so they barely turn backward.
  PedalResistance resistance{2.0F};
  /// Holding torque of the generator at which the coaster brake asks for the full brake.
  unit::Torque full_torque{5.0F};
};

/**
 * @brief The simulated coaster brake (Rücktritt) of the pedal generator.
 *
 * Pedaled backward faster than CoasterParameters::speed, the generator holds the
 * cranks with the high coaster resistance, so they barely turn while the rider
 * pushes back. Its holding torque is the force of the rider; the brake travel
 * is that torque per CoasterParameters::full_torque, 0 to 1, and the vehicle
 * brakes with it as with the brake pedal. Pushing back stronger turns the
 * cranks a little faster and brakes harder; letting go releases the brake. The
 * brake ends with the first forward turn of the cranks.
 *
 * Pure logic in the thread of the VDC: no bus, no hardware.
 */
class CoasterBrake {
 public:
  /**
   * @brief Updates the state from the speed of the generator.
   * @param parameters The coaster parameters.
   * @param speed Shaft speed of the generator, positive forward; not finite: released.
   */
  void Update(const CoasterParameters& parameters, const unit::AngularVelocity speed) noexcept {
    if (!unit::IsFinite(speed) || !(parameters.speed > unit::AngularVelocity{}) ||
        speed > unit::AngularVelocity{}) {
      active_ = false;
    } else if (speed < -parameters.speed) {
      active_ = true;
    }
  }

  /// Releases the coaster brake (generator lost or not engaged).
  void Reset() noexcept { active_ = false; }

  /// The cranks are held for the coaster brake.
  [[nodiscard]] bool Active() const noexcept { return active_; }

  /**
   * @brief The pedal resistance in effect: the coaster resistance while active, else @p pedaling.
   * @param parameters The coaster parameters.
   * @param pedaling Pedal resistance of forward pedaling.
   */
  [[nodiscard]] PedalResistance ResistanceInEffect(const CoasterParameters& parameters,
                                                   const PedalResistance pedaling) const noexcept {
    return active_ ? parameters.resistance : pedaling;
  }

  /**
   * @brief The brake travel of the coaster brake, 0 to 1; zero while not active.
   * @param parameters The coaster parameters.
   * @param holding_torque Braking torque command of the generator.
   */
  [[nodiscard]] unit::Ratio BrakeTravel(const CoasterParameters& parameters,
                                        const unit::Torque holding_torque) const noexcept {
    if (!active_ || !unit::IsFinite(holding_torque) || !(parameters.full_torque > unit::Torque{})) {
      return unit::Ratio{};
    }
    return (unit::Abs(holding_torque) / parameters.full_torque).Clamp(0.0_ratio, 1.0_ratio);
  }

 private:
  bool active_{false};
};

}  // namespace unimoc::vehicle
