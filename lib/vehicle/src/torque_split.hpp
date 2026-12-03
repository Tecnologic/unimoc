/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file torque_split.hpp
 *    @brief Splits the torque request of the cart onto the four wheels.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#pragma once

#include "drive_monitor.hpp"
#include "units.hpp"
#include "wheel.hpp"

namespace unimoc::vehicle {

/**
 * @brief Splits a torque request onto the wheels without a yaw moment.
 *
 * The request (the sum of the wheel torques, cart frame, positive forward)
 * goes to the axles by @p front_share (0: all to the rear axle, 1: all to
 * the front axle). Both wheels of an axle get the same torque, at most the
 * smaller window of the two, so the split produces no yaw moment. A wheel
 * without torque window (a lost or disengaged drive) therefore takes its
 * axle out (docs/system_plan.md, section 7: one drive lost). A wheel
 * without a drive (@p fitted false) does not count: an axle with one
 * fitted wheel is single-track (a bicycle) and that wheel takes the axle's
 * torque alone; an axle without one takes none. What one axle cannot take
 * goes to the other one up to its window; what neither can take is not
 * applied.
 *
 * A request or share that is not finite counts as zero torque or an equal
 * share.
 *
 * @param request Total torque at the wheels.
 * @param front_share Share of the front axle, 0 to 1.
 * @param windows Torque window of each wheel (DriveMonitor::Windows()).
 * @param fitted The wheels that have a drive; by default all four.
 * @return The torque of each wheel, indexed by Index().
 */
[[nodiscard]] constexpr PerWheel<unit::Torque> SplitTorque(
    const unit::Torque request,
    const unit::Ratio front_share,
    const PerWheel<TorqueWindow>& windows,
    const PerWheel<bool>& fitted = PerWheel<bool>{true, true, true, true}) noexcept {
  using unit::operator""_ratio;
  PerWheel<unit::Torque> torques{};
  if (!unit::IsFinite(request) || request == unit::Torque{}) {
    return torques;
  }
  const bool kForward = request > unit::Torque{};
  const unit::Torque kMagnitude = unit::Abs(request);
  const unit::Ratio kShare =
      unit::IsFinite(front_share) ? unit::Min(unit::Max(front_share, unit::Ratio{}), 1.0_ratio) : 0.5_ratio;

  // Fitted wheels of an axle (0, 1 or 2).
  const auto kFittedCount = [&fitted](const Axle axle) noexcept {
    const std::array<Wheel, 2> kAxleWheels = WheelsOf(axle);
    return (fitted[Index(kAxleWheels[0])] ? 1.0F : 0.0F) + (fitted[Index(kAxleWheels[1])] ? 1.0F : 0.0F);
  };
  // Capacity of an axle in the requested direction: its fitted wheels times their smaller window.
  const auto kCapacity = [&windows, &fitted, &kFittedCount, kForward](const Axle axle) noexcept {
    unit::Torque smallest{};
    bool first = true;
    for (const Wheel kWheel : WheelsOf(axle)) {
      if (!fitted[Index(kWheel)]) {
        continue;
      }
      const TorqueWindow& window = windows[Index(kWheel)];
      const unit::Torque kWheelWindow = kForward ? window.forward : window.backward;
      smallest = first ? kWheelWindow : unit::Min(smallest, kWheelWindow);
      first = false;
    }
    return kFittedCount(axle) * unit::Max(smallest, unit::Torque{});
  };
  const unit::Torque kFrontCapacity = kCapacity(Axle::kFront);
  const unit::Torque kRearCapacity = kCapacity(Axle::kRear);

  const unit::Torque kFrontWanted = kMagnitude * kShare;
  unit::Torque front = unit::Min(kFrontWanted, kFrontCapacity);
  unit::Torque rear = unit::Min(kMagnitude - kFrontWanted, kRearCapacity);
  // What one axle could not take goes to the other one.
  const unit::Torque kSpare = unit::Max(kMagnitude - front - rear, unit::Torque{});
  const unit::Torque kFrontExtra = unit::Min(kSpare, kFrontCapacity - front);
  front = front + kFrontExtra;
  rear = unit::Min(rear + (kSpare - kFrontExtra), kRearCapacity);

  const float kSign = kForward ? 1.0F : -1.0F;
  for (const Wheel kWheel : kWheels) {
    const Axle kAxle = AxleOf(kWheel);
    const float kCount = kFittedCount(kAxle);
    if (!fitted[Index(kWheel)] || kCount <= 0.0F) {
      continue;
    }
    const unit::Torque kAxleTorque = (kAxle == Axle::kFront) ? front : rear;
    torques[Index(kWheel)] = kSign * (kAxleTorque / kCount);
  }
  return torques;
}

}  // namespace unimoc::vehicle
