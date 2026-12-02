/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // // /  / / / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file ebike_control.hpp
 *    @brief E-bike control: pedal sensor, assist law and display link, engagement on demand.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include "assist_controller.hpp"
#include "ebike_interface.hpp"
#include "kunteng_protocol.hpp"
#include "pedal_observer.hpp"
#include "units.hpp"

namespace unimoc::ebike {

/// Parameters of the e-bike control. The defaults are a starting point, none is tuned (docs/ebike_plan.md).
struct EbikeParameters {
  PedalObserverConfig pedal{};
  AssistConfig assist{};
  /// The drive stays engaged (at zero torque) this long after the assist ended.
  unit::Time engage_hold{2.0_s};
  /// After a fault the pedals must stand still this long before the drive engages again.
  unit::Time rearm_pedal_stop{1.0_s};
  /// Without a display request for this long the display counts as lost: no assist.
  unit::Time display_timeout{2.0_s};
  /// Rolling circumference of the wheel [m]; the display of the wheel size has to match it.
  float wheel_circumference_m{2.1F};
  /// Revolutions of the drive's wheel speed per wheel revolution (1: hub motor).
  float gear_ratio{1.0F};
  /// Series cells of the battery (battery bars of the display).
  uint8_t battery_cells{10U};
  /// Nominal battery voltage the display is set to (24, 36, 48).
  uint8_t nominal_voltage{36U};
  /// The learned torque offset is worth storing once it moved this far from the stored one.
  unit::Torque offset_store_step{0.1_Nm};
  /// At most one store of the learned torque offset in this time (flash wear).
  unit::Time offset_store_interval{60.0_s};
};

/**
 * @brief What the VDC tells the e-bike control about its drives (unimoc.cart.DriveStatus).
 *
 * Directions are those of the cart (bike) frame: positive drives forward. The drives map them to their rotor
 * direction (`unimoc.cart.reversed`).
 */
struct EbikeVehicle {
  /// Wheel speed of the drives as they report it (the motor shaft speed of a mid drive).
  unit::AngularVelocity motor_speed;
  /// Forward torque the drives can apply now (motor and battery limits), >= 0.
  unit::Torque torque_limit;
  /// DC link voltage (battery bars).
  unit::Voltage dc_link;
  /// Battery current, positive when discharging (display power).
  unit::Current battery_current;
  unit::Temperature motor_temperature;
  /// A drive follows the wheel command of the VDC.
  bool engaged{false};
  /// A drive reports a trip or a power stage fault.
  bool faulted{false};
};

/// Result of one EbikeControl::Update().
struct EbikeOutput {
  /// The drives are to be engaged (the readiness of the VDC). False disengages them and re-arms the e-bike.
  bool engage{false};
  /// Forward torque at the drives' wheel speed; applies while engaged.
  unit::Torque torque;
  /// The display asks for the light.
  bool light{false};
};

/**
 * @brief The pedal-assist e-bike control of the VDC (docs/ebike_plan.md).
 *
 * Per update (at most every millisecond):
 *
 * - Reads the crank torque and the cadence pulses and runs the PedalObserver.
 * - Reads the display line, decodes the requests (assist level, speed limit, light) and answers each valid
 *   request with the status frame (battery bars, wheel period, current, temperature).
 * - Runs the AssistController on the observer outputs, the display's level and speed limit and the drives'
 *   torque limit.
 *
 * Engagement on demand: the e-bike asks for the engaged drives while the crank turns at an assist level
 * above 0, and for the engage hold afterwards, then releases them. A fault of a drive latches until the
 * pedals have stood still for the re-arm time, so a persistent fault cannot re-engage the drives in a loop.
 * Without a display request for the display timeout the level counts as 0.
 *
 * Pure logic in the Cyphal thread of the VDC; all hardware access goes through hardware::EbikeIo.
 */
class EbikeControl {
 public:
  /// Update period [us]; calls closer together return the last result.
  static constexpr uint64_t kStepUs = 1'000U;

  /**
   * @param ebike_io Hardware access; must outlive the control.
   */
  explicit EbikeControl(const hardware::EbikeIo& ebike_io) noexcept : io_(&ebike_io) {
    Configure(EbikeParameters{});
  }

  /// Takes new parameters and restarts the pedal observer and the assist ramp.
  void Configure(const EbikeParameters& parameters) noexcept;

  /**
   * @brief Advances the control.
   * @param now_us Monotonic time [us].
   * @param vehicle State of the drives.
   * @return What the drives are to do.
   */
  EbikeOutput Update(uint64_t now_us, const EbikeVehicle& vehicle) noexcept;

  /**
   * @brief The learned torque offset when it is worth storing (`unimoc.vehicle.ebike.torque_offset`).
   *
   * Only while the drives are not requested and the crank stands still, once the offset moved the store step
   * away from the stored one, and at most once per store interval (the first one interval after the
   * start). The caller stores it and confirms with OffsetStored().
   *
   * @param now_us Monotonic time [us], the clock of Update().
   */
  [[nodiscard]] std::optional<unit::Torque> OffsetToStore(uint64_t now_us) const noexcept;

  /// The VDC stored @p offset at @p now_us; the next store waits for the store interval.
  void OffsetStored(unit::Torque offset, uint64_t now_us) noexcept {
    stored_offset_ = offset;
    last_offset_store_us_ = now_us;
  }

  [[nodiscard]] const PedalObserver& Pedal() const noexcept { return pedal_; }
  [[nodiscard]] const AssistController& Assist() const noexcept { return assist_; }
  /// A valid display request arrived within the display timeout.
  [[nodiscard]] bool DisplayAlive() const noexcept { return display_alive_; }
  /// The latest display request.
  [[nodiscard]] const kunteng::DisplayRequest& Request() const noexcept { return request_; }

 private:
  void ServiceDisplay(uint64_t now_us, const EbikeVehicle& vehicle) noexcept;
  [[nodiscard]] kunteng::BatteryLevel BatteryBars(const EbikeVehicle& vehicle) noexcept;
  [[nodiscard]] unit::Time WheelPeriod(unit::AngularVelocity motor_speed) const noexcept;

  const hardware::EbikeIo* io_;
  EbikeParameters parameters_;
  /// Drive wheel speed of one km/h of vehicle speed.
  unit::AngularVelocity motor_speed_per_kmh_;
  PedalObserver pedal_;
  AssistController assist_;
  kunteng::DisplayDecoder decoder_;
  kunteng::DisplayRequest request_;

  bool started_{false};
  uint64_t last_update_us_{0U};
  uint64_t last_request_us_{0U};
  bool display_alive_{false};
  EbikeOutput output_;
  // Engagement.
  bool wanting_{false};
  uint64_t last_want_us_{0U};
  bool latched_{false};
  uint64_t pedal_still_since_us_{0U};
  bool was_engaged_{false};
  // The stored torque offset and the time of the last store (or of the first update).
  unit::Torque stored_offset_;
  uint64_t last_offset_store_us_{0U};
  // Battery bars with hysteresis (0: below empty .. 5: four bars).
  std::size_t bars_{5U};
};

}  // namespace unimoc::ebike
