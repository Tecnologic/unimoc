/*
 *	   __  ___   ________  _______  ______
 *	  / / / / | / /  _/  |/  / __ \/ ____/
 *	 / / / /  |/ // // /|_/ / / / / /
 *	/ /_/ / /|  // // /  / / /_/ / /___
 *	\____/_/ |_/___/_/  /_/\____/\____/
 *
 *	@file dc_link_model.hpp
 *	@brief DC link of the simulated drive: capacitor, battery (fixed voltage or LiPo cells) and contactor.
 *
 *	SPDX-License-Identifier: Apache-2.0
 *
 *	This file is part of UNIMOC and is licensed under Apache-2.0.
 *	See the repository LICENSE file for details.
 */
#pragma once

#include <array>
#include <cstdint>
#include "motor_model.hpp"
#include "units.hpp"

namespace unimoc::sim {

using unit::operator""_Ohm;
using unit::operator""_V;
using unit::operator""_A;
using unit::operator""_s;
using unit::operator""_mF;
using unit::operator""_ratio;

/// Electric charge (capacity of a battery) [A s].
using Charge = decltype(unit::Current{} * unit::Time{});

/**
 * @brief Open-circuit voltage of one LiPo cell over its state of charge.
 *
 * A typical curve of a hobby LiPo pouch cell at room temperature, rested:
 * 3.30 V empty, 3.84 V at half charge, 4.20 V full, linear between the
 * points. It ignores the hysteresis, the temperature and the relaxation.
 *
 * @param state_of_charge 0 (empty) to 1 (full); clamped.
 * @return The cell voltage.
 */
[[nodiscard]] constexpr unit::Voltage LipoCellVoltage(const unit::Ratio state_of_charge) noexcept {
  constexpr std::array<float, 11U> kCellVoltage{3.30F,
                                                3.60F,
                                                3.70F,
                                                3.75F,
                                                3.79F,
                                                3.84F,
                                                3.87F,
                                                3.92F,
                                                4.00F,
                                                4.08F,
                                                4.20F};  // V at 0, 10, ..., 100 %
  const float kPoint = state_of_charge.Clamp(unit::Ratio{}, 1.0_ratio).Value() * 10.0F;
  const auto kIndex = static_cast<std::size_t>(kPoint);
  if (kIndex >= kCellVoltage.size() - 1U) {
    return kCellVoltage.back() * 1.0_V;
  }
  const float kShare = kPoint - static_cast<float>(kIndex);
  return (kCellVoltage[kIndex] + (kShare * (kCellVoltage[kIndex + 1U] - kCellVoltage[kIndex]))) * 1.0_V;
}

/**
 * @brief Parameters of the DC link.
 *
 * A capacitance of zero selects the ideal source: the DC link is the battery
 * voltage, whatever current the inverter takes or returns, and the contactor
 * has no effect (the behavior before the DC-link model).
 */
struct DcLinkParameters {
  /// DC-link capacitance; zero selects the ideal source.
  unit::Capacitance capacitance;
  /// Internal resistance of the battery, including the cables and the contactor.
  unit::Resistance battery_resistance{0.05_Ohm};
  /// LiPo cells in series; zero: a battery of fixed open-circuit voltage.
  std::uint8_t lipo_cells{0U};
  /// Capacity of the LiPo battery (needed with cells).
  Charge capacity;
  /// State of charge of the LiPo battery at the start, 0 to 1.
  unit::Ratio state_of_charge{1.0F};
};

/**
 * @brief The 6S 3000 mAh 60C hobby LiPo of the first cart tests ("China hobby line").
 *
 * The 60C label is the marketing value; such packs hold about 20 to 25C. The
 * resistance is a typical measured value, about 6 mOhm per cell plus the
 * leads and the connector, and the DC-link capacitor is that of two Jacobi
 * power boards (2 x 370 uF, docs/system_plan.md section 7.2.6). Usable from
 * the 2.4 kHz the step of the plant resolves, not for PWM ripple.
 */
inline constexpr DcLinkParameters kHobbyLipo6s3000{.capacitance = 0.74_mF,
                                                   .battery_resistance = 0.045_Ohm,
                                                   .lipo_cells = 6U,
                                                   .capacity = 3.0_A * 3600.0_s,
                                                   .state_of_charge = 1.0_ratio};

/**
 * @brief DC link with a capacitor, a battery with internal resistance and a contactor.
 *
 * The battery is an open-circuit voltage behind its internal resistance; the
 * contactor connects it to the capacitor. The inverter takes the current
 * i_dc from the capacitor (positive: the motor draws power). One step solves
 *
 *   C dv/dt = (V_bat - v) / R_bat - i_dc   (contactor closed)
 *   C dv/dt = -i_dc                        (contactor open)
 *
 * with backward Euler, which is stable for every step size. The battery
 * accepts charge as readily as it delivers it (no charge limit, no BMS). With
 * the contactor open the capacitor voltage cannot fall below zero: the body
 * diodes of the low-side switches clamp it.
 *
 * With LiPo cells (DcLinkParameters::lipo_cells) the open-circuit voltage
 * follows the state of charge (LipoCellVoltage()), which the battery current
 * of every step discharges or charges; SetBatteryVoltage() is then ignored.
 */
class DcLinkModel {
 public:
  /** @brief Constructs an ideal source at the default battery voltage. */
  constexpr DcLinkModel() = default;

  /**
   * @brief Constructs a DC link with the given parameters, charged to the battery voltage.
   * @param parameters Capacitance and battery resistance; check them with Validate().
   * @param battery_voltage Open-circuit voltage of the battery.
   */
  constexpr DcLinkModel(const DcLinkParameters& parameters, unit::Voltage battery_voltage) noexcept
      : parameters_(parameters),
        battery_voltage_(battery_voltage),
        voltage_(battery_voltage),
        state_of_charge_(parameters.state_of_charge) {
    if (HasCells()) {
      battery_voltage_ = CellsVoltage();
      voltage_ = battery_voltage_;
    }
  }

  /**
   * @brief Checks the parameters.
   * @return Status::kOk, kInvalidCapacitance for a negative capacitance or
   * kInvalidResistance for a non-positive battery resistance with a capacitor.
   */
  [[nodiscard]] constexpr Status Validate() const noexcept {
    if (parameters_.capacitance < unit::Capacitance{}) {
      return Status::kInvalidCapacitance;
    }
    if (!Ideal() && parameters_.battery_resistance <= unit::Resistance{}) {
      return Status::kInvalidResistance;
    }
    if (HasCells() &&
        (!(parameters_.capacity > Charge{}) || !(parameters_.state_of_charge >= unit::Ratio{}) ||
         parameters_.state_of_charge > 1.0_ratio)) {
      return Status::kInvalidBattery;
    }
    return Status::kOk;
  }

  /**
   * @brief Returns whether the DC link is the ideal source.
   * @return `true` for a capacitance of zero.
   */
  [[nodiscard]] constexpr bool Ideal() const noexcept {
    return parameters_.capacitance <= unit::Capacitance{};
  }

  /**
   * @brief Returns the parameters.
   * @return The capacitance and the battery resistance.
   */
  [[nodiscard]] constexpr const DcLinkParameters& Parameters() const noexcept { return parameters_; }

  /** @brief Charges the capacitor to the battery voltage and closes the contactor; LiPo: the start charge
   * again. */
  constexpr void Reset() noexcept {
    if (HasCells()) {
      state_of_charge_ = parameters_.state_of_charge;
      pending_charge_ = Charge{};
      battery_voltage_ = CellsVoltage();
    }
    voltage_ = battery_voltage_;
    battery_current_ = {};
    contactor_closed_ = true;
  }

  /**
   * @brief Sets the open-circuit voltage of the battery.
   *
   * The ideal source follows at once; the capacitor follows through the
   * battery resistance while the contactor is closed.
   *
   * @param voltage Battery voltage; non-positive values are ignored.
   */
  constexpr void SetBatteryVoltage(unit::Voltage voltage) noexcept {
    if (voltage <= unit::Voltage{} || HasCells()) {
      return;
    }
    battery_voltage_ = voltage;
    if (Ideal()) {
      voltage_ = voltage;
    }
  }

  /**
   * @brief Returns the open-circuit voltage of the battery.
   * @return The battery voltage.
   */
  [[nodiscard]] constexpr unit::Voltage BatteryVoltage() const noexcept { return battery_voltage_; }

  /**
   * @brief Returns whether the battery is made of LiPo cells with a state of charge.
   * @return `true` with DcLinkParameters::lipo_cells set.
   */
  [[nodiscard]] constexpr bool HasCells() const noexcept { return parameters_.lipo_cells > 0U; }

  /**
   * @brief Sets the state of charge of the LiPo battery; ignored without cells.
   * @param state_of_charge 0 (empty) to 1 (full); clamped.
   */
  constexpr void SetStateOfCharge(const unit::Ratio state_of_charge) noexcept {
    if (!HasCells()) {
      return;
    }
    state_of_charge_ = state_of_charge.Clamp(unit::Ratio{}, 1.0_ratio);
    pending_charge_ = Charge{};
    battery_voltage_ = CellsVoltage();
    if (Ideal()) {
      voltage_ = battery_voltage_;
    }
  }

  /**
   * @brief Returns the state of charge of the LiPo battery.
   * @return 0 (empty) to 1 (full); the start value without cells.
   */
  [[nodiscard]] constexpr unit::Ratio StateOfCharge() const noexcept { return state_of_charge_; }

  /**
   * @brief Opens or closes the contactor between the battery and the capacitor.
   * @param closed `false` leaves the capacitor alone with the inverter.
   */
  constexpr void SetContactorClosed(bool closed) noexcept { contactor_closed_ = closed; }

  /**
   * @brief Returns whether the contactor is closed.
   * @return `true` while the battery is connected.
   */
  [[nodiscard]] constexpr bool ContactorClosed() const noexcept { return contactor_closed_; }

  /**
   * @brief Advances the DC link by one step.
   * @param inverter_current Mean current the inverter takes from the DC link over the step.
   * @param time_step Step size; must be positive.
   */
  constexpr void Step(unit::Current inverter_current, unit::Time time_step) noexcept {
    if (Ideal()) {
      voltage_ = battery_voltage_;
      battery_current_ = inverter_current;
      Discharge(time_step);
      return;
    }
    const auto kCapacitiveConductance = parameters_.capacitance / time_step;
    if (contactor_closed_) {
      const auto kBatteryConductance = 1.0F / parameters_.battery_resistance;
      voltage_ = ((kCapacitiveConductance * voltage_) + (kBatteryConductance * battery_voltage_) -
                  inverter_current) /
                 (kCapacitiveConductance + kBatteryConductance);
      battery_current_ = (battery_voltage_ - voltage_) * kBatteryConductance;
    } else {
      voltage_ = voltage_ - (inverter_current / kCapacitiveConductance);
      battery_current_ = {};
    }
    if (voltage_ < unit::Voltage{}) {
      voltage_ = {};
    }
    Discharge(time_step);
  }

  /**
   * @brief Returns the DC-link voltage at the end of the last step.
   * @return The capacitor voltage, or the battery voltage of the ideal source.
   */
  [[nodiscard]] constexpr unit::Voltage Voltage() const noexcept { return voltage_; }

  /**
   * @brief Returns the battery current of the last step.
   * @return The current out of the battery; negative while it is charged.
   */
  [[nodiscard]] constexpr unit::Current BatteryCurrent() const noexcept { return battery_current_; }

 private:
  /// Open-circuit voltage of the LiPo cells at the present state of charge.
  [[nodiscard]] constexpr unit::Voltage CellsVoltage() const noexcept {
    return LipoCellVoltage(state_of_charge_) * static_cast<float>(parameters_.lipo_cells);
  }

  /// The battery current of the step moves the state of charge of the LiPo cells.
  ///
  /// The charge of one step is about 1e-8 of the capacity, below the float
  /// resolution of a state of charge near 1: the steps add up in
  /// pending_charge_ and move the state of charge once they reach 1e-5 of it.
  constexpr void Discharge(const unit::Time time_step) noexcept {
    if (!HasCells()) {
      return;
    }
    pending_charge_ += battery_current_ * time_step;
    if (!(unit::Abs(pending_charge_) > parameters_.capacity * 1e-5F)) {
      return;
    }
    state_of_charge_ =
        (state_of_charge_ - (pending_charge_ / parameters_.capacity)).Clamp(unit::Ratio{}, 1.0_ratio);
    pending_charge_ = Charge{};
    battery_voltage_ = CellsVoltage();
  }

  /// Capacitance and battery resistance.
  DcLinkParameters parameters_;
  /// Open-circuit voltage of the battery.
  unit::Voltage battery_voltage_{48.0_V};
  /// Capacitor voltage (the DC link).
  unit::Voltage voltage_{48.0_V};
  /// Battery current of the last step.
  unit::Current battery_current_;
  /// Contactor state.
  bool contactor_closed_{true};
  /// State of charge of the LiPo cells.
  unit::Ratio state_of_charge_{1.0_ratio};
  /// Charge taken since the last update of the state of charge.
  Charge pending_charge_;
};

}  // namespace unimoc::sim
