/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file ebike_registers.cpp
 *    @brief The e-bike registers of the VDC (`unimoc.vehicle.ebike.*`).
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#include "ebike_registers.hpp"
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include "cyphal/cyphal_interface.hpp"

namespace unimoc::vdc {

namespace {

enum class Register : uint8_t {
  kPulsesPerRev,
  kWheelCircumference,
  kGearRatio,
  kBatteryCells,
  kNominalVoltage,
  kGain1,
  kGain2,
  kGain3,
  kGain4,
  kGain5,
  kPowerScale,
  kMaxRatio,
  kTorqueRatio,
  kTorqueDeadband,
  kMinCadence,
  kSpeedTaper,
  kRiseTime,
  kFallTime,
  kEngageHold,
  kRearmTime,
  kDisplayTimeout,
  kTorqueOffset,
  kCount,
};

constexpr std::array<std::string_view, static_cast<std::size_t>(Register::kCount)> kNames{
    cyphal::reg::kVehicleEbikePulsesPerRev,   cyphal::reg::kVehicleEbikeWheelCircumference,
    cyphal::reg::kVehicleEbikeGearRatio,      cyphal::reg::kVehicleEbikeBatteryCells,
    cyphal::reg::kVehicleEbikeNominalVoltage, cyphal::reg::kVehicleEbikeGain1,
    cyphal::reg::kVehicleEbikeGain2,          cyphal::reg::kVehicleEbikeGain3,
    cyphal::reg::kVehicleEbikeGain4,          cyphal::reg::kVehicleEbikeGain5,
    cyphal::reg::kVehicleEbikePowerScale,     cyphal::reg::kVehicleEbikeMaxRatio,
    cyphal::reg::kVehicleEbikeTorqueRatio,    cyphal::reg::kVehicleEbikeTorqueDeadband,
    cyphal::reg::kVehicleEbikeMinCadence,     cyphal::reg::kVehicleEbikeSpeedTaper,
    cyphal::reg::kVehicleEbikeRiseTime,       cyphal::reg::kVehicleEbikeFallTime,
    cyphal::reg::kVehicleEbikeEngageHold,     cyphal::reg::kVehicleEbikeRearmTime,
    cyphal::reg::kVehicleEbikeDisplayTimeout, cyphal::reg::kVehicleEbikeTorqueOffset,
};

using cyphal::RegisterEffect;
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr RegisterEffect kNow = RegisterEffect::kImmediate;

constexpr std::array<cyphal::RegisterDescription, static_cast<std::size_t>(Register::kCount)> kDescriptions{{
    {{}, 2.0F, 64.0F, kNow, "Cadence pulses per crank revolution"},
    {"m", 0.5F, 4.0F, kNow, "Rolling circumference of the wheel; the display wheel size has to match"},
    {{}, 0.01F, 100.0F, kNow, "Revolutions of the drive's wheel speed per wheel revolution (1: hub motor)"},
    {{}, 1.0F, 30.0F, kNow, "Series cells of the battery (battery bars of the display)"},
    {"V", 1.0F, 255.0F, kNow, "Nominal battery voltage of the display (24, 36, 48)"},
    {{}, 0.0F, 20.0F, kNow, "Assist ratio (motor / pedal power) of level 1"},
    {{}, 0.0F, 20.0F, kNow, "Assist ratio of level 2"},
    {{}, 0.0F, 20.0F, kNow, "Assist ratio of level 3"},
    {{}, 0.0F, 20.0F, kNow, "Assist ratio of level 4"},
    {{}, 0.0F, 20.0F, kNow, "Assist ratio of level 5 (also 6 and 7)"},
    {"W", 1.0F, kInf, kNow, "The assist ratio grows with exp(pedal power / power_scale)"},
    {{}, 0.0F, 20.0F, kNow, "Upper limit of the total assist ratio"},
    {{}, 0.0F, 20.0F, kNow, "Motor torque per pedal torque at a standing motor"},
    {"N m", 0.0F, kInf, kNow, "Pedal torque below which there is no assist"},
    {"rad/s", 0.0F, kInf, kNow, "Crank speed below which there is no assist"},
    {"rad/s", 0.001F, kInf, kNow, "Wheel speed range over which the assist fades out below the speed limit"},
    {"s", 0.001F, kInf, kNow, "Time to ramp the assist torque up to the limit"},
    {"s", 0.001F, kInf, kNow, "Time to ramp the assist torque down to zero"},
    {"s", 0.0F, kInf, kNow, "The drives stay engaged this long after the assist ended"},
    {"s", 0.0F, kInf, kNow, "After a fault the pedals stand still this long before the drives engage again"},
    {"s", 0.001F, kInf, kNow, "Without a display request for this long the display counts as lost"},
    {"N m", -10.0F, 10.0F, kNow, "Torque sensor reading at zero load: start value of the learned offset"},
}};

/// A finite number of a register value within the limits of its description.
[[nodiscard]] std::optional<float> GetBounded(const cyphal::RegisterValue& value,
                                              const cyphal::RegisterDescription& description) noexcept {
  const std::optional<float> kNumber = cyphal::GetNumber(value);
  if (!kNumber.has_value() || !std::isfinite(*kNumber) || *kNumber < description.minimum ||
      *kNumber > description.maximum) {
    return std::nullopt;
  }
  return kNumber;
}

/// The register of a whole number (pulses, cells, voltage).
[[nodiscard]] bool IsWholeNumber(const Register reg) noexcept {
  return reg == Register::kPulsesPerRev || reg == Register::kBatteryCells || reg == Register::kNominalVoltage;
}

/// The assist ratio of a gain register; levels 6 and 7 follow level 5.
[[nodiscard]] std::size_t LevelOf(const Register reg) noexcept {
  return 1U + static_cast<std::size_t>(reg) - static_cast<std::size_t>(Register::kGain1);
}

}  // namespace

std::size_t EbikeRegisters::Count() const noexcept { return kNames.size(); }

std::string_view EbikeRegisters::Name(const std::size_t index) const noexcept {
  return (index < kNames.size()) ? kNames[index] : std::string_view{};
}

cyphal::RegisterDescription EbikeRegisters::Describe(const std::size_t index) const noexcept {
  return (index < kDescriptions.size()) ? kDescriptions[index] : cyphal::RegisterDescription{};
}

cyphal::RegisterFlags EbikeRegisters::Read(const std::size_t index,
                                           cyphal::RegisterValue& value) const noexcept {
  constexpr cyphal::RegisterFlags kWritable{true, false};
  const ebike::EbikeParameters& parameters = parameters_;
  const auto kReg = static_cast<Register>(index);
  switch (kReg) {
    case Register::kPulsesPerRev:
      cyphal::SetNatural8(value, parameters.pedal.pulses_per_rev);
      return kWritable;
    case Register::kWheelCircumference:
      cyphal::SetReal32(value, parameters.wheel_circumference_m);
      return kWritable;
    case Register::kGearRatio:
      cyphal::SetReal32(value, parameters.gear_ratio);
      return kWritable;
    case Register::kBatteryCells:
      cyphal::SetNatural8(value, parameters.battery_cells);
      return kWritable;
    case Register::kNominalVoltage:
      cyphal::SetNatural8(value, parameters.nominal_voltage);
      return kWritable;
    case Register::kGain1:
    case Register::kGain2:
    case Register::kGain3:
    case Register::kGain4:
    case Register::kGain5:
      cyphal::SetReal32(value, parameters.assist.level_gain[LevelOf(kReg)].Value());
      return kWritable;
    case Register::kPowerScale:
      cyphal::SetReal32(value, parameters.assist.power_scale.Value());
      return kWritable;
    case Register::kMaxRatio:
      cyphal::SetReal32(value, parameters.assist.max_ratio.Value());
      return kWritable;
    case Register::kTorqueRatio:
      cyphal::SetReal32(value, parameters.assist.torque_ratio.Value());
      return kWritable;
    case Register::kTorqueDeadband:
      cyphal::SetReal32(value, parameters.assist.torque_deadband.Value());
      return kWritable;
    case Register::kMinCadence:
      cyphal::SetReal32(value, parameters.assist.min_cadence.Value());
      return kWritable;
    case Register::kSpeedTaper:
      cyphal::SetReal32(value, parameters.assist.speed_taper.Value());
      return kWritable;
    case Register::kRiseTime:
      cyphal::SetReal32(value, parameters.assist.rise_time.Value());
      return kWritable;
    case Register::kFallTime:
      cyphal::SetReal32(value, parameters.assist.fall_time.Value());
      return kWritable;
    case Register::kEngageHold:
      cyphal::SetReal32(value, parameters.engage_hold.Value());
      return kWritable;
    case Register::kRearmTime:
      cyphal::SetReal32(value, parameters.rearm_pedal_stop.Value());
      return kWritable;
    case Register::kDisplayTimeout:
      cyphal::SetReal32(value, parameters.display_timeout.Value());
      return kWritable;
    case Register::kTorqueOffset:
      cyphal::SetReal32(value, parameters.pedal.zero_offset.Value());
      return kWritable;
    case Register::kCount:
      break;
  }
  cyphal::SetEmpty(value);
  return {false, false};
}

cyphal::RegisterWriteResult EbikeRegisters::Write(const std::size_t index,
                                                  const cyphal::RegisterValue& value) noexcept {
  if (index >= kNames.size()) {
    return cyphal::RegisterWriteResult::kReadOnly;
  }
  const auto kReg = static_cast<Register>(index);
  const std::optional<float> kNumber = GetBounded(value, kDescriptions[index]);
  if (!kNumber.has_value() || (IsWholeNumber(kReg) && std::nearbyint(*kNumber) != *kNumber)) {
    return cyphal::RegisterWriteResult::kOutOfRange;
  }
  const float kValue = *kNumber;
  ebike::EbikeParameters& parameters = parameters_;
  switch (kReg) {
    case Register::kPulsesPerRev:
      parameters.pedal.pulses_per_rev = static_cast<uint8_t>(kValue);
      break;
    case Register::kWheelCircumference:
      parameters.wheel_circumference_m = kValue;
      break;
    case Register::kGearRatio:
      parameters.gear_ratio = kValue;
      break;
    case Register::kBatteryCells:
      parameters.battery_cells = static_cast<uint8_t>(kValue);
      break;
    case Register::kNominalVoltage:
      parameters.nominal_voltage = static_cast<uint8_t>(kValue);
      break;
    case Register::kGain1:
    case Register::kGain2:
    case Register::kGain3:
    case Register::kGain4:
      parameters.assist.level_gain[LevelOf(kReg)] = unit::Ratio{kValue};
      break;
    case Register::kGain5:
      // Levels 5 to 7 of the display share the last gain.
      for (std::size_t level = LevelOf(kReg); level < parameters.assist.level_gain.size(); ++level) {
        parameters.assist.level_gain[level] = unit::Ratio{kValue};
      }
      break;
    case Register::kPowerScale:
      parameters.assist.power_scale = unit::Power{kValue};
      break;
    case Register::kMaxRatio:
      parameters.assist.max_ratio = unit::Ratio{kValue};
      break;
    case Register::kTorqueRatio:
      parameters.assist.torque_ratio = unit::Ratio{kValue};
      break;
    case Register::kTorqueDeadband:
      parameters.assist.torque_deadband = unit::Torque{kValue};
      break;
    case Register::kMinCadence:
      parameters.assist.min_cadence = unit::AngularVelocity{kValue};
      break;
    case Register::kSpeedTaper:
      parameters.assist.speed_taper = unit::AngularVelocity{kValue};
      break;
    case Register::kRiseTime:
      parameters.assist.rise_time = unit::Time{kValue};
      break;
    case Register::kFallTime:
      parameters.assist.fall_time = unit::Time{kValue};
      break;
    case Register::kEngageHold:
      parameters.engage_hold = unit::Time{kValue};
      break;
    case Register::kRearmTime:
      parameters.rearm_pedal_stop = unit::Time{kValue};
      break;
    case Register::kDisplayTimeout:
      parameters.display_timeout = unit::Time{kValue};
      break;
    case Register::kTorqueOffset:
      parameters.pedal.zero_offset = unit::Torque{kValue};
      break;
    case Register::kCount:
      return cyphal::RegisterWriteResult::kReadOnly;
  }
  control_->Configure(parameters_);
  return cyphal::RegisterWriteResult::kAccepted;
}

}  // namespace unimoc::vdc
