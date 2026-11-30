/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file cyphal_platform.cpp
 *    @brief Cyphal platform part of the native_sim drive.
 *
 *    - A serial-line CAN interface on a pseudo terminal (slcan_media.hpp)
 *      next to the SocketCAN interface, for hosts without vcan.
 *    - Registers of the simulated plant (`unimoc.sim.*`, volatile): shaft
 *      mode, imposed speed, load torque, DC-link voltage, external enable,
 *      and whether the plant follows the motor settings; the board inputs
 *      (power board detect, gate supply, accelerator, brake; sim_board.hpp).
 *    - The plant state (unimoc.sim.Plant.0.1) on `uavcan.pub.sim_plant.id`
 *      at the telemetry rate, to compare with the controller's estimates.
 *    - With the e-bike (CONFIG_UNIMOC_EBIKE): the simulated rider and display
 *      (`unimoc.sim.pedal_*`, `unimoc.sim.display_*`, volatile).
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */

#include "cyphal_platform.hpp"
#include <posix_board_if.h>
#include <unimoc/sim/Plant_0_1.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <string_view>
#include <tuple>
#include "current_control_runtime.hpp"
#include "cyphal/file_service.hpp"
#include "cyphal/register_value.hpp"
#include "drive_node.hpp"
#include "power_stage_interface.hpp"
#include "register_file.hpp"
#include "sim_board.hpp"
#include "sim_cmdline.h"
#include "sim_control.hpp"
#include "sim_ebike.hpp"
#include "sim_excitation.hpp"
#include "slcan_ports.hpp"

LOG_MODULE_DECLARE(unimoc_cyphal, CONFIG_UNIMOC_LOG_LEVEL);

namespace unimoc::hardware {

namespace {

using unit::operator""_Nm;
using unit::operator""_rad_per_s;
using unit::operator""_V;
using unit::operator""_A;
using unit::operator""_s;
using unit::operator""_ratio;
using cyphal::RegisterFlags;
using cyphal::RegisterValue;
using cyphal::RegisterWriteResult;
using unit::Voltage;

/// Volatile state of the simulated plant that the registers set.
struct PlantInputs {
  ::unimoc::sim::ShaftMode shaft_mode{::unimoc::sim::ShaftMode::kFree};
  float imposed_speed{0.0F};  ///< Mechanical speed in ShaftMode::kImposedSpeed [rad/s].
  float load_torque{0.0F};    ///< Load torque [N m]; positive opposes positive rotation.
  float dc_link_voltage{48.0F};
  float dc_link_capacitance{0.0F};  ///< [F]; 0: the ideal source.
  float battery_resistance{0.05F};  ///< [Ohm], with a DC-link capacitor.
  uint8_t battery_cells{0U};        ///< LiPo cells in series; 0: fixed battery voltage.
  float battery_capacity{3.0F};     ///< [Ah] of the LiPo battery.
  bool motor_heating{false};        ///< The winding heats, R_s follows (sim::MotorThermalParameters).
  float dead_time{0.0F};            ///< Dead time of the bridge [s]; 0: ideal.
  /// Thermal network of the simulated motor: C_w, C_s [J/K], R_ws, R_sa [K/W].
  float thermal_c_winding{150.0F};
  float thermal_c_stator{1500.0F};
  float thermal_r_winding{0.4F};
  float thermal_r_stator{0.8F};
  bool contactor_closed{true};
  bool external_enable{true};
  bool follow_settings{true};
};

PlantInputs g_inputs;
settings::NvmSettings g_applied_settings{};  ///< The settings the controller last started with.
cyphal::Publisher g_plant_publisher{cyphal::kPubSimPlant, cyphal::Priority::kHigh, 0U};
uint64_t g_plant_period_us = 0U;
uint64_t g_next_plant_us = 0U;

/// Applies the cached inputs to the plant; the cycle timer is held off meanwhile.
void ApplyInputs() noexcept {
  const unsigned int kKey = irq_lock();
  auto& plant = sim::Plant();
  plant.SetShaftMode(g_inputs.shaft_mode, unit::AngularVelocity{g_inputs.imposed_speed});
  // The field voltage stays with the simulated excitation module (sim_excitation.hpp).
  plant.SetInput(
      ::unimoc::sim::SimulationInput{unit::Torque{g_inputs.load_torque}, plant.Input().field_voltage});
  plant.SetDcLinkVoltage(unit::Voltage{g_inputs.dc_link_voltage});
  plant.SetContactorClosed(g_inputs.contactor_closed);
  irq_unlock(kKey);
  sim::SetExternalEnable(g_inputs.external_enable);
}

/// The DC link, the dead time and the motor heating of the registers on top of the given plant parameters.
::unimoc::sim::SimulationParameters WithPlantInputs(::unimoc::sim::SimulationParameters parameters) noexcept {
  parameters.thermal.enabled = g_inputs.motor_heating;
  parameters.thermal.network.winding_capacity = unit::HeatCapacity{g_inputs.thermal_c_winding};
  parameters.thermal.network.stator_capacity = unit::HeatCapacity{g_inputs.thermal_c_stator};
  parameters.thermal.network.winding_to_stator = unit::ThermalResistance{g_inputs.thermal_r_winding};
  parameters.thermal.network.stator_to_ambient = unit::ThermalResistance{g_inputs.thermal_r_stator};
  // The plant takes the dead time as a share of the PWM period the controller runs.
  parameters.inverter.dead_time = unit::Ratio{g_inputs.dead_time * g_applied_settings.pwm_frequency.Value()};
  parameters.dc_link_voltage = unit::Voltage{g_inputs.dc_link_voltage};
  parameters.dc_link.capacitance = unit::Capacitance{g_inputs.dc_link_capacitance};
  parameters.dc_link.battery_resistance = unit::Resistance{g_inputs.battery_resistance};
  parameters.dc_link.lipo_cells = g_inputs.battery_cells;
  parameters.dc_link.capacity = (g_inputs.battery_capacity * 3600.0F) * (1.0_A * 1.0_s);
  return parameters;
}

/// Configures the plant with @p parameters (the plant restarts at standstill); the cycle timer is held off.
::unimoc::sim::Status ConfigurePlant(const ::unimoc::sim::SimulationParameters& parameters) noexcept {
  const unsigned int kKey = irq_lock();
  const auto kStatus = sim::Plant().Configure(parameters);
  irq_unlock(kKey);
  return kStatus;
}

enum class SimRegister : uint8_t {
  kShaftMode,
  kImposedSpeed,
  kLoadTorque,
  kDcLinkVoltage,
  kExternalEnable,
  kFollowSettings,
  kPlantId,
  kPlantType,
  kPaused,
  kAdvance,
  kCycleCount,
  kCyclePeriodNs,
  kReset,
  kRunUntil,
  kDcLinkCapacitance,
  kBatteryResistance,
  kContactorClosed,
  kPowerBoard,
  kGateSupply,
  kAccelerator,
  kBrake,
  kMotorHeating,
  kMotorTemperature,
  kMotorSensor,
  kDeadTime,
  kThermalCWinding,
  kThermalCStator,
  kThermalRWinding,
  kThermalRStator,
  kBatteryCells,
  kBatteryCapacity,
  kBatterySoc,
};

/// Most control cycles one write of `unimoc.sim.advance` runs (1 s of virtual time at 16 kHz).
constexpr int64_t kMaxAdvanceCycles = 16000;

constexpr std::array<std::string_view, 32> kNames{
    "unimoc.sim.shaft_mode",
    "unimoc.sim.imposed_speed",
    "unimoc.sim.load_torque",
    "unimoc.sim.dc_link_voltage",
    "unimoc.sim.external_enable",
    "unimoc.sim.plant_follows_settings",
    "uavcan.pub.sim_plant.id",
    "uavcan.pub.sim_plant.type",
    "unimoc.sim.paused",
    "unimoc.sim.advance",
    "unimoc.sim.cycle_count",
    "unimoc.sim.cycle_period_ns",
    "unimoc.sim.reset",
    "unimoc.sim.run_until",
    "unimoc.sim.dc_link_capacitance",
    "unimoc.sim.battery_resistance",
    "unimoc.sim.contactor_closed",
    "unimoc.sim.power_board",
    "unimoc.sim.gate_supply",
    "unimoc.sim.accelerator",
    "unimoc.sim.brake",
    "unimoc.sim.motor_heating",
    "unimoc.sim.motor_temperature",
    "unimoc.sim.motor_sensor",
    "unimoc.sim.dead_time",
    "unimoc.sim.motor_thermal.C_winding",
    "unimoc.sim.motor_thermal.C_stator",
    "unimoc.sim.motor_thermal.R_winding",
    "unimoc.sim.motor_thermal.R_stator",
    "unimoc.sim.battery_cells",
    "unimoc.sim.battery_capacity",
    "unimoc.sim.battery_soc",
};

constexpr float kInf = std::numeric_limits<float>::infinity();
using cyphal::RegisterEffect;
constexpr std::array<cyphal::RegisterDescription, kNames.size()> kDescriptions{{
    {{}, 0.0F, 1.0F, RegisterEffect::kImmediate, "Shaft of the plant: 0 free (load torque), 1 imposed speed"},
    {"rad/s", -kInf, kInf, RegisterEffect::kImmediate, "Mechanical speed of the shaft in imposed-speed mode"},
    {"N m",
     -kInf,
     kInf,
     RegisterEffect::kImmediate,
     "Load torque on the free shaft; positive opposes positive rotation"},
    {"V", 0.0F, kInf, RegisterEffect::kImmediate, "DC-link voltage of the simulated battery"},
    {{},
     -kInf,
     kInf,
     RegisterEffect::kImmediate,
     "External enable of the power stage (the E-stop loop); 0 blocks it"},
    {{},
     -kInf,
     kInf,
     RegisterEffect::kImmediate,
     "1: the simulated motor takes the motor parameters of the settings"},
    {{},
     0.0F,
     65535.0F,
     RegisterEffect::kImmediate,
     "Plant truth subject (unimoc.sim.Plant.0.1); 65535: off"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "DSDL type of the port"},
    {{},
     -kInf,
     kInf,
     RegisterEffect::kImmediate,
     "1 stops the control cycles; the drive's timeouts then follow the virtual time"},
    {"cycles",
     0.0F,
     16000.0F,
     RegisterEffect::kImmediate,
     "Runs this many control cycles of a paused simulation"},
    {"cycles", -kInf, kInf, RegisterEffect::kImmediate, "Control cycles since the start (virtual time)"},
    {"ns", -kInf, kInf, RegisterEffect::kImmediate, "Virtual duration of one control cycle"},
    {{},
     1.0F,
     1.0F,
     RegisterEffect::kImmediate,
     "1: plant to standstill, virtual time 0, controller restarted"},
    {"cycles",
     0.0F,
     kInf,
     RegisterEffect::kImmediate,
     "Runs a paused simulation up to this cycle count (16000 ahead at most); stops early on a trip"},
    {"F",
     0.0F,
     kInf,
     RegisterEffect::kImmediate,
     "DC-link capacitance; 0: ideal source (restarts the plant)"},
    {"Ohm",
     0.0F,
     kInf,
     RegisterEffect::kImmediate,
     "Internal resistance of the simulated battery with a DC-link capacitor (restarts the plant)"},
    {{},
     -kInf,
     kInf,
     RegisterEffect::kImmediate,
     "0 opens the contactor between battery and DC-link capacitor"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "Power board detect (PWR_DET); 0: no power board"},
    {"V", 0.0F, 30.0F, RegisterEffect::kImmediate, "Gate driver supply +12P"},
    {"V", 0.0F, 3.3F, RegisterEffect::kImmediate, "Output of the accelerator (throttle) sensor"},
    {"V", 0.0F, 3.3F, RegisterEffect::kImmediate, "Output of the brake lever sensor"},
    {{},
     -kInf,
     kInf,
     RegisterEffect::kImmediate,
     "1: the simulated winding heats and its resistance follows (restarts the plant)"},
    {"degC",
     -50.0F,
     200.0F,
     RegisterEffect::kImmediate,
     "Winding temperature of the simulated motor (truth); a write sets winding and stator"},
    {{},
     -kInf,
     kInf,
     RegisterEffect::kImmediate,
     "1: a motor temperature sensor reads the stator temperature of the simulated motor"},
    {"s",
     0.0F,
     5e-6F,
     RegisterEffect::kImmediate,
     "Dead time of the simulated bridge; 0: ideal (restarts the plant)"},
    {"J/K",
     0.01F,
     kInf,
     RegisterEffect::kImmediate,
     "Heat capacity of the simulated winding (restarts the plant)"},
    {"J/K",
     0.01F,
     kInf,
     RegisterEffect::kImmediate,
     "Heat capacity of the simulated stator and housing (restarts the plant)"},
    {"K/W",
     1e-3F,
     kInf,
     RegisterEffect::kImmediate,
     "Thermal resistance from the simulated winding to the stator (restarts the plant)"},
    {"K/W",
     1e-3F,
     kInf,
     RegisterEffect::kImmediate,
     "Thermal resistance from the simulated stator to the ambient (restarts the plant)"},
    {"cells",
     0.0F,
     16.0F,
     RegisterEffect::kImmediate,
     "LiPo cells of the simulated battery, the voltage follows the charge; 0: fixed voltage (restarts the "
     "plant)"},
    {"Ah",
     0.01F,
     kInf,
     RegisterEffect::kImmediate,
     "Capacity of the simulated LiPo battery (restarts the plant)"},
    {{},
     0.0F,
     1.0F,
     RegisterEffect::kImmediate,
     "State of charge of the simulated LiPo battery; a write sets it"},
}};

/**
 * @brief Back to the state after the start: plant at standstill, virtual time 0, controller restarted.
 *
 * The plant keeps its configuration and the register inputs (shaft mode,
 * load, DC link). Refused while the power stage is enabled (engaged or a
 * startup run). A paused simulation stays paused.
 */
bool ResetSimulation() noexcept {
  if (kPowerStage.GetState() == PowerStageState::kEnabled) {
    return false;
  }
  kMotors[0].Stop();  // no cycle while the platform and the controller restart
  sim::Reset();
  ApplyInputs();
  return current_control::StartRuntime(g_applied_settings,
                                       kMotors[0],
                                       kSettings.GetSettingsProfile().capabilities.max_phase_current);
}

/// Runs a paused simulation to the cycle count of @p value (unimoc.sim.run_until), before the response.
RegisterWriteResult WriteRunUntil(const RegisterValue& value) noexcept {
  const auto kTarget = cyphal::GetInteger(value);
  const int64_t kNow = sim::CycleCount();
  if (!sim::IsPaused() || !kTarget.has_value() || *kTarget < kNow || *kTarget - kNow > kMaxAdvanceCycles) {
    return RegisterWriteResult::kOutOfRange;
  }
  (void)sim::RunUntil(static_cast<uint32_t>(*kTarget));
  return RegisterWriteResult::kAccepted;
}

/**
 * @brief Changes an input of the plant configuration and restarts the plant; false: refused.
 *
 * Refused while the outputs are released, and when the plant rejects the
 * new configuration (the input keeps its value then).
 *
 * @param change Writes the new value into the plant inputs.
 */
template <typename Change>
bool WritePlantInput(const Change& change) noexcept {
  if (kPowerStage.GetState() == PowerStageState::kEnabled) {
    return false;
  }
  const PlantInputs kPrevious = g_inputs;
  change(g_inputs);
  if (ConfigurePlant(WithPlantInputs(sim::Plant().Parameters())) != ::unimoc::sim::Status::kOk) {
    g_inputs = kPrevious;
    return false;
  }
  return true;
}

/// Sets the DC-link capacitance or the battery resistance and restarts the plant; false: refused.
bool WriteDcLink(const bool capacitance, const float value) noexcept {
  if (value < 0.0F || (!capacitance && value == 0.0F)) {
    return false;
  }
  return WritePlantInput([capacitance, value](PlantInputs& inputs) {
    (capacitance ? inputs.dc_link_capacitance : inputs.battery_resistance) = value;
  });
}

/// Writes a register of the simulated LiPo battery: cells and capacity restart the plant, the charge does
/// not.
RegisterWriteResult WriteBattery(const SimRegister which, const float value) noexcept {
  switch (which) {
    case SimRegister::kBatteryCells:
      if (value < 0.0F || value > 16.0F || value != std::floor(value)) {
        return RegisterWriteResult::kOutOfRange;
      }
      return WritePlantInput(
                 [value](PlantInputs& inputs) { inputs.battery_cells = static_cast<uint8_t>(value); })
                 ? RegisterWriteResult::kAccepted
                 : RegisterWriteResult::kOutOfRange;
    case SimRegister::kBatteryCapacity:
      if (!(value >= 0.01F)) {
        return RegisterWriteResult::kOutOfRange;
      }
      return WritePlantInput([value](PlantInputs& inputs) { inputs.battery_capacity = value; })
                 ? RegisterWriteResult::kAccepted
                 : RegisterWriteResult::kOutOfRange;
    default: {
      if (value < 0.0F || value > 1.0F) {
        return RegisterWriteResult::kOutOfRange;
      }
      const unsigned int kKey = irq_lock();
      sim::Plant().SetBatteryStateOfCharge(value * 1.0_ratio);
      irq_unlock(kKey);
      return RegisterWriteResult::kAccepted;
    }
  }
}

/// Switches the heating of the simulated winding and restarts the plant; false: refused.
bool WriteMotorHeating(const bool heating) noexcept {
  return WritePlantInput([heating](PlantInputs& inputs) { inputs.motor_heating = heating; });
}

/// The plant input of a register that sets a float of the plant configuration; nullptr for another register.
float* PlantFloat(const SimRegister which, PlantInputs& inputs) noexcept {
  switch (which) {
    case SimRegister::kDeadTime:
      return &inputs.dead_time;
    case SimRegister::kThermalCWinding:
      return &inputs.thermal_c_winding;
    case SimRegister::kThermalCStator:
      return &inputs.thermal_c_stator;
    case SimRegister::kThermalRWinding:
      return &inputs.thermal_r_winding;
    case SimRegister::kThermalRStator:
      return &inputs.thermal_r_stator;
    default:
      return nullptr;
  }
}

/// Writes the dead time or a parameter of the thermal network within its limits; the plant restarts.
RegisterWriteResult WritePlantFloat(const SimRegister which, const float value) noexcept {
  const cyphal::RegisterDescription& limits = kDescriptions[static_cast<std::size_t>(which)];
  if (value < limits.minimum || value > limits.maximum) {
    return RegisterWriteResult::kOutOfRange;
  }
  const bool kAccepted =
      WritePlantInput([which, value](PlantInputs& inputs) { *PlantFloat(which, inputs) = value; });
  return kAccepted ? RegisterWriteResult::kAccepted : RegisterWriteResult::kOutOfRange;
}

/// Sets winding and stator of the simulated motor to one temperature [°C].
RegisterWriteResult WriteMotorTemperature(const float value) noexcept {
  const cyphal::RegisterDescription& limits =
      kDescriptions[static_cast<std::size_t>(SimRegister::kMotorTemperature)];
  if (value < limits.minimum || value > limits.maximum) {
    return RegisterWriteResult::kOutOfRange;
  }
  const unsigned int kKey = irq_lock();
  sim::Plant().SetMotorTemperature(unit::Temperature{value});
  irq_unlock(kKey);
  return RegisterWriteResult::kAccepted;
}

/// Sets one of the simulated board inputs; the voltages within the limits of their descriptions.
RegisterWriteResult WriteBoardInput(const SimRegister which, const float value) noexcept {
  const cyphal::RegisterDescription& limits = kDescriptions[static_cast<std::size_t>(which)];
  if (value < limits.minimum || value > limits.maximum) {
    return RegisterWriteResult::kOutOfRange;
  }
  BoardInputs inputs = sim::SimBoardInputs();
  const Voltage kVoltage = 1.0_V * value;
  switch (which) {
    case SimRegister::kPowerBoard:
      inputs.power_board = value != 0.0F;
      break;
    case SimRegister::kGateSupply:
      inputs.gate_supply = kVoltage;
      break;
    case SimRegister::kAccelerator:
      inputs.accelerator = kVoltage;
      break;
    default:
      inputs.brake = kVoltage;
      break;
  }
  sim::SetBoardInputs(inputs);
  return RegisterWriteResult::kAccepted;
}

/// Registers of the simulated plant; not persistent, the plant starts from the defaults.
class SimRegisters final : public cyphal::RegisterProvider {
 public:
  [[nodiscard]] std::size_t Count() const noexcept override { return kNames.size(); }

  [[nodiscard]] std::string_view Name(const std::size_t index) const noexcept override {
    return index < kNames.size() ? kNames[index] : std::string_view{};
  }

  [[nodiscard]] cyphal::RegisterDescription Describe(const std::size_t index) const noexcept override {
    return index < kDescriptions.size() ? kDescriptions[index] : cyphal::RegisterDescription{};
  }

  [[nodiscard]] RegisterFlags Read(const std::size_t index, RegisterValue& value) const noexcept override {
    switch (static_cast<SimRegister>(index)) {
      case SimRegister::kShaftMode:
        cyphal::SetNatural8(value, static_cast<uint8_t>(g_inputs.shaft_mode));
        break;
      case SimRegister::kImposedSpeed:
        cyphal::SetReal32(value, g_inputs.imposed_speed);
        break;
      case SimRegister::kLoadTorque:
        cyphal::SetReal32(value, g_inputs.load_torque);
        break;
      case SimRegister::kDcLinkVoltage:
        cyphal::SetReal32(value, g_inputs.dc_link_voltage);
        break;
      case SimRegister::kExternalEnable:
        cyphal::SetBit(value, g_inputs.external_enable);
        break;
      case SimRegister::kFollowSettings:
        cyphal::SetBit(value, g_inputs.follow_settings);
        break;
      case SimRegister::kPlantId:
        cyphal::SetNatural16(value, g_plant_publisher.port_id);
        break;
      case SimRegister::kPlantType:
        cyphal::SetString(value, "unimoc.sim.Plant.0.1");
        return {false, false};
      case SimRegister::kPaused:
        cyphal::SetBit(value, sim::IsPaused());
        break;
      case SimRegister::kAdvance:
        cyphal::SetNatural32(value, 0U);  // write only: the cycles to run
        break;
      case SimRegister::kCycleCount:
        cyphal::SetNatural32(value, sim::CycleCount());
        return {false, false};
      case SimRegister::kCyclePeriodNs:
        cyphal::SetNatural32(value, static_cast<uint32_t>(sim::CyclePeriodNs()));
        return {false, false};
      case SimRegister::kReset:
        cyphal::SetNatural8(value, 0U);  // write 1: reset
        break;
      case SimRegister::kRunUntil:
        cyphal::SetNatural32(value, sim::CycleCount());  // write: the cycle count to run to
        break;
      case SimRegister::kDcLinkCapacitance:
        cyphal::SetReal32(value, g_inputs.dc_link_capacitance);
        break;
      case SimRegister::kBatteryResistance:
        cyphal::SetReal32(value, g_inputs.battery_resistance);
        break;
      case SimRegister::kContactorClosed:
        cyphal::SetBit(value, g_inputs.contactor_closed);
        break;
      case SimRegister::kPowerBoard:
        cyphal::SetBit(value, sim::SimBoardInputs().power_board.value_or(false));
        break;
      case SimRegister::kGateSupply:
        cyphal::SetReal32(value, sim::SimBoardInputs().gate_supply.value_or(Voltage{}).Value());
        break;
      case SimRegister::kAccelerator:
        cyphal::SetReal32(value, sim::SimBoardInputs().accelerator.value_or(Voltage{}).Value());
        break;
      case SimRegister::kBrake:
        cyphal::SetReal32(value, sim::SimBoardInputs().brake.value_or(Voltage{}).Value());
        break;
      case SimRegister::kMotorHeating:
        cyphal::SetBit(value, g_inputs.motor_heating);
        break;
      case SimRegister::kMotorTemperature:
        cyphal::SetReal32(value, sim::Plant().Output().winding_temperature.Value());
        break;
      case SimRegister::kMotorSensor:
        cyphal::SetBit(value, sim::MotorSensor());
        break;
      case SimRegister::kDeadTime:
      case SimRegister::kThermalCWinding:
      case SimRegister::kThermalCStator:
      case SimRegister::kThermalRWinding:
      case SimRegister::kThermalRStator:
        cyphal::SetReal32(value, *PlantFloat(static_cast<SimRegister>(index), g_inputs));
        break;
      case SimRegister::kBatteryCells:
        cyphal::SetNatural8(value, g_inputs.battery_cells);
        break;
      case SimRegister::kBatteryCapacity:
        cyphal::SetReal32(value, g_inputs.battery_capacity);
        break;
      case SimRegister::kBatterySoc:
        cyphal::SetReal32(value, sim::Plant().BatteryStateOfCharge().Value());
        break;
    }
    return {true, false};
  }

  [[nodiscard]] RegisterWriteResult Write(const std::size_t index,
                                          const RegisterValue& value) noexcept override {
    const auto kNumber = cyphal::GetNumber(value);
    if (!kNumber.has_value()) {
      return RegisterWriteResult::kTypeMismatch;
    }
    const float kValue = *kNumber;
    if (!std::isfinite(kValue)) {
      return RegisterWriteResult::kOutOfRange;
    }
    switch (static_cast<SimRegister>(index)) {
      case SimRegister::kShaftMode:
        if (kValue != 0.0F && kValue != 1.0F) {
          return RegisterWriteResult::kOutOfRange;
        }
        g_inputs.shaft_mode =
            (kValue == 0.0F) ? ::unimoc::sim::ShaftMode::kFree : ::unimoc::sim::ShaftMode::kImposedSpeed;
        break;
      case SimRegister::kImposedSpeed:
        g_inputs.imposed_speed = kValue;
        break;
      case SimRegister::kLoadTorque:
        g_inputs.load_torque = kValue;
        break;
      case SimRegister::kDcLinkVoltage:
        if (kValue <= 0.0F) {
          return RegisterWriteResult::kOutOfRange;
        }
        g_inputs.dc_link_voltage = kValue;
        break;
      case SimRegister::kExternalEnable:
        g_inputs.external_enable = kValue != 0.0F;
        break;
      case SimRegister::kFollowSettings:
        g_inputs.follow_settings = kValue != 0.0F;
        return RegisterWriteResult::kAccepted;
      case SimRegister::kPlantId: {
        const auto kId = cyphal::GetInteger(value);
        if (!kId.has_value() || (*kId > 8191 && *kId != cyphal::kUnsetPortId) || *kId < 0) {
          return RegisterWriteResult::kOutOfRange;
        }
        g_plant_publisher.port_id = static_cast<uint16_t>(*kId);
        return RegisterWriteResult::kAccepted;
      }
      case SimRegister::kPlantType:
      case SimRegister::kCycleCount:
      case SimRegister::kCyclePeriodNs:
        return RegisterWriteResult::kReadOnly;
      case SimRegister::kPaused:
        sim::SetPaused(kValue != 0.0F);
        return RegisterWriteResult::kAccepted;
      case SimRegister::kAdvance: {
        // Runs the cycles before the response, in the Cyphal thread.
        const auto kCycles = cyphal::GetInteger(value);
        if (!sim::IsPaused() || !kCycles.has_value() || *kCycles < 0 || *kCycles > kMaxAdvanceCycles) {
          return RegisterWriteResult::kOutOfRange;
        }
        sim::AdvanceCycles(static_cast<uint32_t>(*kCycles));
        return RegisterWriteResult::kAccepted;
      }
      case SimRegister::kReset:
        if (kValue != 1.0F || !ResetSimulation()) {
          return RegisterWriteResult::kOutOfRange;
        }
        return RegisterWriteResult::kAccepted;
      case SimRegister::kRunUntil:
        return WriteRunUntil(value);
      case SimRegister::kDcLinkCapacitance:
      case SimRegister::kBatteryResistance:
        if (!WriteDcLink(static_cast<SimRegister>(index) == SimRegister::kDcLinkCapacitance, kValue)) {
          return RegisterWriteResult::kOutOfRange;
        }
        break;
      case SimRegister::kContactorClosed:
        g_inputs.contactor_closed = kValue != 0.0F;
        break;
      case SimRegister::kPowerBoard:
      case SimRegister::kGateSupply:
      case SimRegister::kAccelerator:
      case SimRegister::kBrake:
        return WriteBoardInput(static_cast<SimRegister>(index), kValue);
      case SimRegister::kMotorHeating:
        return WriteMotorHeating(kValue != 0.0F) ? RegisterWriteResult::kAccepted
                                                 : RegisterWriteResult::kOutOfRange;
      case SimRegister::kMotorTemperature:
        return WriteMotorTemperature(kValue);
      case SimRegister::kMotorSensor:
        sim::SetMotorSensor(kValue != 0.0F);
        return RegisterWriteResult::kAccepted;
      case SimRegister::kDeadTime:
      case SimRegister::kThermalCWinding:
      case SimRegister::kThermalCStator:
      case SimRegister::kThermalRWinding:
      case SimRegister::kThermalRStator:
        return WritePlantFloat(static_cast<SimRegister>(index), kValue);
      case SimRegister::kBatteryCells:
      case SimRegister::kBatteryCapacity:
      case SimRegister::kBatterySoc:
        return WriteBattery(static_cast<SimRegister>(index), kValue);
    }
    ApplyInputs();
    return RegisterWriteResult::kAccepted;
  }
};

SimRegisters g_registers;

/// Inputs of the simulated rider and display (sim_ebike.hpp) that the registers set.
struct RiderInputs {
  float cadence{0.0F};  ///< Crank speed [rad/s]; 0: the crank stands still.
  float torque{0.0F};   ///< Mean reading of the torque sensor [N m]; at standstill its offset.
  bool display_on{false};
  uint8_t level{0U};
  uint8_t max_speed{25U};  ///< [km/h]
  bool light{false};
};

enum class RiderRegister : uint8_t {
  kCadence,
  kTorque,
  kDisplayOn,
  kLevel,
  kMaxSpeed,
  kLight,
  kFrames,
};

constexpr std::array<std::string_view, 7> kRiderNames{
    "unimoc.sim.pedal_cadence",
    "unimoc.sim.pedal_torque",
    "unimoc.sim.display_on",
    "unimoc.sim.display_level",
    "unimoc.sim.display_max_speed",
    "unimoc.sim.display_light",
    "unimoc.sim.display_frames",
};

constexpr std::array<cyphal::RegisterDescription, kRiderNames.size()> kRiderDescriptions{{
    {"rad/s",
     0.0F,
     100.0F,
     RegisterEffect::kImmediate,
     "Crank speed of the simulated rider; 0: the crank stands still"},
    {"N m",
     -10.0F,
     200.0F,
     RegisterEffect::kImmediate,
     "Mean reading of the simulated torque sensor; at standstill the sensor offset the drive learns"},
    {{},
     -kInf,
     kInf,
     RegisterEffect::kImmediate,
     "1: the simulated display polls the drive; 0: it falls silent"},
    {{}, 0.0F, 7.0F, RegisterEffect::kImmediate, "Assist level the simulated display requests"},
    {"km/h", 10.0F, 63.0F, RegisterEffect::kImmediate, "Speed limit the simulated display requests"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "1: the simulated display asks for the light"},
    {"frames",
     -kInf,
     kInf,
     RegisterEffect::kImmediate,
     "Status frames the drive sent to the simulated display"},
}};

/// Registers of the simulated rider and display; only with the e-bike, not persistent.
class RiderRegisters final : public cyphal::RegisterProvider {
 public:
  [[nodiscard]] std::size_t Count() const noexcept override { return kRiderNames.size(); }

  [[nodiscard]] std::string_view Name(const std::size_t index) const noexcept override {
    return index < kRiderNames.size() ? kRiderNames[index] : std::string_view{};
  }

  [[nodiscard]] cyphal::RegisterDescription Describe(const std::size_t index) const noexcept override {
    return index < kRiderDescriptions.size() ? kRiderDescriptions[index] : cyphal::RegisterDescription{};
  }

  [[nodiscard]] RegisterFlags Read(const std::size_t index, RegisterValue& value) const noexcept override {
    switch (static_cast<RiderRegister>(index)) {
      case RiderRegister::kCadence:
        cyphal::SetReal32(value, inputs_.cadence);
        break;
      case RiderRegister::kTorque:
        cyphal::SetReal32(value, inputs_.torque);
        break;
      case RiderRegister::kDisplayOn:
        cyphal::SetBit(value, inputs_.display_on);
        break;
      case RiderRegister::kLevel:
        cyphal::SetNatural8(value, inputs_.level);
        break;
      case RiderRegister::kMaxSpeed:
        cyphal::SetNatural8(value, inputs_.max_speed);
        break;
      case RiderRegister::kLight:
        cyphal::SetBit(value, inputs_.light);
        break;
      case RiderRegister::kFrames:
        cyphal::SetNatural32(value, sim::DisplayStatusCount());
        return {false, false};
    }
    return {true, false};
  }

  [[nodiscard]] RegisterWriteResult Write(const std::size_t index,
                                          const RegisterValue& value) noexcept override {
    const auto kNumber = cyphal::GetNumber(value);
    if (!kNumber.has_value()) {
      return RegisterWriteResult::kTypeMismatch;
    }
    const float kValue = *kNumber;
    if (!std::isfinite(kValue)) {
      return RegisterWriteResult::kOutOfRange;
    }
    const cyphal::RegisterDescription& limits = kRiderDescriptions[index];
    if (kValue < limits.minimum || kValue > limits.maximum) {
      return RegisterWriteResult::kOutOfRange;
    }
    switch (static_cast<RiderRegister>(index)) {
      case RiderRegister::kCadence:
        inputs_.cadence = kValue;
        break;
      case RiderRegister::kTorque:
        inputs_.torque = kValue;
        break;
      case RiderRegister::kDisplayOn:
        inputs_.display_on = kValue != 0.0F;
        break;
      case RiderRegister::kLevel:
        inputs_.level = static_cast<uint8_t>(kValue);
        break;
      case RiderRegister::kMaxSpeed:
        inputs_.max_speed = static_cast<uint8_t>(kValue);
        break;
      case RiderRegister::kLight:
        inputs_.light = kValue != 0.0F;
        break;
      case RiderRegister::kFrames:
        return RegisterWriteResult::kReadOnly;
    }
    Apply(static_cast<RiderRegister>(index));
    return RegisterWriteResult::kAccepted;
  }

 private:
  void Apply(const RiderRegister changed) const noexcept {
    if (changed == RiderRegister::kCadence || changed == RiderRegister::kTorque) {
      sim::SetPedal(inputs_.cadence * 1.0_rad_per_s, inputs_.torque * 1.0_Nm);
    } else if (inputs_.display_on) {
      sim::SetDisplay(inputs_.level, inputs_.max_speed, inputs_.light);
    } else if (changed == RiderRegister::kDisplayOn) {
      sim::SilenceDisplay();
    }
  }

  RiderInputs inputs_;
};

RiderRegisters g_rider_registers;

std::span<cyphal::CanMedia* const> g_interfaces;

void SetPlantRate(const settings::NvmSettings& settings) noexcept {
  const float kRate = settings.telemetry_rate.Value();
  g_plant_period_us = (kRate > 0.0F) ? static_cast<uint64_t>(1.0e6F / kRate) : 0U;
}

// ----- Firmware update and the register description file (docs/system_plan.md) -----

/// The simulated flash bank 2: 1 MiB of RAM, as the second bank of the STM32H743.
constexpr uint32_t kUpdateBankSize = 1024U * 1024U;
std::array<std::byte, kUpdateBankSize> g_update_bank{};

bool BeginUpdateBank() noexcept {
  g_update_bank.fill(std::byte{0xFF});
  return true;
}

bool WriteUpdateBank(const uint32_t offset, const std::span<const std::byte> data) noexcept {
  if (offset > g_update_bank.size() || data.size() > g_update_bank.size() - offset) {
    return false;
  }
  std::copy(data.begin(), data.end(), g_update_bank.begin() + offset);
  return true;
}

bool ReadUpdateBank(const uint32_t offset, const std::span<std::byte> data) noexcept {
  if (offset > g_update_bank.size() || data.size() > g_update_bank.size() - offset) {
    return false;
  }
  std::copy_n(g_update_bank.begin() + offset, data.size(), data.begin());
  return true;
}

bool FinishUpdateBank() noexcept { return true; }

constexpr cyphal::FirmwareBank kUpdateBank{BeginUpdateBank,
                                           WriteUpdateBank,
                                           FinishUpdateBank,
                                           ReadUpdateBank,
                                           /*activate=*/nullptr,
                                           kUpdateBankSize};

/// Serves the register description file, written into a host temporary file at the start.
class RegisterFileSource final : public cyphal::FileSource {
 public:
  static constexpr std::string_view kPath = "registers.json";

  /// @param file The written file; stays open for the run.
  void SetFile(std::FILE* const file) noexcept { file_ = file; }

  [[nodiscard]] cyphal::FileReadResult Read(const std::string_view path,
                                            const uint64_t offset,
                                            const std::span<std::byte> data) noexcept override {
    if (file_ == nullptr || path != kPath) {
      return {cyphal::file_error::kNotFound, 0U};
    }
    if (std::fseek(file_, static_cast<long>(offset), SEEK_SET) != 0) {
      return {cyphal::file_error::kIoError, 0U};
    }
    const std::size_t kSize = std::fread(data.data(), 1U, data.size(), file_);
    if (std::ferror(file_) != 0) {
      std::clearerr(file_);
      return {cyphal::file_error::kIoError, 0U};
    }
    return {cyphal::file_error::kOk, kSize};
  }

 private:
  std::FILE* file_{nullptr};
};

RegisterFileSource g_register_file;
cyphal::FileServer g_file_server{g_register_file};

}  // namespace

void CyphalPlatformSettingsOverrides(settings::NvmSettings& settings) noexcept {
  // Out-of-range values are passed on, so the validation rejects them with a warning.
  const int32_t kNodeId = UnimocSimNodeIdOption();
  if (kNodeId >= 0) {
    settings.node_id = static_cast<uint8_t>(std::min<int32_t>(kNodeId, std::numeric_limits<uint8_t>::max()));
  }
  const int32_t kWheel = UnimocSimCartWheelOption();
  if (kWheel >= 0) {
    settings.cart_wheel =
        static_cast<uint8_t>(std::min<int32_t>(kWheel, std::numeric_limits<uint8_t>::max()));
  }
}

void CyphalPlatformInit() noexcept { g_interfaces = sim::StartSlcanPorts(); }

std::span<cyphal::CanMedia* const> CyphalPlatformInterfaces() noexcept { return g_interfaces; }

void CyphalPlatformStart(cyphal::CyphalNode& node, const settings::NvmSettings& settings) noexcept {
  (void)node.AddRegisterProvider(g_registers);
  if (IS_ENABLED(CONFIG_UNIMOC_EBIKE)) {
    (void)node.AddRegisterProvider(g_rider_registers);
  }
  (void)node.AddPublisher(g_plant_publisher);
  g_applied_settings = settings;
  SetPlantRate(settings);
  ApplyInputs();
}

void CyphalPlatformReady(cyphal::CyphalNode& node, const cyphal::NodeInfo& info) noexcept {
  const char* const kPath = UnimocSimDescribeRegistersOption();
  if (kPath == nullptr) {
    // F3: the description file of the fresh node over uavcan.file.Read (`registers.json`).
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): open for the run, removed by the host at exit.
    std::FILE* const kFile = std::tmpfile();
    if (kFile == nullptr || !sim::WriteRegisterJson(node, info, kFile) ||
        !node.AddServer(cyphal::port::kFileRead, cyphal::FileServer::kRequestExtent, g_file_server)) {
      LOG_WRN("register description file not served");
      return;
    }
    g_register_file.SetFile(kFile);
    return;
  }
  const bool kWritten = sim::WriteRegisterFile(node, info, kPath);
  if (kWritten) {
    LOG_INF("register description file written: %s", kPath);
  } else {
    LOG_ERR("register description file not written: %s", kPath);
  }
  k_msleep(50);  // let the log thread drain
  posix_exit(kWritten ? 0 : 1);
}

void CyphalPlatformTraceSignals(cymon::Device& device) noexcept {
  const sim::PlantTrace& plant = sim::PlantTraceSignals();
  const std::array<std::tuple<const char*, const char*, const float*>, 9> kSignals{{
      {"sim.i_a", "A", &plant.i_a},
      {"sim.i_b", "A", &plant.i_b},
      {"sim.i_c", "A", &plant.i_c},
      {"sim.i_d", "A", &plant.i_d},
      {"sim.i_q", "A", &plant.i_q},
      {"sim.electrical_angle", "rad", &plant.electrical_angle},
      {"sim.electrical_speed", "rad/s", &plant.electrical_speed},
      {"sim.mechanical_speed", "rad/s", &plant.mechanical_speed},
      {"sim.torque", "N m", &plant.torque},
  }};
  for (const auto& [name, unit, source] : kSignals) {
    if (!device.RegisterVariable(name, unit, source)) {
      LOG_WRN("trace variable %s not registered", name);
    }
  }
}

void CyphalPlatformSpin(cyphal::CyphalNode& node, const uint64_t now_us) noexcept {
  if (g_plant_period_us == 0U || now_us < g_next_plant_us) {
    return;
  }
  g_next_plant_us = now_us + g_plant_period_us;

  const sim::Snapshot kSnapshot = sim::TakeSnapshot();
  const auto& output = kSnapshot.plant;
  constexpr float kTwoPi = 2.0F * std::numbers::pi_v<float>;
  float angle = std::fmod(output.electrical_angle.AbsoluteAngle().Value(), kTwoPi);
  angle = (angle < 0.0F) ? angle + kTwoPi : angle;

  unimoc_sim_Plant_0_1 plant{};
  plant.control_cycles = kSnapshot.cycle_count;
  plant.i_a = output.phase_currents.a.Value();
  plant.i_b = output.phase_currents.b.Value();
  plant.i_c = output.phase_currents.c.Value();
  plant.mechanical_angle = output.mechanical_angle.AbsoluteAngle().Value();
  plant.mechanical_speed = output.mechanical_speed.Value();
  plant.electrical_angle = angle;
  plant.electromagnetic_torque = output.electromagnetic_torque.Value();
  plant.dc_link_voltage = output.dc_link_voltage.Value();
  plant.hall_code = output.hall.code;

  std::array<std::byte, unimoc_sim_Plant_0_1_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
  std::size_t size = buffer.size();
  if (unimoc_sim_Plant_0_1_serialize_(&plant, reinterpret_cast<uint8_t*>(buffer.data()), &size) >= 0) {
    (void)node.Publish(g_plant_publisher, std::span<const std::byte>{buffer.data(), size});
  }
}

uint64_t CyphalPlatformDriveTimeUs(const uint64_t now_us) noexcept {
  // The interval since the last call counts in the time base of the state it
  // started in: real time while running, the advanced virtual time while paused.
  struct DriveClock {
    bool started{false};
    bool paused{false};
    uint64_t drive_ns{0U};
    uint64_t real_us{0U};
    uint64_t virtual_ns{0U};
  };
  static DriveClock clock{};
  const uint64_t kVirtualNs = sim::VirtualTimeNs();
  if (!clock.started) {
    clock = DriveClock{true, sim::IsPaused(), now_us * 1000U, now_us, kVirtualNs};
    return now_us;
  }
  if (clock.paused) {
    // A reset of the simulation sets the virtual time back to 0: nothing advanced.
    clock.drive_ns += (kVirtualNs >= clock.virtual_ns) ? kVirtualNs - clock.virtual_ns : 0U;
  } else {
    clock.drive_ns += (now_us - clock.real_us) * 1000U;
  }
  clock.paused = sim::IsPaused();
  clock.real_us = now_us;
  clock.virtual_ns = kVirtualNs;
  return clock.drive_ns / 1000U;
}

void CyphalPlatformDriveHooks(drive::DriveHooks& hooks) noexcept {
  hooks.excitation_command = sim::ExcitationCommand;
  hooks.excitation_status = sim::ExcitationStatus;
  hooks.firmware_bank = &kUpdateBank;
}

void CyphalPlatformSettingsApplied(const settings::NvmSettings& settings) noexcept {
  g_applied_settings = settings;
  SetPlantRate(settings);
  if (!g_inputs.follow_settings) {
    return;
  }
  // The simulated motor takes the motor parameters of the settings; the
  // plant restarts at standstill with the inputs of the registers (the dead
  // time at the new PWM frequency).
  ::unimoc::sim::SimulationParameters parameters = ::unimoc::sim::ParametersFromSettings(settings);
  const auto kStatus = ConfigurePlant(WithPlantInputs(parameters));
  if (kStatus != ::unimoc::sim::Status::kOk) {
    LOG_WRN("plant rejected the motor settings (%d)", static_cast<int>(kStatus));
  }
  ApplyInputs();
}

}  // namespace unimoc::hardware
