/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file drive_node.cpp
 *    @brief Cyphal application of the drive: arming, setpoints, telemetry,
 *           settings registers and node commands.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */

#include "drive_node.hpp"
#include <reg/udral/physics/dynamics/rotation/Planar_0_1.h>
#include <reg/udral/service/common/Readiness_0_1.h>
#include <uavcan/primitive/scalar/Natural8_1_0.h>
#include <uavcan/si/unit/angle/Scalar_1_0.h>
#include <uavcan/si/unit/angular_velocity/Scalar_1_0.h>
#include <uavcan/si/unit/electric_current/Scalar_1_0.h>
#include <uavcan/si/unit/torque/Scalar_1_0.h>
#include <unimoc/cart/BatteryStatus_0_1.h>
#include <unimoc/cart/DriveStatus_0_3.h>
#include <unimoc/cart/PedalState_0_1.h>
#include <unimoc/cart/WheelCommand_0_1.h>
#include <unimoc/drive/CommissioningStatus_0_1.h>
#include <unimoc/drive/CurrentSetpoint_0_1.h>
#include <unimoc/drive/Telemetry_0_1.h>
#include <unimoc/excitation/Command_0_1.h>
#include <unimoc/excitation/Status_0_1.h>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <string_view>
#include <utility>
#include "angle_wrap.hpp"
#include "current_control_isr.hpp"
#include "current_control_runtime.hpp"
#include "cyphal/control_mode.hpp"
#include "power_stage_interface.hpp"
#include "settings_registers.hpp"
#include "settings_store.hpp"
#include "sin_cos.hpp"
#include "slow_update.hpp"

namespace unimoc::drive {

namespace {

using current_control::CurrentControlIsr;
using current_control::OuterLoop;
using current_control::OuterSetpoint;
using hardware::kPowerStage;
using hardware::PowerStageState;
using unit::operator""_rad;

struct InfoRegister {
  std::string_view name;
  std::string_view type;  ///< Empty: the unique-ID register.
};

constexpr std::array<InfoRegister, 24> kInfoRegisters{{
    {cyphal::reg::kSubReadinessType, "reg.udral.service.common.Readiness.0.1"},
    {cyphal::reg::kSubCurrentSetpointType, "unimoc.drive.CurrentSetpoint.0.1"},
    {cyphal::reg::kSubTorqueSetpointType, "uavcan.si.unit.torque.Scalar.1.0"},
    {cyphal::reg::kSubSpeedSetpointType, "uavcan.si.unit.angular_velocity.Scalar.1.0"},
    {cyphal::reg::kSubPositionSetpointType, "uavcan.si.unit.angle.Scalar.1.0"},
    {cyphal::reg::kSubServoSetpointType, "reg.udral.physics.dynamics.rotation.Planar.0.1"},
    {cyphal::reg::kPubTelemetryType, "unimoc.drive.Telemetry.0.1"},
    {cyphal::reg::kSubWheelCommandType, "unimoc.cart.WheelCommand.0.1"},
    {cyphal::reg::kSubPedalStateType, "unimoc.cart.PedalState.0.1"},
    {cyphal::reg::kSubBatteryStatusType, "unimoc.cart.BatteryStatus.0.1"},
    {cyphal::reg::kPubDriveStatusType, "unimoc.cart.DriveStatus.0.3"},
    {cyphal::reg::kPubCommissioningType, "unimoc.drive.CommissioningStatus.0.1"},
    {cyphal::reg::kPubHomingStateType, "uavcan.primitive.scalar.Natural8.1.0"},
    {cyphal::reg::kPubExcitationCommandType, "unimoc.excitation.Command.0.1"},
    {cyphal::reg::kSubExcitationStatusType, "unimoc.excitation.Status.0.1"},
    {cyphal::reg::kSubExcitationSetpointType, "uavcan.si.unit.electric_current.Scalar.1.0"},
    {cyphal::reg::kSrvCymonVariablesType, "cymon.GetVariableList.0.1"},
    {cyphal::reg::kSrvCymonBufferInfoType, "cymon.GetBufferInfo.0.1"},
    {cyphal::reg::kSrvCymonSetupType, "cymon.SetupCapture.0.1"},
    {cyphal::reg::kSrvCymonArmType, "cymon.ArmTrigger.0.1"},
    {cyphal::reg::kSrvCymonReadType, "cymon.ReadSamples.0.1"},
    {cyphal::reg::kPubCymonTriggerType, "cymon.TriggerEvent.0.1"},
    {cyphal::reg::kSubCymonTriggerType, "cymon.TriggerEvent.0.1"},
    {cyphal::reg::kNodeUniqueId, ""},
}};

/**
 * @brief Copies the registers that may change while engaged (live tuning).
 *
 * The settings `ForEachRegister()` describes as `RegisterEffect::kImmediate`
 * (`settings::Tunable()`): the gains of the current, speed and position
 * loops, the telemetry and drive status rates, the command timeout and the
 * cart torque settings; the running loops take them without a restart.
 */
void CopyTunable(const settings::NvmSettings& source, settings::NvmSettings& target) noexcept {
  settings::ForEachRegister(
      [](const settings::RegisterEntry& entry, const auto& source_field, auto& target_field) {
        if (entry.description.effect == cyphal::RegisterEffect::kImmediate) {
          target_field = source_field;
        }
      },
      source,
      target);
}

/// The first register in which @p live differs from @p applied outside the tunable ones; empty: none.
[[nodiscard]] std::string_view FirstUntunableChange(const settings::NvmSettings& applied,
                                                    const settings::NvmSettings& live) noexcept {
  settings::NvmSettings untuned = live;
  CopyTunable(applied, untuned);
  std::string_view changed{};
  settings::ForEachRegister(
      [&changed](const std::string_view name, const auto& first, const auto& second) {
        if (changed.empty() && !settings::settings_store_internal::SameEncoding(first, second)) {
          changed = name;
        }
      },
      applied,
      std::as_const(untuned));
  return changed;
}

/// @p prefix followed by @p detail in @p buffer, cut to its size.
template <std::size_t kSize>
[[nodiscard]] std::string_view Joined(const std::string_view prefix,
                                      const std::string_view detail,
                                      std::array<char, kSize>& buffer) noexcept {
  std::size_t length = 0U;
  for (const char kChar : prefix) {
    if (length < kSize) {
      buffer[length++] = kChar;
    }
  }
  for (const char kChar : detail) {
    if (length < kSize) {
      buffer[length++] = kChar;
    }
  }
  return std::string_view{buffer.data(), length};
}

[[nodiscard]] const uint8_t* InputBytes(std::span<const std::byte> payload) noexcept {
  return reinterpret_cast<const uint8_t*>(payload.data());
}

[[nodiscard]] uint64_t ToMicroseconds(const unit::Time time) noexcept {
  return static_cast<uint64_t>(time.Value() * 1.0e6F);
}

/// Publication period of a rate [us]; 0: not published.
[[nodiscard]] uint64_t PeriodMicroseconds(const unit::Frequency rate) noexcept {
  return (rate > unit::Frequency{}) ? static_cast<uint64_t>(1.0e6F / rate.Value()) : 0U;
}

/// Advances a publication deadline; true when it was due.
[[nodiscard]] bool Due(const uint64_t period_us, const uint64_t now_us, uint64_t& next_us) noexcept {
  if (period_us == 0U || now_us < next_us) {
    return false;
  }
  next_us += period_us;
  if (next_us <= now_us) {
    next_us = now_us + period_us;
  }
  return true;
}

/// A temperature reading (degrees Celsius) in kelvin for the bus; NaN without one.
[[nodiscard]] float Kelvin(const std::optional<unit::Temperature>& temperature) noexcept {
  constexpr float kZeroCelsius = 273.15F;
  return temperature.has_value() ? temperature->Value() + kZeroCelsius
                                 : std::numeric_limits<float>::quiet_NaN();
}

/// The motor temperature for the bus: the sensor where the platform has one, else the
/// winding temperature of the thermal model (docs/motor_thermal_plan.md, decision 6).
[[nodiscard]] unit::Temperature MotorTemperature(const hardware::TemperatureMeasurements& measured,
                                                 const current_control::OuterStatus& outer) noexcept {
  return measured.motor.value_or(outer.winding_temperature);
}

/// Measured current in the rotor frame of the observer angle (a snapshot without locking the control cycle).
[[nodiscard]] system::Rotor<unit::Current> MeasuredCurrent(const CurrentControlIsr& isr) noexcept {
  const system::SinCos<unit::Ratio> kSinCos(isr.mech_obs.theta);
  return isr.state.phase_currents.ToStator().ToRotor(kSinCos);
}

/**
 * @brief Battery current of the drive: the mechanical power and the copper losses at the
 * estimated winding temperature over the DC-link voltage (the estimate of control::DcLinkLimit).
 * @return Nothing without a DC-link reading.
 */
[[nodiscard]] std::optional<unit::Current> BatteryCurrent(const CurrentControlIsr& isr,
                                                          const current_control::OuterStatus& outer,
                                                          const unit::Torque torque) noexcept {
  const unit::Voltage kDcLink = isr.state.dc_link;
  if (!(kDcLink > unit::Voltage{})) {
    return std::nullopt;
  }
  const unit::Power kCopper = (outer.stator_resistance * MeasuredCurrent(isr).LengthSquared()) * 1.5F;
  return ((torque * outer.speed) + kCopper) / kDcLink;
}

}  // namespace

// ----- DriveInfoRegisters ----------------------------------------------------

namespace {

/// The registers after the port types: the pending settings, the bus-off count and the board inputs.
enum class StateRegister : uint8_t {
  kSettingsPending,
  kBusOffCount,
  kPowerBoard,
  kGateSupply,
  kAccelerator,
  kBrake,
  kBoardReady,
  kWindingTemperature,
  kStatorTemperature,
  kRsTemperature,
  kThermalCurrent,
  kRsRejected,
  kRole,
};

struct StateRegisterEntry {
  const char* name;
  const char* help;
  const char* unit;
};

constexpr std::array<StateRegisterEntry, 13> kStateRegisters{{
    {cyphal::reg::kSettingsPending, "1 while written settings wait for the disengage", nullptr},
    {cyphal::reg::kCanBusOffCount, "CAN bus-off events since the start", nullptr},
    {cyphal::reg::kBoardPowerBoard,
     "1 while the power board is plugged in (always 1 without the detect)",
     nullptr},
    {cyphal::reg::kBoardGateSupply, "Gate driver supply +12P; NaN on a board without the input", "V"},
    {cyphal::reg::kBoardAccelerator, "Accelerator sensor voltage; NaN on a board without the input", "V"},
    {cyphal::reg::kBoardBrake, "Brake lever sensor voltage; NaN on a board without the input", "V"},
    {cyphal::reg::kBoardReady,
     "1 while the board inputs allow the engage (power board, gate supply)",
     nullptr},
    {cyphal::reg::kMotorTemperatureWinding, "Estimated winding temperature of the thermal model", "degC"},
    {cyphal::reg::kMotorTemperatureStator, "Estimated stator temperature of the thermal model", "degC"},
    {cyphal::reg::kMotorTemperatureRs,
     "Winding temperature of the last stator resistance estimate (low speed, enough current); NaN: none",
     "degC"},
    {cyphal::reg::kMotorTemperatureCurrent,
     "RMS motor current of the last 0.1 s window of the thermal model",
     "A"},
    {cyphal::reg::kMotorTemperatureRsRejected,
     "1: the last stator resistance estimate lay outside the plausibility gates (a wrong dead-time "
     "compensation) and was not used",
     nullptr},
    {cyphal::reg::kDriveRole, "Role of the firmware build: drive, ebike (later generator)", nullptr},
}};

[[nodiscard]] float VoltageOrNaN(const std::optional<unit::Voltage>& voltage) noexcept {
  return voltage.has_value() ? voltage->Value() : std::numeric_limits<float>::quiet_NaN();
}

}  // namespace

// The info registers, then the state registers (kStateRegisters).
std::size_t DriveInfoRegisters::Count() const noexcept {
  return kInfoRegisters.size() + kStateRegisters.size();
}

std::string_view DriveInfoRegisters::Name(const std::size_t index) const noexcept {
  if (index >= kInfoRegisters.size()) {
    const std::size_t kState = index - kInfoRegisters.size();
    return kState < kStateRegisters.size() ? kStateRegisters[kState].name : std::string_view{};
  }
  return kInfoRegisters[index].name;
}

cyphal::RegisterFlags DriveInfoRegisters::Read(const std::size_t index,
                                               cyphal::RegisterValue& value) const noexcept {
  if (index >= kInfoRegisters.size()) {
    const hardware::BoardInputs& inputs = board_->inputs;
    switch (static_cast<StateRegister>(index - kInfoRegisters.size())) {
      case StateRegister::kSettingsPending:
        cyphal::SetBit(value, *settings_pending_);
        break;
      case StateRegister::kBusOffCount:
        cyphal::SetNatural32(value, *bus_off_count_);
        break;
      case StateRegister::kPowerBoard:
        cyphal::SetBit(value, inputs.power_board.value_or(true));
        break;
      case StateRegister::kGateSupply:
        cyphal::SetReal32(value, VoltageOrNaN(inputs.gate_supply));
        break;
      case StateRegister::kAccelerator:
        cyphal::SetReal32(value, VoltageOrNaN(inputs.accelerator));
        break;
      case StateRegister::kBrake:
        cyphal::SetReal32(value, VoltageOrNaN(inputs.brake));
        break;
      case StateRegister::kBoardReady:
        cyphal::SetBit(value, board_->verdict.ready);
        break;
      case StateRegister::kWindingTemperature:
        cyphal::SetReal32(value, OuterLoop::Instance().Status().winding_temperature.Value());
        break;
      case StateRegister::kStatorTemperature:
        cyphal::SetReal32(value, OuterLoop::Instance().Status().stator_temperature.Value());
        break;
      case StateRegister::kRsTemperature: {
        const current_control::OuterStatus kOuter = OuterLoop::Instance().Status();
        cyphal::SetReal32(value,
                          kOuter.rs_valid ? kOuter.rs_temperature.Value()
                                          : std::numeric_limits<float>::quiet_NaN());
        break;
      }
      case StateRegister::kThermalCurrent:
        cyphal::SetReal32(value, OuterLoop::Instance().Status().thermal_current.Value());
        break;
      case StateRegister::kRsRejected:
        cyphal::SetBit(value, OuterLoop::Instance().Status().rs_rejected);
        break;
      case StateRegister::kRole:
        cyphal::SetString(value, role_);
        break;
      default:
        cyphal::SetEmpty(value);
        break;
    }
  } else if (kInfoRegisters[index].type.empty()) {
    cyphal::SetUnstructured(value, unique_id_);
    return {false, true};
  } else {
    cyphal::SetString(value, kInfoRegisters[index].type);
  }
  return {false, false};
}

cyphal::RegisterDescription DriveInfoRegisters::Describe(const std::size_t index) const noexcept {
  cyphal::RegisterDescription description{};
  if (index >= kInfoRegisters.size()) {
    const std::size_t kState = index - kInfoRegisters.size();
    if (kState < kStateRegisters.size()) {
      description.help = kStateRegisters[kState].help;
      if (kStateRegisters[kState].unit != nullptr) {
        description.unit = kStateRegisters[kState].unit;
      }
    }
  } else {
    description.help = kInfoRegisters[index].type.empty() ? "Unique-ID of the node (also in GetInfo)"
                                                          : "DSDL type of the port";
  }
  return description;
}

cyphal::RegisterWriteResult DriveInfoRegisters::Write(std::size_t /*index*/,
                                                      const cyphal::RegisterValue& /*value*/) noexcept {
  return cyphal::RegisterWriteResult::kReadOnly;
}

// ----- DriveNode ---------------------------------------------------------------

namespace {

/// The bank of a board without one: every update is refused.
constexpr cyphal::FirmwareBank kNoFirmwareBank{};

}  // namespace

DriveNode::DriveNode(cyphal::CyphalNode& node,
                     settings::SettingsStore& store,
                     const hardware::HardwareInterface& motor,
                     const DriveHooks& hooks,
                     const std::span<const uint8_t> unique_id) noexcept
    : node_{&node},
      store_{&store},
      motor_{&motor},
      hooks_{hooks},
      settings_registers_{store},
      info_registers_{unique_id, settings_waiting_, bus_off_count_, board_, hooks.role},
      startup_{CurrentControlIsr::Instance(), store.GetOperations()},
      identification_{CurrentControlIsr::Instance(), current_control::SlowUpdate::Instance()},
      commissioning_{startup_, identification_, engaged_, emergency_stop_, settings_registers_},
      update_{(hooks.firmware_bank != nullptr) ? *hooks.firmware_bank : kNoFirmwareBank, hooks.board} {}

bool DriveNode::Start(const uint64_t now_us) noexcept {
  now_us_ = now_us;
  drive_us_ = now_us;
  const settings::SettingsSnapshot kSnapshot = store_->GetSnapshot();
  const settings::NvmSettings& live = kSnapshot.Get();
  // 0 is "not assigned" in the settings: request a node-ID by plug-and-play.
  const uint8_t kNodeId = (live.node_id == 0U) ? cyphal::kNodeIdUnset : live.node_id;
  // A readiness that follows the node-ID waits for an allocated one (OnNodeIdAllocated()).
  readiness_port_ = cyphal::EffectiveReadinessId(live.sub_readiness_id, kNodeId);
  current_setpoint_port_ = live.sub_current_setpoint_id;
  torque_setpoint_port_ = live.sub_torque_setpoint_id;
  speed_setpoint_port_ = live.sub_speed_setpoint_id;
  position_setpoint_port_ = live.sub_position_setpoint_id;
  servo_setpoint_port_ = live.sub_servo_setpoint_id;
  wheel_command_port_ = live.sub_wheel_command_id;
  pedal_state_port_ = live.sub_pedal_state_id;
  battery_status_port_ = live.sub_battery_status_id;
  excitation_status_port_ = live.sub_excitation_status_id;
  excitation_setpoint_port_ = live.sub_excitation_setpoint_id;
  excitation_command_ = cyphal::Publisher{live.pub_excitation_command_id, cyphal::Priority::kFast, 0U};
  telemetry_ = cyphal::Publisher{live.pub_telemetry_id, cyphal::Priority::kHigh, 0U};
  // After the wheel command (VDC) and with the pedal state (system plan section 6.2).
  drive_status_ = cyphal::Publisher{live.pub_drive_status_id, cyphal::Priority::kFast, 0U};
  commissioning_publisher_ = cyphal::Publisher{live.pub_commissioning_id, cyphal::Priority::kNominal, 0U};
  homing_publisher_ = cyphal::Publisher{live.pub_homing_state_id, cyphal::Priority::kNominal, 0U};
  // The runtime was started by main() with these settings.
  applied_writes_ = settings_registers_.WriteCount();
  checked_writes_ = applied_writes_;
  applied_settings_ = live;
  LoadParameters(live);

  bool subscribed = node_->AddRegisterProvider(settings_registers_);
  subscribed = node_->AddRegisterProvider(info_registers_) && subscribed;
  subscribed = node_->AddRegisterProvider(commissioning_) && subscribed;
  subscribed = node_->AddRegisterProvider(timing_registers_) && subscribed;
  subscribed = update_.Start(*node_) && subscribed;
  subscribed =
      node_->Subscribe(readiness_port_, reg_udral_service_common_Readiness_0_1_EXTENT_BYTES_, *this) &&
      subscribed;
  subscribed =
      node_->Subscribe(current_setpoint_port_, unimoc_drive_CurrentSetpoint_0_1_EXTENT_BYTES_, *this) &&
      subscribed;
  subscribed =
      node_->Subscribe(torque_setpoint_port_, uavcan_si_unit_torque_Scalar_1_0_EXTENT_BYTES_, *this) &&
      subscribed;
  subscribed = node_->Subscribe(speed_setpoint_port_,
                                uavcan_si_unit_angular_velocity_Scalar_1_0_EXTENT_BYTES_,
                                *this) &&
               subscribed;
  subscribed =
      node_->Subscribe(position_setpoint_port_, uavcan_si_unit_angle_Scalar_1_0_EXTENT_BYTES_, *this) &&
      subscribed;
  subscribed = node_->Subscribe(servo_setpoint_port_,
                                reg_udral_physics_dynamics_rotation_Planar_0_1_EXTENT_BYTES_,
                                *this) &&
               subscribed;
  subscribed =
      node_->Subscribe(wheel_command_port_, unimoc_cart_WheelCommand_0_1_EXTENT_BYTES_, *this) && subscribed;
  subscribed =
      node_->Subscribe(pedal_state_port_, unimoc_cart_PedalState_0_1_EXTENT_BYTES_, *this) && subscribed;
  subscribed = node_->Subscribe(battery_status_port_, unimoc_cart_BatteryStatus_0_1_EXTENT_BYTES_, *this) &&
               subscribed;
  // The excitation ports of an EESM; subscribed for every motor type, so a change of the type needs no
  // restart.
  subscribed = node_->Subscribe(excitation_status_port_, unimoc_excitation_Status_0_1_EXTENT_BYTES_, *this) &&
               subscribed;
  subscribed = node_->Subscribe(excitation_setpoint_port_,
                                uavcan_si_unit_electric_current_Scalar_1_0_EXTENT_BYTES_,
                                *this) &&
               subscribed;
  subscribed = node_->AddPublisher(telemetry_) && subscribed;
  subscribed = node_->AddPublisher(drive_status_) && subscribed;
  subscribed = node_->AddPublisher(commissioning_publisher_) && subscribed;
  subscribed = node_->AddPublisher(homing_publisher_) && subscribed;
  subscribed = node_->AddPublisher(excitation_command_) && subscribed;
  node_->SetCommandHandler(*this);
  node_->SetNodeIdListener(*this);

  subscribed = node_->Start(kNodeId, now_us) && subscribed;
  node_->SetMode(cyphal::Mode::kOperational);
  next_telemetry_us_ = now_us;
  next_drive_status_us_ = now_us;
  UpdateStatus();
  return subscribed;
}

void DriveNode::Spin(const uint64_t now_us, const uint64_t drive_us) noexcept {
  now_us_ = now_us;
  drive_us_ = drive_us;
  node_->Spin(now_us);  // dispatches the received messages and commands
  WatchBus();
  SpinBoard(drive_us);
  SpinLocalControl(drive_us);

  if (engage_requested_) {
    engage_requested_ = false;
    Engage();
  }
  SpinStartup();
  PublishCommissioning(now_us);
  SpinExcitation(drive_us);
  SpinEngagement(drive_us);
  // The outer loop commands zero current while the drive is disengaged.
  OuterSetpoint setpoint = setpoint_;
  setpoint.active = engaged_;
  OuterLoop::Instance().SetSetpoint(setpoint);

  if (engaged_ && settings_registers_.WriteCount() != checked_writes_) {
    TuneLive();
  }
  if (!engaged_ && settings_registers_.WriteCount() != applied_writes_) {
    settings_pending_ = true;
  }
  if (!engaged_ && settings_pending_) {
    (void)ApplySettings();
  }

  if (Due(telemetry_period_us_, now_us, next_telemetry_us_)) {
    PublishTelemetry();
  }
  if (Due(drive_status_period_us_, now_us, next_drive_status_us_)) {
    PublishDriveStatus();
  }
  PublishHoming(now_us);
  SpinUpdate(now_us);

  if (restart_requested_ && now_us >= restart_at_us_ && hooks_.restart != nullptr) {
    restart_requested_ = false;
    hooks_.restart();
  }
  settings_waiting_ = settings_pending_ || settings_registers_.WriteCount() != applied_writes_;
  UpdateStatus();
}

void DriveNode::SpinUpdate(const uint64_t now_us) noexcept {
  update_.Spin(now_us);
  const cyphal::FirmwareUpdate::State kState = update_.Update().GetState();
  if (kState == update_state_) {
    return;
  }
  update_state_ = kState;
  node_->SetMode(update_.Downloading() ? cyphal::Mode::kSoftwareUpdate : cyphal::Mode::kOperational);
  if (kState == cyphal::FirmwareUpdate::State::kReady) {
    (void)node_->Log(cyphal::Severity::kNotice, "update: checked image in the bank");
  } else if (kState == cyphal::FirmwareUpdate::State::kFailed) {
    (void)node_->Log(cyphal::Severity::kWarning, "update failed: see unimoc.update.*");
  }
}

void DriveNode::SpinBoard(const uint64_t now_us) noexcept {
  board_.inputs = hardware::ReadBoardInputs();
  board_.verdict =
      board_supervision_.Update(now_us, board_.inputs, hardware::GetGateSupplyLimits(), engaged_);
  std::array<char, 64> text{};
  if (board_.verdict.trip && engaged_) {
    kPowerStage.Trip();  // latched: the drive engages again only after a re-arm
    rearm_required_ = true;
    Disengage(board_.verdict.reason);
    (void)node_->Log(cyphal::Severity::kError, Joined("power stage tripped: ", board_.verdict.reason, text));
  }
  if (!board_.verdict.ready && !board_announced_) {
    board_announced_ = true;
    (void)node_->Log(cyphal::Severity::kWarning, Joined("board not ready: ", board_.verdict.reason, text));
  } else if (board_.verdict.ready && board_announced_) {
    board_announced_ = false;
    (void)node_->Log(cyphal::Severity::kInfo, "board ready");
  }
}

hardware::PowerStageState DriveNode::ReportedPowerStage() const noexcept {
  const PowerStageState kState = kPowerStage.GetState();
  return (kState == PowerStageState::kDisabled && !board_.verdict.ready) ? PowerStageState::kBlocked : kState;
}

void DriveNode::SpinAccelerator(const uint64_t now_us) noexcept {
  const current_control::OuterStatus kOuter = OuterLoop::Instance().Status();
  AcceleratorVehicle vehicle;
  vehicle.motor_speed = kOuter.speed;
  vehicle.torque_min = kOuter.torque_min;
  vehicle.torque_max = kOuter.torque_max;
  vehicle.engaged = engaged_;
  vehicle.faulted = rearm_required_;
  const AcceleratorOutput kOutput =
      accelerator_.Update(now_us, board_.inputs.accelerator, board_.inputs.brake, vehicle);
  accelerator_engage_ = kOutput.engage;
  accelerator_torque_ = kOutput.torque;
  if (kOutput.sensor_fault != accelerator_fault_) {
    accelerator_fault_ = kOutput.sensor_fault;
    (void)node_->Log(kOutput.sensor_fault ? cyphal::Severity::kWarning : cyphal::Severity::kInfo,
                     kOutput.sensor_fault ? "accelerator or brake sensor out of range"
                                          : "accelerator sensors back");
  }
  if (kOutput.engage) {
    last_readiness_us_ = now_us;  // the accelerator's readiness
    if (!engaged_ && !rearm_required_) {
      engage_requested_ = true;
    }
  } else {
    rearm_required_ = false;
    if (engaged_) {
      Disengage("accelerator");
    }
  }
}

bool DriveNode::BusOwnsDrive(const uint64_t now_us) const noexcept {
  return bus_engaged_seen_ && now_us - bus_engaged_us_ <= command_timeout_us_;
}

void DriveNode::SpinLocalControl(const uint64_t now_us) noexcept {
  // The accelerator is the local control of a drive without the e-bike whose board has the input.
  accelerator_active_ = ebike_ == nullptr && accelerator_.Active() && board_.inputs.accelerator.has_value();
  if (accelerator_active_) {
    if (BusOwnsDrive(now_us)) {
      // A Cyphal setpoint overrides the accelerator; it waits for a release once the bus is gone.
      accelerator_.Inhibit();
      accelerator_engage_ = false;
      return;
    }
    SpinAccelerator(now_us);
    return;
  }
  if (ebike_ == nullptr) {
    return;
  }
  const auto& isr = CurrentControlIsr::Instance();
  const current_control::OuterStatus kOuter = OuterLoop::Instance().Status();
  const unit::Torque kTorque = torque_constant_ * MeasuredCurrent(isr).q;
  ebike::EbikeVehicle vehicle;
  vehicle.motor_speed = kOuter.speed;
  vehicle.torque_min = kOuter.torque_min;
  vehicle.torque_max = kOuter.torque_max;
  vehicle.dc_link = isr.state.dc_link;
  // Battery current from the mechanical power and the copper losses, as in the drive status.
  vehicle.battery_current = BatteryCurrent(isr, kOuter, kTorque).value_or(unit::Current{});
  vehicle.motor_temperature = MotorTemperature(motor_->GetTemperatureMeasurements(), kOuter);
  vehicle.engaged = engaged_;
  vehicle.faulted = rearm_required_;

  const ebike::EbikeOutput kOutput = ebike_->Update(now_us, vehicle);
  ebike_engage_ = kOutput.engage;
  ebike_torque_ = kOutput.torque;
  if (kOutput.engage) {
    // The e-bike's readiness: the readiness timeout stays fresh while the rider needs the drive.
    last_readiness_us_ = now_us;
    if (!engaged_ && !rearm_required_) {
      engage_requested_ = true;
    }
  } else {
    rearm_required_ = false;  // as a readiness other than ENGAGED: the next request may engage again
    if (engaged_) {
      Disengage("e-bike");
    }
  }
  if (!engaged_) {
    StoreTorqueOffset(now_us);
  }
}

void DriveNode::StoreTorqueOffset(const uint64_t now_us) noexcept {
  // Flash is written with the power stage off only (a startup aid run holds it on).
  const std::optional<unit::Torque> kOffset = ebike_->OffsetToStore(now_us);
  if (!kOffset.has_value() || kPowerStage.GetState() == PowerStageState::kEnabled) {
    return;
  }
  ebike_->OffsetStored(*kOffset, now_us);  // also after a failure: the next try waits for the interval
  auto operations = store_->GetOperations();
  if (operations.Update([&](settings::NvmSettings& settings) { settings.ebike_torque_offset = *kOffset; }) !=
      settings::SettingsStatus::kSuccess) {
    return;
  }
  // Registers written but not saved stay unsaved: the offset then goes to flash with them, at the next
  // STORE_PERSISTENT_STATES.
  if (operations.UnsavedCount() == 1U && operations.SaveToFlash() != settings::SettingsStatus::kSuccess) {
    (void)node_->Log(cyphal::Severity::kWarning, "e-bike torque offset not saved");
  }
}

void DriveNode::SpinEngagement(const uint64_t now_us) noexcept {
  // The cart torque replaces the setpoints once a wheel command arrived; in
  // limp-home and while it ramps down, the readiness timeout waits.
  const CartOutput kCart = cart_.Update(now_us, OuterLoop::Instance().Status().speed, engaged_);
  cart_mode_ = kCart.mode;
  const auto& isr = CurrentControlIsr::Instance();
  if (engaged_) {
    if (now_us - last_readiness_us_ > command_timeout_us_ && !kCart.holds_engagement) {
      Disengage("readiness timeout");
    } else if (kPowerStage.GetState() != PowerStageState::kEnabled || isr.Tripped()) {
      rearm_required_ = true;
      const char* const kTrip = isr.TripName();
      Disengage(kTrip != nullptr ? kTrip : "power stage fault");
    }
  }
  if (engaged_ && kCart.mode != CartMode::kOff) {
    const unit::Current kCurrent =
        (torque_constant_ > unit::MagneticFlux{}) ? kCart.torque / torque_constant_ : unit::Current{};
    SetCurrentSetpoint(unit::Current{}, kCurrent, now_us);
  }
  if (engaged_ && ebike_ != nullptr && ebike_engage_) {
    const unit::Current kCurrent =
        (torque_constant_ > unit::MagneticFlux{}) ? ebike_torque_ / torque_constant_ : unit::Current{};
    SetCurrentSetpoint(unit::Current{}, kCurrent, now_us);
  }
  if (engaged_ && accelerator_active_ && accelerator_engage_ && !BusOwnsDrive(now_us)) {
    const unit::Current kCurrent =
        (torque_constant_ > unit::MagneticFlux{}) ? accelerator_torque_ / torque_constant_ : unit::Current{};
    SetCurrentSetpoint(unit::Current{}, kCurrent, now_us);
  }
  if (engaged_ && setpoint_active_ && now_us - last_setpoint_us_ > command_timeout_us_) {
    ClearSetpoint();
  }
  OuterLoop::Instance().SetBatteryLimits(cart_.Battery(now_us));
  OuterLoop::Instance().SetMotorSensorTemperature(motor_->GetTemperatureMeasurements().motor);
}

void DriveNode::LoadParameters(const settings::NvmSettings& settings) noexcept {
  command_timeout_us_ = ToMicroseconds(settings.command_timeout);
  telemetry_period_us_ = PeriodMicroseconds(settings.telemetry_rate);
  drive_status_period_us_ = PeriodMicroseconds(settings.cart_status_rate);
  cart_wheel_ = settings.cart_wheel;
  cart_.Configure(CartParameters::From(settings));
  identification_.Configure(settings);
  // Not while engaged: it restarts the pedal observer and the assist ramp, so e-bike changes wait for the
  // disengage.
  if (ebike_ != nullptr && !engaged_) {
    ebike_->Configure(ebike::EbikeParameters::From(settings));
  }
  if (!engaged_) {
    accelerator_.Configure(AcceleratorParameters::From(settings));
  }
  current_limit_ = settings.motor_i_max;
  motor_type_ = settings.motor_type;
  field_l_m_ = settings.excitation_l_m;
  field_min_ = settings.excitation_i_f_min;
  field_max_ = settings.excitation_i_f_max;
  // T = 3/2 p psi i_q; the EESM's psi follows the measured field current (SpinExcitation()).
  const unit::MagneticFlux kFieldFlux =
      (ExcitationFresh(drive_us_) ? excitation_.field_current : unit::Current{}) * field_l_m_;
  torque_constant_ = OuterLoop::MotorTorqueConstant(settings, kFieldFlux);
}

void DriveNode::SpinStartup() noexcept {
  identification_.RunOnce();  // the identification ends with the outputs off by itself
  if (startup_.IsActive()) {
    startup_active_ = true;
    startup_.RunOnce();  // one sample of the control cycle per spin
    return;
  }
  if (startup_active_) {
    // DONE or FAULT: the outputs are off again. DONE wrote the calibration
    // to the settings; the controller restarts with it. A FAULT leaves the
    // control cycle at forced neutral duties: back to the control loop.
    startup_active_ = false;
    CurrentControlIsr::Instance().ReleaseForceDuty();
    settings_pending_ = true;
  }
}

bool DriveNode::ApplySettings() noexcept {
  if (kPowerStage.GetState() == PowerStageState::kEnabled) {
    // Not while the outputs are released (engaged, startup aid): the next
    // engage or the end of the startup run applies them.
    settings_pending_ = true;
    return false;
  }
  applied_writes_ = settings_registers_.WriteCount();
  checked_writes_ = applied_writes_;
  settings_pending_ = false;
  const settings::SettingsSnapshot kSnapshot = store_->GetSnapshot();
  const settings::NvmSettings& live = kSnapshot.Get();
  applied_settings_ = live;
  LoadParameters(live);

  if (!current_control::StartRuntime(live, *motor_, store_->GetProfile().capabilities.max_phase_current)) {
    (void)node_->Log(cyphal::Severity::kError, "settings rejected by the hardware (PWM frequency)");
    return false;
  }
  if (hooks_.settings_applied != nullptr) {
    hooks_.settings_applied(live);
  }
  if (waiting_announced_) {
    waiting_announced_ = false;
    (void)node_->Log(cyphal::Severity::kInfo, "waiting settings applied");
  }
  return true;
}

void DriveNode::TuneLive() noexcept {
  checked_writes_ = settings_registers_.WriteCount();
  const settings::SettingsSnapshot kSnapshot = store_->GetSnapshot();
  const settings::NvmSettings& live = kSnapshot.Get();
  const std::string_view kUntunable = FirstUntunableChange(applied_settings_, live);
  if (!kUntunable.empty()) {
    settings_pending_ = true;  // a restart with all of them after the disengage
    std::array<char, 112> text{};
    (void)node_->Log(cyphal::Severity::kWarning,
                     Joined("settings wait for the disengage: ", kUntunable, text));
    waiting_announced_ = true;
    return;
  }
  CurrentControlIsr::Instance().SetCurrentGains(current_control::CurrentGains{.kp_d = live.current_kp_d,
                                                                              .ki_d = live.current_ki_d,
                                                                              .kp_q = live.current_kp_q,
                                                                              .ki_q = live.current_ki_q});
  OuterLoop::Instance().SetGains(OuterLoop::GainsFrom(live));
  LoadParameters(live);
  applied_settings_ = live;
  applied_writes_ = checked_writes_;
}

void DriveNode::OnMessage(const cyphal::Transfer& transfer, uint64_t /*now_us*/) noexcept {
  // Messages count in the drive's time (see Spin()), as do the timeouts that check them.
  const uint64_t kDriveUs = drive_us_;
  if (transfer.port_id == readiness_port_) {
    OnReadiness(transfer, kDriveUs);
  } else if (transfer.port_id == current_setpoint_port_) {
    OnCurrentSetpoint(transfer, kDriveUs);
  } else if (transfer.port_id == torque_setpoint_port_) {
    OnTorqueSetpoint(transfer, kDriveUs);
  } else if (transfer.port_id == speed_setpoint_port_) {
    OnSpeedSetpoint(transfer, kDriveUs);
  } else if (transfer.port_id == position_setpoint_port_) {
    OnPositionSetpoint(transfer, kDriveUs);
  } else if (transfer.port_id == servo_setpoint_port_) {
    OnServoSetpoint(transfer, kDriveUs);
  } else if (transfer.port_id == wheel_command_port_) {
    OnWheelCommand(transfer, kDriveUs);
  } else if (transfer.port_id == pedal_state_port_) {
    OnPedalState(transfer, kDriveUs);
  } else if (transfer.port_id == battery_status_port_) {
    OnBatteryStatus(transfer, kDriveUs);
  } else if (transfer.port_id == excitation_status_port_) {
    OnExcitationStatus(transfer, kDriveUs);
  } else if (transfer.port_id == excitation_setpoint_port_) {
    OnExcitationSetpoint(transfer, kDriveUs);
  }
}

void DriveNode::OnReadiness(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  reg_udral_service_common_Readiness_0_1 readiness{};
  std::size_t size = transfer.payload.size();
  if (reg_udral_service_common_Readiness_0_1_deserialize_(&readiness, InputBytes(transfer.payload), &size) <
      0) {
    return;
  }
  last_readiness_us_ = now_us;
  if (readiness.value == reg_udral_service_common_Readiness_0_1_ENGAGED) {
    if (ebike_ != nullptr) {
      return;  // the e-bike engages the drive
    }
    if (accelerator_active_) {
      // The bus overrides the accelerator: from now on the drive follows its setpoints.
      if (!BusOwnsDrive(now_us)) {
        ClearSetpoint();
      }
      bus_engaged_us_ = now_us;
      bus_engaged_seen_ = true;
    }
    if (!engaged_ && !rearm_required_) {
      engage_requested_ = true;  // engaged in Spin(), outside the dispatch
    }
  } else {
    rearm_required_ = false;
    if (ebike_ != nullptr) {
      ebike_->Inhibit();  // the bus takes the drive off the e-bike until the pedals stood still
    }
    accelerator_.Inhibit();  // and off the accelerator until both inputs are released
    if (engaged_) {
      Disengage("readiness");
    } else if (readiness.value == reg_udral_service_common_Readiness_0_1_STANDBY) {
      // STANDBY acknowledges a latched trip or fault without releasing the
      // outputs, so a flash save is possible again (the save gate needs kDisabled).
      CurrentControlIsr::Instance().ClearTrips();
      kPowerStage.ClearFault();
    }
  }
}

void DriveNode::OnCurrentSetpoint(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  unimoc_drive_CurrentSetpoint_0_1 setpoint{};
  std::size_t size = transfer.payload.size();
  if (unimoc_drive_CurrentSetpoint_0_1_deserialize_(&setpoint, InputBytes(transfer.payload), &size) < 0) {
    return;
  }
  SetCurrentSetpoint(unit::Current{setpoint.i_d}, unit::Current{setpoint.i_q}, now_us);
}

void DriveNode::OnTorqueSetpoint(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  uavcan_si_unit_torque_Scalar_1_0 torque{};
  std::size_t size = transfer.payload.size();
  if (uavcan_si_unit_torque_Scalar_1_0_deserialize_(&torque, InputBytes(transfer.payload), &size) < 0 ||
      torque_constant_ <= unit::MagneticFlux{}) {
    return;
  }
  SetCurrentSetpoint(unit::Current{}, unit::Torque{torque.newton_meter} / torque_constant_, now_us);
}

void DriveNode::OnSpeedSetpoint(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  uavcan_si_unit_angular_velocity_Scalar_1_0 speed{};
  std::size_t size = transfer.payload.size();
  if (uavcan_si_unit_angular_velocity_Scalar_1_0_deserialize_(&speed, InputBytes(transfer.payload), &size) <
      0) {
    return;
  }
  SetSpeedSetpoint(speed.radian_per_second, now_us);
}

void DriveNode::OnPositionSetpoint(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  uavcan_si_unit_angle_Scalar_1_0 position{};
  std::size_t size = transfer.payload.size();
  if (uavcan_si_unit_angle_Scalar_1_0_deserialize_(&position, InputBytes(transfer.payload), &size) < 0) {
    return;
  }
  SetPositionSetpoint(position.radian, now_us);
}

void DriveNode::OnServoSetpoint(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  reg_udral_physics_dynamics_rotation_Planar_0_1 servo{};
  std::size_t size = transfer.payload.size();
  if (reg_udral_physics_dynamics_rotation_Planar_0_1_deserialize_(&servo,
                                                                  InputBytes(transfer.payload),
                                                                  &size) < 0) {
    return;
  }
  const float kPosition = servo.kinematics.angular_position.radian;
  const float kSpeed = servo.kinematics.angular_velocity.radian_per_second;
  const float kTorque = servo._torque.newton_meter;
  const std::optional<cyphal::ControlMode> kMode =
      cyphal::SelectControlModeFromUdralServoRotation(kPosition,
                                                      kSpeed,
                                                      servo.kinematics.angular_acceleration
                                                          .radian_per_second_per_second,
                                                      kTorque);
  if (!kMode.has_value()) {
    return;  // nothing the drive can control: the setpoint is ignored
  }
  switch (*kMode) {
    case cyphal::ControlMode::kPosition:
      // With a speed the master plans the trajectory (the torque, if given, is
      // its feedforward); a position alone is a move the drive plans itself.
      if (std::isfinite(kSpeed)) {
        SetTrajectorySetpoint(kPosition, kSpeed, kTorque, now_us);
      } else {
        SetPositionSetpoint(kPosition, now_us);
      }
      break;
    case cyphal::ControlMode::kSpeed:
      SetSpeedSetpoint(kSpeed, now_us);
      break;
    case cyphal::ControlMode::kTorque:
      if (torque_constant_ > unit::MagneticFlux{}) {
        SetCurrentSetpoint(unit::Current{}, unit::Torque{kTorque} / torque_constant_, now_us);
      }
      break;
  }
}

void DriveNode::OnWheelCommand(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  unimoc_cart_WheelCommand_0_1 command{};
  std::size_t size = transfer.payload.size();
  if (unimoc_cart_WheelCommand_0_1_deserialize_(&command, InputBytes(transfer.payload), &size) < 0 ||
      cart_wheel_ >= std::size(command.wheel_torque)) {
    return;
  }
  cart_.OnWheelCommand(unit::Torque{command.wheel_torque[cart_wheel_]}, now_us);
}

void DriveNode::OnPedalState(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  unimoc_cart_PedalState_0_1 state{};
  std::size_t size = transfer.payload.size();
  if (unimoc_cart_PedalState_0_1_deserialize_(&state, InputBytes(transfer.payload), &size) < 0) {
    return;
  }
  cart_.OnPedalState(CartPedals{.drive = {unit::Ratio{state.drive_pedal[0]},
                                          unit::Ratio{state.drive_pedal[1]}},
                                .brake = {unit::Ratio{state.brake_pedal[0]},
                                          unit::Ratio{state.brake_pedal[1]}},
                                .drive_plausible = state.drive_pedal_plausible,
                                .brake_plausible = state.brake_pedal_plausible},
                     now_us);
}

void DriveNode::OnBatteryStatus(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  unimoc_cart_BatteryStatus_0_1 status{};
  std::size_t size = transfer.payload.size();
  if (unimoc_cart_BatteryStatus_0_1_deserialize_(&status, InputBytes(transfer.payload), &size) < 0) {
    return;
  }
  cart_.OnBatteryStatus(CartBattery{.discharge_limit = unit::Current{status.discharge_current_limit},
                                    .charge_limit = unit::Current{status.charge_current_limit},
                                    .contactor = static_cast<Contactor>(status.contactor)},
                        now_us);
}

void DriveNode::OnExcitationStatus(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  unimoc_excitation_Status_0_1 status{};
  std::size_t size = transfer.payload.size();
  if (unimoc_excitation_Status_0_1_deserialize_(&status, InputBytes(transfer.payload), &size) < 0 ||
      hooks_.excitation_status != nullptr) {
    return;  // the simulated module answers in process
  }
  excitation_ = ExcitationState{.field_current = unit::Current{status.field_current},
                                .field_voltage = unit::Voltage{status.field_voltage},
                                .enabled = status.enabled,
                                .fault = status.fault};
  excitation_us_ = now_us;
  excitation_seen_ = true;
}

void DriveNode::OnExcitationSetpoint(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  uavcan_si_unit_electric_current_Scalar_1_0 setpoint{};
  std::size_t size = transfer.payload.size();
  if (uavcan_si_unit_electric_current_Scalar_1_0_deserialize_(&setpoint,
                                                              InputBytes(transfer.payload),
                                                              &size) < 0 ||
      !std::isfinite(setpoint.ampere)) {
    return;
  }
  field_setpoint_ = unit::Current{setpoint.ampere};
  field_setpoint_us_ = now_us;
  field_setpoint_seen_ = true;
}

bool DriveNode::ExcitationFresh(const uint64_t now_us) const noexcept {
  return excitation_seen_ && now_us - excitation_us_ <= command_timeout_us_;
}

unit::Current DriveNode::FieldCurrentReference(const uint64_t now_us) const noexcept {
  if (field_setpoint_seen_ && now_us - field_setpoint_us_ <= command_timeout_us_) {
    return field_setpoint_.Clamp(field_min_, field_max_);
  }
  // The rated field, reduced where its back-EMF |omega_e| L_m i_f reaches the voltage the inverter can
  // apply (0.95 Vdc / sqrt(3)), so the current loop keeps its headroom.
  const auto& isr = CurrentControlIsr::Instance();
  const unit::AngularVelocity kSpeed = unit::Abs(isr.mech_obs.omega);
  unit::Current field = field_max_;
  if (kSpeed > unit::AngularVelocity{} && field_l_m_ > unit::Inductance{}) {
    constexpr float kHeadroom = 0.95F / std::numbers::sqrt3_v<float>;
    const unit::Current kBackEmfLimit = (isr.state.dc_link * kHeadroom) / ((kSpeed / 1.0_rad) * field_l_m_);
    field = unit::Min(field, kBackEmfLimit);
  }
  return unit::Max(field, field_min_);
}

void DriveNode::SpinExcitation(const uint64_t now_us) noexcept {
  if (motor_type_ != system::MotorType::kEesm) {
    return;
  }
  const unit::Current kReference = engaged_ ? FieldCurrentReference(now_us) : unit::Current{};
  if (hooks_.excitation_command != nullptr) {
    hooks_.excitation_command(kReference, engaged_, now_us);
  }
  if (hooks_.excitation_status != nullptr && hooks_.excitation_status(excitation_)) {
    excitation_us_ = now_us;
    excitation_seen_ = true;
  }
  if (Due(kExcitationPeriodUs, now_us_, next_excitation_us_)) {
    unimoc_excitation_Command_0_1 command{};
    command.field_current = kReference.Value();
    command.enable = engaged_;
    std::array<std::byte, unimoc_excitation_Command_0_1_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
    std::size_t size = buffer.size();
    if (unimoc_excitation_Command_0_1_serialize_(&command,
                                                 reinterpret_cast<uint8_t*>(buffer.data()),
                                                 &size) >= 0) {
      (void)node_->Publish(excitation_command_, std::span<const std::byte>{buffer.data(), size});
    }
  }
  // The measured field is the flux of the observer and the torque constant.
  const bool kFresh = ExcitationFresh(now_us);
  const unit::MagneticFlux kFieldFlux = (kFresh ? excitation_.field_current : unit::Current{}) * field_l_m_;
  current_control::SlowUpdate::Instance().SetFieldFlux(kFieldFlux);
  OuterLoop::Instance().SetFieldFlux(kFieldFlux);
  torque_constant_ = kFieldFlux * (1.5F * static_cast<float>(applied_settings_.pole_pairs));
  if (engaged_ && (!kFresh || excitation_.fault)) {
    rearm_required_ = true;
    Disengage(kFresh ? "excitation fault" : "excitation lost");
  }
}

void DriveNode::WatchBus() noexcept {
  const cyphal::CanBusStatus kBus = node_->BusStatus();
  const bool kWentOff = kBus.state == cyphal::CanBusState::kBusOff || kBus.bus_off_count != bus_off_count_;
  bus_off_count_ = kBus.bus_off_count;
  if (kWentOff && !bus_lost_) {
    bus_lost_ = true;
    cart_.OnBusLost();  // nothing that arrived before counts any more
  }
  if (bus_lost_ && kBus.state != cyphal::CanBusState::kBusOff) {
    bus_lost_ = false;
    (void)node_->Log(cyphal::Severity::kWarning, "CAN bus-off, back on the bus");
  }
}

void DriveNode::SetCurrentSetpoint(const unit::Current i_d,
                                   const unit::Current i_q,
                                   const uint64_t now_us) noexcept {
  if (!unit::IsFinite(i_d) || !unit::IsFinite(i_q)) {
    return;
  }
  // Limit the current vector to i_max, keeping its direction.
  const unit::Current kMagnitude = unit::Hypot(i_d, i_q);
  const unit::Ratio kScale = (kMagnitude > current_limit_ && kMagnitude > unit::Current{})
                                 ? current_limit_ / kMagnitude
                                 : unit::Ratio{1.0F};
  setpoint_ = OuterSetpoint{};
  setpoint_.mode = cyphal::ControlMode::kTorque;
  setpoint_.current = {i_d * kScale, i_q * kScale};
  last_setpoint_us_ = now_us;
  setpoint_active_ = true;
}

void DriveNode::SetSpeedSetpoint(const float speed, const uint64_t now_us) noexcept {
  if (!std::isfinite(speed)) {
    return;
  }
  setpoint_ = OuterSetpoint{};
  setpoint_.mode = cyphal::ControlMode::kSpeed;
  setpoint_.speed = unit::AngularVelocity{speed};  // limited by the outer loop
  last_setpoint_us_ = now_us;
  setpoint_active_ = true;
}

void DriveNode::SetPositionSetpoint(const float position, const uint64_t now_us) noexcept {
  if (!std::isfinite(position)) {
    return;
  }
  setpoint_ = OuterSetpoint{};
  setpoint_.mode = cyphal::ControlMode::kPosition;
  setpoint_.position = unit::Angle{position};
  last_setpoint_us_ = now_us;
  setpoint_active_ = true;
}

void DriveNode::SetTrajectorySetpoint(const float position,
                                      const float speed,
                                      const float torque,
                                      const uint64_t now_us) noexcept {
  if (!std::isfinite(position) || !std::isfinite(speed)) {
    return;
  }
  setpoint_ = OuterSetpoint{};
  setpoint_.mode = cyphal::ControlMode::kPosition;
  setpoint_.trajectory = true;
  setpoint_.position = unit::Angle{position};
  setpoint_.speed = unit::AngularVelocity{speed};  // limited by the outer loop
  setpoint_.torque = std::isfinite(torque) ? unit::Torque{torque} : unit::Torque{};
  last_setpoint_us_ = now_us;
  setpoint_active_ = true;
}

void DriveNode::ClearSetpoint() noexcept {
  setpoint_active_ = false;
  setpoint_ = OuterSetpoint{};
}

void DriveNode::Engage() noexcept {
  if (engaged_ || emergency_stop_) {
    return;
  }
  if (startup_.IsActive()) {
    rearm_required_ = true;
    (void)node_->Log(cyphal::Severity::kWarning, "engage refused: the startup aid is running");
    return;
  }
  if (identification_.IsActive()) {
    rearm_required_ = true;
    (void)node_->Log(cyphal::Severity::kWarning, "engage refused: the identification is running");
    return;
  }
  if (update_.Downloading()) {
    rearm_required_ = true;
    (void)node_->Log(cyphal::Severity::kWarning, "engage refused: a firmware update runs");
    return;
  }
  if (motor_type_ == system::MotorType::kEesm && (!ExcitationFresh(drive_us_) || excitation_.fault)) {
    rearm_required_ = true;
    (void)node_->Log(cyphal::Severity::kWarning, "engage refused: no excitation module or a module fault");
    return;
  }
  if (!board_.verdict.ready) {
    rearm_required_ = true;
    std::array<char, 64> text{};
    (void)node_->Log(cyphal::Severity::kWarning, Joined("engage refused: ", board_.verdict.reason, text));
    return;
  }
  if (settings_pending_ || settings_registers_.WriteCount() != applied_writes_) {
    if (!ApplySettings()) {
      return;
    }
  }
  auto& isr = CurrentControlIsr::Instance();
  ClearSetpoint();
  cart_.Reset();
  OuterLoop::Instance().SetSetpoint(OuterSetpoint{});
  // ENGAGED is the explicit acknowledgement of a latched trip (as HwStartup::RequestRun()).
  isr.ClearTrips();
  kPowerStage.ClearFault();
  if (!kPowerStage.Enable()) {
    rearm_required_ = true;
    (void)node_->Log(cyphal::Severity::kWarning, "engage refused: external enable missing or fault latched");
    return;
  }
  engaged_ = true;
  (void)node_->Log(cyphal::Severity::kInfo, "engaged");
}

void DriveNode::Disengage(const std::string_view reason) noexcept {
  ClearSetpoint();
  cart_.Reset();
  OuterLoop::Instance().SetSetpoint(OuterSetpoint{});
  if (engaged_ || !commissioning_.Active()) {
    kPowerStage.Disable();  // the outputs of a startup or identification run stay with its FSM
  }
  if (engaged_) {
    engaged_ = false;
    std::array<char, 64> text{};
    (void)node_->Log(cyphal::Severity::kNotice, Joined("disengaged: ", reason, text));
  }
}

cyphal::CommandResult DriveNode::OnCommand(const uint16_t command,
                                           const std::span<const uint8_t> parameter) noexcept {
  if (Commissioning::Handles(command)) {
    return commissioning_.OnCommand(command, parameter);
  }
  auto operations = store_->GetOperations();
  switch (command) {
    case cyphal::cmd::kCommandRestart:
      startup_.RequestAbort();
      identification_.Abort();
      Disengage("restart");
      restart_requested_ = true;
      restart_at_us_ = now_us_ + kRestartDelayUs;
      return {cyphal::cmd::kStatusSuccess, ""};
    case cyphal::cmd::kCommandEmergencyStop:
      emergency_stop_ = true;
      startup_.RequestAbort(startup::StartupFault::kEmergencyStop);
      identification_.Abort(identification::Fault::kEmergencyStop);
      Disengage("emergency stop");
      return {cyphal::cmd::kStatusSuccess, ""};
    case cyphal::cmd::kCommandBeginSoftwareUpdate:
      if (engaged_ || commissioning_.Active()) {
        return {cyphal::cmd::kStatusBadState, "disengage first"};
      }
      return update_.Begin(node_->CommandSource(), parameter);
    case cyphal::cmd::kCmdResetTiming:
      TimingRegisters::ResetStatistics();
      return {cyphal::cmd::kStatusSuccess, ""};
    case cyphal::cmd::kCmdStartHoming:
      return StartHoming();
    case cyphal::cmd::kCommandStorePersistentStates: {
      const settings::SettingsStatus kStatus = operations.SaveToFlash();
      if (kStatus == settings::SettingsStatus::kSuccess) {
        return {cyphal::cmd::kStatusSuccess, ""};
      }
      return (kStatus == settings::SettingsStatus::kPersistBlocked)
                 ? cyphal::CommandResult{cyphal::cmd::kStatusBadState, "outputs released: disengage first"}
                 : cyphal::CommandResult{cyphal::cmd::kStatusFailure, "flash write failed"};
    }
    case cyphal::cmd::kCommandFactoryReset: {
      if (engaged_ || commissioning_.Active()) {
        return {cyphal::cmd::kStatusBadState, ""};
      }
      if (operations.ResetToFactoryDefaults() != settings::SettingsStatus::kSuccess) {
        return {cyphal::cmd::kStatusFailure, ""};
      }
      settings_pending_ = true;
      const settings::SettingsStatus kStatus = operations.SaveToFlash();
      if (kStatus == settings::SettingsStatus::kSuccess) {
        return {cyphal::cmd::kStatusSuccess, ""};
      }
      return (kStatus == settings::SettingsStatus::kPersistBlocked)
                 ? cyphal::CommandResult{cyphal::cmd::kStatusBadState, "outputs released: disengage first"}
                 : cyphal::CommandResult{cyphal::cmd::kStatusFailure, "flash write failed"};
    }
    default:
      return {cyphal::cmd::kStatusBadCommand, ""};
  }
}

void DriveNode::OnNodeIdAllocated(const uint8_t node_id) noexcept {
  if (readiness_port_ == cyphal::kUnsetPortId) {
    const uint16_t kConfigured = store_->GetSnapshot().Get().sub_readiness_id;
    readiness_port_ = cyphal::EffectiveReadinessId(kConfigured, node_id);
    if (!node_->Subscribe(readiness_port_, reg_udral_service_common_Readiness_0_1_EXTENT_BYTES_, *this)) {
      readiness_port_ = cyphal::kUnsetPortId;
      (void)node_->Log(cyphal::Severity::kWarning, "readiness could not be subscribed");
    }
  }
  auto operations = store_->GetOperations();
  if (operations.SetNodeId(node_id) == settings::SettingsStatus::kSuccess &&
      operations.SaveToFlash() == settings::SettingsStatus::kSuccess) {
    (void)node_->Log(cyphal::Severity::kInfo, "node-ID allocated and saved");
  }
  applied_writes_ = settings_registers_.WriteCount();
}

void DriveNode::PublishTelemetry() noexcept {
  const auto& isr = CurrentControlIsr::Instance();
  const auto& state = isr.state;
  // A snapshot without locking the control cycle (see unimoc.drive.Telemetry).
  const unit::Angle kAngle = isr.mech_obs.theta;
  const auto kCurrent = MeasuredCurrent(isr);

  unimoc_drive_Telemetry_0_1 telemetry{};
  telemetry.control_cycles = state.control_cycles;
  telemetry.i_d = kCurrent.d.Value();
  telemetry.i_q = kCurrent.q.Value();
  telemetry.i_d_ref = state.i_ref.d.Value();
  telemetry.i_q_ref = state.i_ref.q.Value();
  telemetry.u_d = state.u_dq_last.d.Value();
  telemetry.u_q = state.u_dq_last.q.Value();
  telemetry.electrical_angle = observer::WrapAnglePositive(kAngle).Value();
  telemetry.electrical_speed = isr.mech_obs.omega.Value();
  telemetry.dc_link_voltage = state.dc_link.Value();
  telemetry.power_stage = static_cast<uint8_t>(ReportedPowerStage());
  telemetry.overcurrent_tripped = state.overcurrent_tripped;
  telemetry.engaged = engaged_;

  std::array<std::byte, unimoc_drive_Telemetry_0_1_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
  std::size_t size = buffer.size();
  if (unimoc_drive_Telemetry_0_1_serialize_(&telemetry, reinterpret_cast<uint8_t*>(buffer.data()), &size) >=
      0) {
    (void)node_->Publish(telemetry_, std::span<const std::byte>{buffer.data(), size});
  }
}

void DriveNode::PublishDriveStatus() noexcept {
  const auto& isr = CurrentControlIsr::Instance();
  const auto& state = isr.state;
  const current_control::OuterStatus kOuter = OuterLoop::Instance().Status();
  const unit::Torque kTorque = torque_constant_ * MeasuredCurrent(isr).q;

  // The torque window in the cart frame, then relative to the motion
  // (standstill counts as forward).
  const unit::Torque kCartMin = unit::Min(cart_.ToCart(kOuter.torque_min), cart_.ToCart(kOuter.torque_max));
  const unit::Torque kCartMax = unit::Max(cart_.ToCart(kOuter.torque_min), cart_.ToCart(kOuter.torque_max));
  const unit::AngularVelocity kSpeed = cart_.ToCart(kOuter.speed);
  const bool kForward = !(kSpeed < unit::AngularVelocity{});
  const unit::Torque kDriveLimit = unit::Max(kForward ? kCartMax : -kCartMin, unit::Torque{});
  const unit::Torque kBrakeLimit = unit::Max(kForward ? -kCartMin : kCartMax, unit::Torque{});
  const hardware::TemperatureMeasurements kTemperatures = motor_->GetTemperatureMeasurements();

  unimoc_cart_DriveStatus_0_3 status{};
  status.wheel_speed = kSpeed.Value();
  status.estimated_torque = cart_.ToCart(kTorque).Value();
  status.drive_torque_limit = kDriveLimit.Value();
  status.brake_torque_limit = kBrakeLimit.Value();
  status.dc_link_voltage = state.dc_link.Value();
  // Battery current from the mechanical power and the copper losses (the estimate of control::DcLinkLimit).
  const std::optional<unit::Current> kBatteryCurrent = BatteryCurrent(isr, kOuter, kTorque);
  status.dc_link_current =
      kBatteryCurrent.has_value() ? kBatteryCurrent->Value() : std::numeric_limits<float>::quiet_NaN();
  status.power_stage_temperature = Kelvin(kTemperatures.bridge);
  status.motor_temperature = Kelvin(MotorTemperature(kTemperatures, kOuter));
  status.wheel = cart_wheel_;
  status.power_stage = static_cast<uint8_t>(ReportedPowerStage());
  status.engaged = engaged_;
  status.limp_home = cart_mode_ == CartMode::kLimpHome;
  status.regen_derated = kOuter.regen_derated;
  status.thermally_derated = kOuter.thermally_derated;
  status.undervoltage_derated = kOuter.undervoltage_derated;
  status.overcurrent_tripped = state.overcurrent_tripped;
  status.overvoltage_tripped = state.overvoltage_tripped;

  std::array<std::byte, unimoc_cart_DriveStatus_0_3_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
  std::size_t size = buffer.size();
  if (unimoc_cart_DriveStatus_0_3_serialize_(&status, reinterpret_cast<uint8_t*>(buffer.data()), &size) >=
      0) {
    (void)node_->Publish(drive_status_, std::span<const std::byte>{buffer.data(), size});
  }
}

cyphal::CommandResult DriveNode::StartHoming() noexcept {
  if (!engaged_ || setpoint_.mode != cyphal::ControlMode::kPosition) {
    return {cyphal::cmd::kStatusBadState, "engage in position control first"};
  }
  if (!(applied_settings_.pos_homing_current > unit::Current{})) {
    return {cyphal::cmd::kStatusBadState, "homing off: homing_current is 0"};
  }
  if (!(unit::Abs(applied_settings_.pos_homing_speed) > unit::AngularVelocity{})) {
    return {cyphal::cmd::kStatusBadState, "homing off: homing_speed is 0"};
  }
  if (OuterLoop::Instance().Status().homing == control::HomingState::kSearching) {
    return {cyphal::cmd::kStatusBadState, "homing runs already"};
  }
  OuterLoop::Instance().StartHoming();
  (void)node_->Log(cyphal::Severity::kInfo, "homing started");
  return {cyphal::cmd::kStatusSuccess, ""};
}

void DriveNode::PublishHoming(const uint64_t now_us) noexcept {
  const control::HomingState kState = OuterLoop::Instance().Status().homing;
  if (homing_published_ && kState == last_homing_ && now_us < next_homing_us_) {
    return;
  }
  const bool kSearching = kState == control::HomingState::kSearching;
  next_homing_us_ = now_us + (kSearching ? kHomingActivePeriodUs : kHomingIdlePeriodUs);
  last_homing_ = kState;
  homing_published_ = true;

  uavcan_primitive_scalar_Natural8_1_0 message{};
  message.value = static_cast<uint8_t>(kState);
  std::array<std::byte, uavcan_primitive_scalar_Natural8_1_0_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
  std::size_t size = buffer.size();
  if (uavcan_primitive_scalar_Natural8_1_0_serialize_(&message,
                                                      reinterpret_cast<uint8_t*>(buffer.data()),
                                                      &size) >= 0) {
    (void)node_->Publish(homing_publisher_, std::span<const std::byte>{buffer.data(), size});
  }
}

void DriveNode::PublishCommissioning(const uint64_t now_us) noexcept {
  unimoc_drive_CommissioningStatus_0_1 status{};
  if (!commissioning_.Due(now_us, status)) {
    return;
  }
  std::array<std::byte, unimoc_drive_CommissioningStatus_0_1_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
  std::size_t size = buffer.size();
  if (unimoc_drive_CommissioningStatus_0_1_serialize_(&status,
                                                      reinterpret_cast<uint8_t*>(buffer.data()),
                                                      &size) >= 0) {
    (void)node_->Publish(commissioning_publisher_, std::span<const std::byte>{buffer.data(), size});
  }
}

void DriveNode::UpdateStatus() noexcept {
  const PowerStageState kState = ReportedPowerStage();
  cyphal::Health health = cyphal::Health::kNominal;
  if (!board_.verdict.ready) {
    health = cyphal::Health::kWarning;  // the drive cannot run: no power board or gate supply
  } else if (emergency_stop_) {
    health = cyphal::Health::kCaution;
  } else if (kState == PowerStageState::kFault || CurrentControlIsr::Instance().Tripped()) {
    health = cyphal::Health::kAdvisory;
  }
  node_->SetHealth(health);
  // Vendor status (docs/gui_plan.md, section 3): bits 0..2 power stage state, then the flags.
  namespace bits = cyphal::vendor_status;
  const auto kFlag = [](const bool set, const uint8_t bit) { return set ? bit : uint8_t{0U}; };
  node_->SetVendorStatus(static_cast<uint8_t>(
      (static_cast<uint8_t>(kState) & bits::kPowerStageMask) | kFlag(engaged_, bits::kEngaged) |
      kFlag(CurrentControlIsr::Instance().Tripped(), bits::kTripLatched) |
      kFlag(emergency_stop_, bits::kEmergencyStop) | kFlag(settings_waiting_, bits::kSettingsPending) |
      kFlag(HasLocalControl(), bits::kLocalControl)));
}

}  // namespace unimoc::drive
