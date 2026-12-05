/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file vdc_node.cpp
 *    @brief Cyphal application of the vehicle dynamics controller (VDC).
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#include "vdc_node.hpp"
#include <reg/udral/service/common/Readiness_0_1.h>
#include <uavcan/si/unit/torque/Scalar_1_0.h>
#include <unimoc/cart/DriveStatus_0_3.h>
#include <unimoc/cart/PedalState_0_1.h>
#include <unimoc/cart/WheelCommand_0_1.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <span>
#include "cyphal/cyphal_interface.hpp"
#include "torque_split.hpp"

namespace unimoc::vdc {

namespace {

using vehicle::Index;
using vehicle::kWheelCount;
using vehicle::kWheels;
using vehicle::Wheel;

enum class Register : uint8_t {
  kNodeId,
  kWheelCommandId,
  kWheelCommandType,
  kDriveStatusId,
  kDriveStatusType,
  kReadinessFrontLeftId,
  kReadinessFrontRightId,
  kReadinessRearLeftId,
  kReadinessRearRightId,
  kReadinessFrontLeftType,
  kReadinessFrontRightType,
  kReadinessRearLeftType,
  kReadinessRearRightType,
  kDriveNodeIds,
  kEngage,
  kTorqueRequest,
  kFrontShare,
  kCycleRate,
  kReadinessRate,
  kStatusTimeout,
  kDriveAvailable,
  kWheelSpeed,
  kEstimatedTorque,
  kWheelTorque,
  kPedalStateId,
  kPedalStateType,
  kPedalControl,
  kPedalTimeout,
  kRiderInput,
  kGear,
  kActiveGear,
  kGearRelease,
  kDriveTorque,
  kBrakeTorque,
  kReverseSpeedLimit,
  kReverseAcceleration,
  kGear1SpeedLimit,
  kGear1Acceleration,
  kGear2SpeedLimit,
  kGear2Acceleration,
  kGear3SpeedLimit,
  kGear3Acceleration,
  kCartSpeed,
  kRollingRadius,
  kGeneratorNodeId,
  kGeneratorResistance,
  kGeneratorAssistRatio,
  kGeneratorCoasterSpeed,
  kGeneratorCoasterResistance,
  kGeneratorCoasterTorque,
  kGeneratorPedalPower,
  kGeneratorTorqueId,
  kGeneratorTorqueType,
  kReadinessGeneratorId,
  kReadinessGeneratorType,
  kCount,
};

constexpr std::array<std::string_view, static_cast<std::size_t>(Register::kCount)> kNames{
    cyphal::reg::kNodeId,
    cyphal::reg::kPubWheelCommandId,
    cyphal::reg::kPubWheelCommandType,
    cyphal::reg::kSubDriveStatusId,
    cyphal::reg::kSubDriveStatusType,
    cyphal::reg::kPubReadinessFrontLeftId,
    cyphal::reg::kPubReadinessFrontRightId,
    cyphal::reg::kPubReadinessRearLeftId,
    cyphal::reg::kPubReadinessRearRightId,
    cyphal::reg::kPubReadinessFrontLeftType,
    cyphal::reg::kPubReadinessFrontRightType,
    cyphal::reg::kPubReadinessRearLeftType,
    cyphal::reg::kPubReadinessRearRightType,
    cyphal::reg::kVehicleDriveNodeIds,
    cyphal::reg::kVehicleEngage,
    cyphal::reg::kVehicleTorqueRequest,
    cyphal::reg::kVehicleFrontShare,
    cyphal::reg::kVehicleCycleRate,
    cyphal::reg::kVehicleReadinessRate,
    cyphal::reg::kVehicleStatusTimeout,
    cyphal::reg::kVehicleDriveAvailable,
    cyphal::reg::kVehicleWheelSpeed,
    cyphal::reg::kVehicleEstimatedTorque,
    cyphal::reg::kVehicleWheelTorque,
    cyphal::reg::kSubPedalStateId,
    cyphal::reg::kSubPedalStateType,
    cyphal::reg::kVehiclePedalControl,
    cyphal::reg::kVehiclePedalTimeout,
    cyphal::reg::kVehicleRiderInput,
    cyphal::reg::kVehicleGear,
    cyphal::reg::kVehicleActiveGear,
    cyphal::reg::kVehicleGearRelease,
    cyphal::reg::kVehicleDriveTorque,
    cyphal::reg::kVehicleBrakeTorque,
    cyphal::reg::kVehicleReverseSpeedLimit,
    cyphal::reg::kVehicleReverseAcceleration,
    cyphal::reg::kVehicleGear1SpeedLimit,
    cyphal::reg::kVehicleGear1Acceleration,
    cyphal::reg::kVehicleGear2SpeedLimit,
    cyphal::reg::kVehicleGear2Acceleration,
    cyphal::reg::kVehicleGear3SpeedLimit,
    cyphal::reg::kVehicleGear3Acceleration,
    cyphal::reg::kVehicleCartSpeed,
    cyphal::reg::kVehicleRollingRadius,
    cyphal::reg::kVehicleGeneratorNodeId,
    cyphal::reg::kVehicleGeneratorResistance,
    cyphal::reg::kVehicleGeneratorAssistRatio,
    cyphal::reg::kVehicleGeneratorCoasterSpeed,
    cyphal::reg::kVehicleGeneratorCoasterResistance,
    cyphal::reg::kVehicleGeneratorCoasterTorque,
    cyphal::reg::kVehicleGeneratorPedalPower,
    cyphal::reg::kPubGeneratorTorqueId,
    cyphal::reg::kPubGeneratorTorqueType,
    cyphal::reg::kPubReadinessGeneratorId,
    cyphal::reg::kPubReadinessGeneratorType,
};

using cyphal::RegisterEffect;
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr std::array<cyphal::RegisterDescription, kNames.size()> kDescriptions{{
    {{}, 0.0F, 127.0F, RegisterEffect::kRestart, "Node-ID of the VDC"},
    {{}, 0.0F, 8191.0F, RegisterEffect::kRestart, "Wheel command subject"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "Type of the wheel command"},
    {{}, 0.0F, 8191.0F, RegisterEffect::kRestart, "Drive status subject"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "Type of the drive status"},
    {{}, 0.0F, 65535.0F, RegisterEffect::kImmediate, "Readiness subject of the front left drive"},
    {{}, 0.0F, 65535.0F, RegisterEffect::kImmediate, "Readiness subject of the front right drive"},
    {{}, 0.0F, 65535.0F, RegisterEffect::kImmediate, "Readiness subject of the rear left drive"},
    {{}, 0.0F, 65535.0F, RegisterEffect::kImmediate, "Readiness subject of the rear right drive"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "Type of the readiness"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "Type of the readiness"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "Type of the readiness"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "Type of the readiness"},
    {{}, 0.0F, 255.0F, RegisterEffect::kImmediate, "Node-ID of the drive of each wheel; 255: none"},
    {{}, 0.0F, 1.0F, RegisterEffect::kImmediate, "1: arm the drives (ENGAGED), 0: STANDBY"},
    {"N m", -kInf, kInf, RegisterEffect::kImmediate, "Total wheel torque, positive forward"},
    {{}, 0.0F, 1.0F, RegisterEffect::kImmediate, "Share of the front axle"},
    {"Hz", 1.0F, 1000.0F, RegisterEffect::kImmediate, "Wheel command rate"},
    {"Hz", 1.0F, 100.0F, RegisterEffect::kImmediate, "Readiness rate"},
    {"s", 0.001F, 10.0F, RegisterEffect::kImmediate, "Age after which a drive status counts as lost"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "1 per wheel whose drive follows the VDC"},
    {"rad/s", -kInf, kInf, RegisterEffect::kImmediate, "Wheel speed of each drive status"},
    {"N m", -kInf, kInf, RegisterEffect::kImmediate, "Torque estimate of each drive status"},
    {"N m", -kInf, kInf, RegisterEffect::kImmediate, "Torque of each wheel in the last wheel command"},
    {{}, 0.0F, 8191.0F, RegisterEffect::kRestart, "Pedal state subject"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "Type of the pedal state"},
    {{}, 0.0F, 1.0F, RegisterEffect::kImmediate, "1: torque from the pedals, 0: from the torque request"},
    {"s", 0.001F, 10.0F, RegisterEffect::kImmediate, "Age after which the pedal state counts as lost"},
    {{}, 0.0F, 2.0F, RegisterEffect::kImmediate, "Rider input: 0 none, 1 pedals, 2 pedal generator"},
    {{}, -1.0F, 3.0F, RegisterEffect::kImmediate, "Requested gear: -1 reverse, 0 neutral, 1 to 3"},
    {{}, -1.0F, 3.0F, RegisterEffect::kImmediate, "Gear in effect"},
    {{}, 1.0F, 3.0F, RegisterEffect::kImmediate, "Highest released forward gear, volatile"},
    {"N m", 0.0F, kInf, RegisterEffect::kImmediate, "Total wheel torque of the full drive pedal"},
    {"N m", 0.0F, kInf, RegisterEffect::kImmediate, "Total wheel torque of the fully pressed brake pedal"},
    {"m/s", 0.0F, kInf, RegisterEffect::kImmediate, "Speed limit of the reverse gear"},
    {"m/s^2", 0.0F, kInf, RegisterEffect::kImmediate, "Speed ramp of the reverse gear, 0: none"},
    {"m/s", 0.0F, kInf, RegisterEffect::kImmediate, "Speed limit of the first gear"},
    {"m/s^2", 0.0F, kInf, RegisterEffect::kImmediate, "Speed ramp of the first gear, 0: none"},
    {"m/s", 0.0F, kInf, RegisterEffect::kImmediate, "Speed limit of the second gear"},
    {"m/s^2", 0.0F, kInf, RegisterEffect::kImmediate, "Speed ramp of the second gear, 0: none"},
    {"m/s", 0.0F, kInf, RegisterEffect::kImmediate, "Speed limit of the third gear"},
    {"m/s^2", 0.0F, kInf, RegisterEffect::kImmediate, "Speed ramp of the third gear, 0: none"},
    {"m/s",
     -kInf,
     kInf,
     RegisterEffect::kImmediate,
     "Speed of the cart: mean wheel speed times rolling radius"},
    {"m/rad",
     0.01F,
     2.0F,
     RegisterEffect::kImmediate,
     "Rolling radius of the wheels, ground travel per radian"},
    {{}, 0.0F, 255.0F, RegisterEffect::kImmediate, "Node-ID of the pedal generator; 255: none"},
    {"N m s/rad", 0.0F, kInf, RegisterEffect::kImmediate, "Braking torque of the generator per shaft speed"},
    {{}, 0.0F, 20.0F, RegisterEffect::kImmediate, "Wheel power per pedal power added to the torque request"},
    {"rad/s",
     0.0F,
     kInf,
     RegisterEffect::kImmediate,
     "Backward generator speed of the coaster brake, 0: none"},
    {"N m s/rad",
     0.0F,
     kInf,
     RegisterEffect::kImmediate,
     "Pedal resistance holding the cranks for the coaster brake"},
    {"N m",
     0.0F,
     kInf,
     RegisterEffect::kImmediate,
     "Holding torque of the generator at the full coaster brake"},
    {"W", -kInf, kInf, RegisterEffect::kImmediate, "Pedal power the generator takes"},
    {{}, 0.0F, 8191.0F, RegisterEffect::kRestart, "Braking torque subject of the generator"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "Type of the generator torque"},
    {{}, 0.0F, 65535.0F, RegisterEffect::kImmediate, "Readiness subject of the generator"},
    {{}, -kInf, kInf, RegisterEffect::kImmediate, "Type of the readiness"},
}};

constexpr std::string_view kReadinessType = "reg.udral.service.common.Readiness.0.1";

/// A duration in microseconds as a time.
[[nodiscard]] unit::Time Microseconds(const uint64_t duration_us) noexcept {
  return 1.0e-6_s * static_cast<float>(duration_us);
}

/// A pedal of unimoc.cart.PedalState.
[[nodiscard]] vehicle::PedalChannels PedalOf(const float first,
                                             const float second,
                                             const bool plausible) noexcept {
  return vehicle::PedalChannels{{unit::Ratio{first}, unit::Ratio{second}}, plausible};
}

[[nodiscard]] const uint8_t* InputBytes(const std::span<const std::byte> payload) noexcept {
  return reinterpret_cast<const uint8_t*>(payload.data());
}

/// Period of a rate [us]; 0 for a rate that is not positive.
[[nodiscard]] uint64_t PeriodMicroseconds(const unit::Frequency rate) noexcept {
  return (rate > unit::Frequency{}) ? static_cast<uint64_t>(1.0e6F / rate.Value()) : 0U;
}

/// Advances a deadline; true when it was due.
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

void SetNatural8Array(cyphal::RegisterValue& value, const vehicle::PerWheel<uint8_t>& numbers) noexcept {
  uavcan_register_Value_1_0_select_natural8_(&value);
  std::copy(numbers.begin(), numbers.end(), std::begin(value.natural8.value.elements));
  value.natural8.value.count = numbers.size();
}

void SetReal32Array(cyphal::RegisterValue& value, const vehicle::PerWheel<float>& numbers) noexcept {
  uavcan_register_Value_1_0_select_real32_(&value);
  std::copy(numbers.begin(), numbers.end(), std::begin(value.real32.value.elements));
  value.real32.value.count = numbers.size();
}

/// A per-wheel value of the drive status as floats for a register.
template <typename Get>
[[nodiscard]] vehicle::PerWheel<float> PerWheelFloats(Get get) noexcept {
  vehicle::PerWheel<float> numbers{};
  for (const Wheel kWheel : kWheels) {
    numbers[Index(kWheel)] = get(kWheel);
  }
  return numbers;
}

/// The node-IDs of a natural8[4] (or any integer array of four) register value.
[[nodiscard]] std::optional<vehicle::PerWheel<uint8_t>> GetNodeIds(
    const cyphal::RegisterValue& value) noexcept {
  if (!uavcan_register_Value_1_0_is_natural8_(&value) || value.natural8.value.count != kWheelCount) {
    return std::nullopt;
  }
  vehicle::PerWheel<uint8_t> ids{};
  for (std::size_t i = 0U; i < kWheelCount; ++i) {
    const uint8_t kId = value.natural8.value.elements[i];
    if (kId > 127U && kId != kNoDrive) {
      return std::nullopt;
    }
    ids[i] = kId;
  }
  return ids;
}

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

}  // namespace

uint16_t VdcNode::ReadinessPort(const Wheel wheel) const noexcept {
  const uint8_t kNodeId = parameters_.drive_node_ids[Index(wheel)];
  return (kNodeId == kNoDrive) ? cyphal::kUnsetPortId
                               : cyphal::EffectiveReadinessId(cyphal::kReadinessFollowsNodeId, kNodeId);
}

vehicle::PerWheel<bool> VdcNode::Fitted() const noexcept {
  vehicle::PerWheel<bool> fitted{};
  for (const Wheel kWheel : kWheels) {
    fitted[Index(kWheel)] = parameters_.drive_node_ids[Index(kWheel)] != kNoDrive;
  }
  return fitted;
}

uint16_t VdcNode::GeneratorReadinessPort() const noexcept {
  return (parameters_.generator_node_id == kNoDrive)
             ? cyphal::kUnsetPortId
             : cyphal::EffectiveReadinessId(cyphal::kReadinessFollowsNodeId, parameters_.generator_node_id);
}

bool VdcNode::Start(const uint8_t node_id, const uint64_t now_us) noexcept {
  now_us_ = now_us;
  // The wheel command has the highest priority of the cart, the readiness after it (system plan 6.2).
  wheel_command_ = cyphal::Publisher{cyphal::kSubWheelCommand, cyphal::Priority::kImmediate, 0U};
  generator_torque_publisher_ =
      cyphal::Publisher{cyphal::kPubGeneratorTorque, cyphal::Priority::kImmediate, 0U};
  bool started = node_->AddRegisterProvider(*this);
  started =
      node_->Subscribe(cyphal::kPubDriveStatus, unimoc_cart_DriveStatus_0_3_EXTENT_BYTES_, *this) && started;
  started =
      node_->Subscribe(cyphal::kSubPedalState, unimoc_cart_PedalState_0_1_EXTENT_BYTES_, *this) && started;
  pedal_map_.Configure(parameters_.pedal_map);
  started = node_->AddPublisher(wheel_command_) && started;
  started = node_->AddPublisher(generator_torque_publisher_) && started;
  for (const Wheel kWheel : kWheels) {
    started =
        node_->AddPublisher(cyphal::Publisher{ReadinessPort(kWheel), cyphal::Priority::kHigh, 0U}) && started;
  }
  started = node_->Start(node_id, now_us) && started;
  node_->SetMode(cyphal::Mode::kOperational);
  ApplyTiming();
  next_cycle_us_ = now_us;
  next_readiness_us_ = now_us;
  UpdateHealth(now_us);
  return started;
}

void VdcNode::Spin(const uint64_t now_us) noexcept {
  now_us_ = now_us;
  node_->Spin(now_us);  // dispatches the drive status and the register writes
  if (Due(readiness_period_us_, now_us, next_readiness_us_)) {
    PublishReadiness();
  }
  if (Due(cycle_period_us_, now_us, next_cycle_us_)) {
    UpdateCoaster(now_us);
    PublishWheelCommand(now_us);
    PublishGeneratorTorque(now_us);
  }
  UpdateHealth(now_us);
}

void VdcNode::ApplyTiming() noexcept {
  cycle_period_us_ = PeriodMicroseconds(parameters_.cycle_rate);
  readiness_period_us_ = PeriodMicroseconds(parameters_.readiness_rate);
  drives_.SetTimeout(static_cast<uint64_t>(parameters_.status_timeout.Value() * 1.0e6F));
}

void VdcNode::OnMessage(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  if (transfer.port_id == cyphal::kPubDriveStatus) {
    OnDriveStatus(transfer, now_us);
  } else if (transfer.port_id == cyphal::kSubPedalState) {
    OnPedalState(transfer, now_us);
  }
}

void VdcNode::OnDriveStatus(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  unimoc_cart_DriveStatus_0_3 status{};
  std::size_t size = transfer.payload.size();
  if (unimoc_cart_DriveStatus_0_3_deserialize_(&status, InputBytes(transfer.payload), &size) < 0 ||
      status.wheel >= kWheelCount) {
    return;
  }
  if (transfer.source_node_id == parameters_.generator_node_id) {
    generator_.wheel_speed = unit::AngularVelocity{status.wheel_speed};
    generator_.estimated_torque = unit::Torque{status.estimated_torque};
    generator_.engaged = status.engaged;
    has_generator_ = true;
    generator_us_ = now_us;
    return;
  }
  const Wheel kWheel = vehicle::WheelAt(status.wheel);
  // Only the drive configured for the wheel counts: a second drive with the same wheel index is ignored.
  if (transfer.source_node_id != parameters_.drive_node_ids[Index(kWheel)]) {
    return;
  }
  vehicle::DriveReport report;
  report.wheel_speed = unit::AngularVelocity{status.wheel_speed};
  report.estimated_torque = unit::Torque{status.estimated_torque};
  report.drive_torque_limit = unit::Torque{status.drive_torque_limit};
  report.brake_torque_limit = unit::Torque{status.brake_torque_limit};
  report.engaged = status.engaged;
  report.power_stage_enabled = status.power_stage == unimoc_cart_DriveStatus_0_3_POWER_STAGE_ENABLED;
  report.limp_home = status.limp_home;
  report.tripped = status.overcurrent_tripped || status.overvoltage_tripped;
  drives_.OnReport(kWheel, report, now_us);
}

void VdcNode::OnPedalState(const cyphal::Transfer& transfer, const uint64_t now_us) noexcept {
  unimoc_cart_PedalState_0_1 state{};
  std::size_t size = transfer.payload.size();
  if (unimoc_cart_PedalState_0_1_deserialize_(&state, InputBytes(transfer.payload), &size) < 0) {
    return;
  }
  pedals_.drive = PedalOf(state.drive_pedal[0], state.drive_pedal[1], state.drive_pedal_plausible);
  pedals_.brake = PedalOf(state.brake_pedal[0], state.brake_pedal[1], state.brake_pedal_plausible);
  has_pedals_ = true;
  pedals_us_ = now_us;
}

bool VdcNode::GeneratorFresh(const uint64_t now_us) const noexcept {
  return parameters_.generator_node_id != kNoDrive && has_generator_ && now_us >= generator_us_ &&
         Microseconds(now_us - generator_us_) <= parameters_.status_timeout;
}

unit::Power VdcNode::PedalPower(const uint64_t now_us) const noexcept {
  if (!GeneratorFresh(now_us) || !generator_.engaged) {
    return unit::Power{};
  }
  return vehicle::PedalPower(generator_.estimated_torque, generator_.wheel_speed);
}

unit::Power VdcNode::AssistPower(const uint64_t now_us) const noexcept {
  if (!GeneratorFresh(now_us) || !generator_.engaged || coaster_.Active()) {
    return unit::Power{};
  }
  return vehicle::ForwardPedalPower(generator_.estimated_torque, generator_.wheel_speed);
}

void VdcNode::UpdateCoaster(const uint64_t now_us) noexcept {
  if (parameters_.engage && GeneratorFresh(now_us)) {
    coaster_.Update(parameters_.coaster, generator_.wheel_speed);
  } else {
    coaster_.Reset();
  }
}

RiderInput VdcNode::FreshInput(const uint64_t now_us) const noexcept {
  switch (rider_input_) {
    case RiderInput::kPedals:
      return PedalsFresh(now_us) ? RiderInput::kPedals : RiderInput::kNone;
    case RiderInput::kGenerator:
      return GeneratorFresh(now_us) ? RiderInput::kGenerator : RiderInput::kNone;
    case RiderInput::kNone:
      break;
  }
  return RiderInput::kNone;
}

void VdcNode::SelectInput(const uint64_t now_us, const unit::Velocity speed) noexcept {
  if (FreshInput(now_us) != RiderInput::kNone) {
    return;
  }
  const RiderInput kFound = PedalsFresh(now_us)      ? RiderInput::kPedals
                            : GeneratorFresh(now_us) ? RiderInput::kGenerator
                                                     : RiderInput::kNone;
  // The inserts are exchanged at standstill: while driving, a lost input keeps its place (the cart
  // brakes gently) instead of handing the cart to the other one; the first input is taken at once.
  const bool kStanding =
      !unit::IsFinite(speed) || unit::Abs(speed) <= unit::Abs(parameters_.pedal_map.standstill_speed);
  if (rider_input_ == RiderInput::kNone || kStanding) {
    rider_input_ = kFound;
  }
}

void VdcNode::PublishGeneratorTorque(const uint64_t now_us) noexcept {
  if (parameters_.generator_node_id == kNoDrive) {
    generator_torque_ = unit::Torque{};
    return;
  }
  // Brake only while the VDC engages the generator and knows its speed.
  generator_torque_ =
      (parameters_.engage && GeneratorFresh(now_us))
          ? vehicle::GeneratorTorque(coaster_.ResistanceInEffect(parameters_.coaster,
                                                                 parameters_.generator_resistance),
                                     generator_.wheel_speed)
          : unit::Torque{};
  uavcan_si_unit_torque_Scalar_1_0 command{};
  command.newton_meter = generator_torque_.Value();
  std::array<std::byte, uavcan_si_unit_torque_Scalar_1_0_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
  std::size_t size = buffer.size();
  if (uavcan_si_unit_torque_Scalar_1_0_serialize_(&command,
                                                  reinterpret_cast<uint8_t*>(buffer.data()),
                                                  &size) >= 0) {
    (void)node_->Publish(generator_torque_publisher_, std::span<const std::byte>{buffer.data(), size});
  }
}

unit::Velocity VdcNode::CartSpeed(const uint64_t now_us) const noexcept {
  return drives_.MeanWheelSpeed(now_us) * parameters_.rolling_radius;
}

bool VdcNode::PedalsFresh(const uint64_t now_us) const noexcept {
  return has_pedals_ && now_us >= pedals_us_ &&
         Microseconds(now_us - pedals_us_) <= parameters_.pedal_timeout;
}

unit::Torque VdcNode::TorqueRequest(const uint64_t now_us) noexcept {
  const unit::Time kDt = has_request_cycle_ ? Microseconds(now_us - request_cycle_us_) : unit::Time{};
  has_request_cycle_ = true;
  request_cycle_us_ = now_us;
  // Torque only to drives the VDC engages; a drive engaged by someone else gets zero.
  if (!parameters_.engage) {
    pedal_map_.Reset();
    return unit::Torque{};
  }
  const unit::Torque kAssist = vehicle::AssistTorque(parameters_.assist_ratio,
                                                     AssistPower(now_us),
                                                     drives_.MeanWheelSpeed(now_us),
                                                     parameters_.pedal_map.drive_torque);
  if (!parameters_.pedal_control) {
    return parameters_.torque_request + kAssist;
  }
  const unit::Velocity kSpeed = CartSpeed(now_us);
  SelectInput(now_us, kSpeed);
  // The holding torque of the generator this cycle: its resistance in effect times its speed.
  const unit::Ratio kCoaster =
      GeneratorFresh(now_us)
          ? coaster_
                .BrakeTravel(parameters_.coaster,
                             vehicle::GeneratorTorque(coaster_.ResistanceInEffect(parameters_.coaster,
                                                                                  parameters_
                                                                                      .generator_resistance),
                                                      generator_.wheel_speed))
          : unit::Ratio{};
  switch (FreshInput(now_us)) {
    case RiderInput::kPedals:
      return kAssist + pedal_map_.Update(pedals_, kCoaster, kSpeed, kDt);
    case RiderInput::kGenerator:
      return kAssist + pedal_map_.UpdateBrake(kCoaster, kSpeed, kDt);
    case RiderInput::kNone:
      break;
  }
  return pedal_map_.UpdateLost(kSpeed, kDt);
}

void VdcNode::PublishWheelCommand(const uint64_t now_us) noexcept {
  const unit::Torque kRequest = TorqueRequest(now_us);
  wheel_torques_ = vehicle::SplitTorque(kRequest, parameters_.front_share, drives_.Windows(now_us), Fitted());
  unimoc_cart_WheelCommand_0_1 command{};
  for (const Wheel kWheel : kWheels) {
    command.wheel_torque[Index(kWheel)] = wheel_torques_[Index(kWheel)].Value();
  }
  std::array<std::byte, unimoc_cart_WheelCommand_0_1_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
  std::size_t size = buffer.size();
  if (unimoc_cart_WheelCommand_0_1_serialize_(&command, reinterpret_cast<uint8_t*>(buffer.data()), &size) >=
      0) {
    (void)node_->Publish(wheel_command_, std::span<const std::byte>{buffer.data(), size});
  }
}

void VdcNode::PublishReadiness() noexcept {
  reg_udral_service_common_Readiness_0_1 readiness{};
  readiness.value = parameters_.engage ? reg_udral_service_common_Readiness_0_1_ENGAGED
                                       : reg_udral_service_common_Readiness_0_1_STANDBY;
  std::array<std::byte, reg_udral_service_common_Readiness_0_1_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
  std::size_t size = buffer.size();
  if (reg_udral_service_common_Readiness_0_1_serialize_(&readiness,
                                                        reinterpret_cast<uint8_t*>(buffer.data()),
                                                        &size) < 0) {
    return;
  }
  for (const Wheel kWheel : kWheels) {
    cyphal::Publisher publisher{ReadinessPort(kWheel),
                                cyphal::Priority::kHigh,
                                readiness_transfer_ids_[Index(kWheel)]};
    if (publisher.port_id == cyphal::kUnsetPortId) {
      continue;
    }
    (void)node_->Publish(publisher, std::span<const std::byte>{buffer.data(), size});
    readiness_transfer_ids_[Index(kWheel)] = publisher.next_transfer_id;
  }
  cyphal::Publisher generator{GeneratorReadinessPort(),
                              cyphal::Priority::kHigh,
                              generator_readiness_transfer_id_};
  if (generator.port_id != cyphal::kUnsetPortId) {
    (void)node_->Publish(generator, std::span<const std::byte>{buffer.data(), size});
    generator_readiness_transfer_id_ = generator.next_transfer_id;
  }
}

void VdcNode::OnGearButtons(const vehicle::GearButtonStates& raw, const uint64_t now_us) noexcept {
  constexpr uint64_t kRefusedShowUs = 1000000U;
  const std::optional<vehicle::Gear> kPress = gear_buttons_.Update(raw, now_us);
  if (!kPress.has_value()) {
    return;
  }
  if (*kPress > pedal_map_.Release()) {
    refused_gear_ = *kPress;
    refused_until_us_ = now_us + kRefusedShowUs;
    return;
  }
  refused_gear_ = vehicle::kNoGear;
  pedal_map_.RequestGear(*kPress);
}

vehicle::PerGearButton<bool> VdcNode::GearLamps(const uint64_t now_us) const noexcept {
  const vehicle::Gear kRefused = (now_us < refused_until_us_) ? refused_gear_ : vehicle::kNoGear;
  const vehicle::PerGearButton<vehicle::LampState> kStates =
      vehicle::GearLampStates(pedal_map_.RequestedGear(), pedal_map_.ActiveGear(), kRefused);
  vehicle::PerGearButton<bool> lamps{};
  for (std::size_t i = 0U; i < lamps.size(); ++i) {
    lamps[i] = vehicle::LampLit(kStates[i], now_us);
  }
  return lamps;
}

void VdcNode::UpdateHealth(const uint64_t now_us) noexcept {
  bool nominal = true;
  for (const Wheel kWheel : kWheels) {
    if (parameters_.drive_node_ids[Index(kWheel)] == kNoDrive) {
      continue;
    }
    nominal =
        nominal && (parameters_.engage ? drives_.Available(kWheel, now_us) : drives_.Fresh(kWheel, now_us));
  }
  if (parameters_.pedal_control) {
    // The inserts are exchangeable: one fresh rider input is enough.
    if (parameters_.engage && FreshInput(now_us) == RiderInput::kNone) {
      nominal = false;
    }
  } else if (parameters_.generator_node_id != kNoDrive && !GeneratorFresh(now_us)) {
    nominal = false;
  }
  if (gear_buttons_.Stuck()) {
    nominal = false;
  }
  node_->SetHealth(nominal ? cyphal::Health::kNominal : cyphal::Health::kAdvisory);
}

namespace {

/// The gear of a reverse.* or gear<n>.* register.
[[nodiscard]] vehicle::Gear GearOf(const Register reg) noexcept {
  switch (reg) {
    case Register::kGear1SpeedLimit:
    case Register::kGear1Acceleration:
      return 1;
    case Register::kGear2SpeedLimit:
    case Register::kGear2Acceleration:
      return 2;
    case Register::kGear3SpeedLimit:
    case Register::kGear3Acceleration:
      return 3;
    default:
      return vehicle::kReverse;
  }
}

/// A speed limit register (not an acceleration).
[[nodiscard]] bool IsSpeedLimit(const Register reg) noexcept {
  return reg == Register::kReverseSpeedLimit || reg == Register::kGear1SpeedLimit ||
         reg == Register::kGear2SpeedLimit || reg == Register::kGear3SpeedLimit;
}

/// A whole number in the range of a gear.
[[nodiscard]] std::optional<vehicle::Gear> GearNumber(const std::optional<float> number) noexcept {
  if (!number.has_value() || std::nearbyint(*number) != *number ||
      !vehicle::IsGear(static_cast<int>(*number))) {
    return std::nullopt;
  }
  return static_cast<vehicle::Gear>(*number);
}

}  // namespace

const vehicle::GearLimits& VdcNode::LimitsOf(const std::size_t index) const noexcept {
  return parameters_.pedal_map.gears[vehicle::GearIndex(GearOf(static_cast<Register>(index)))];
}

cyphal::RegisterWriteResult VdcNode::WriteGear(const std::size_t index,
                                               const std::optional<float> number) noexcept {
  const std::optional<vehicle::Gear> kGearNumber = GearNumber(number);
  if (!kGearNumber.has_value()) {
    return cyphal::RegisterWriteResult::kOutOfRange;
  }
  if (static_cast<Register>(index) == Register::kGearRelease) {
    if (*kGearNumber < vehicle::kFirstGear) {
      return cyphal::RegisterWriteResult::kOutOfRange;
    }
    pedal_map_.SetRelease(*kGearNumber);
    return cyphal::RegisterWriteResult::kAccepted;
  }
  // Only a released gear; neutral and reverse are always allowed.
  if (*kGearNumber > pedal_map_.Release()) {
    return cyphal::RegisterWriteResult::kOutOfRange;
  }
  pedal_map_.RequestGear(*kGearNumber);
  return cyphal::RegisterWriteResult::kAccepted;
}

void VdcNode::WritePedalMap(const std::size_t index, const float number) noexcept {
  vehicle::PedalMapParameters& map = parameters_.pedal_map;
  const auto kReg = static_cast<Register>(index);
  if (kReg == Register::kDriveTorque) {
    map.drive_torque = unit::Torque{number};
  } else if (kReg == Register::kBrakeTorque) {
    map.brake_torque = unit::Torque{number};
  } else {
    vehicle::GearLimits& limits = map.gears[vehicle::GearIndex(GearOf(kReg))];
    if (IsSpeedLimit(kReg)) {
      limits.speed_limit = unit::Velocity{number};
    } else {
      limits.acceleration = unit::Acceleration{number};
    }
  }
  pedal_map_.Configure(map);
}

std::size_t VdcNode::Count() const noexcept { return kNames.size(); }

std::string_view VdcNode::Name(const std::size_t index) const noexcept {
  return (index < kNames.size()) ? kNames[index] : std::string_view{};
}

cyphal::RegisterDescription VdcNode::Describe(const std::size_t index) const noexcept {
  return (index < kDescriptions.size()) ? kDescriptions[index] : cyphal::RegisterDescription{};
}

cyphal::RegisterFlags VdcNode::Read(const std::size_t index, cyphal::RegisterValue& value) const noexcept {
  constexpr cyphal::RegisterFlags kReadOnly{false, false};
  constexpr cyphal::RegisterFlags kWritable{true, false};
  switch (static_cast<Register>(index)) {
    case Register::kNodeId:
      cyphal::SetNatural16(value, node_->NodeId());
      return kReadOnly;
    case Register::kWheelCommandId:
      cyphal::SetNatural16(value, wheel_command_.port_id);
      return kReadOnly;
    case Register::kWheelCommandType:
      cyphal::SetString(value, "unimoc.cart.WheelCommand.0.1");
      return kReadOnly;
    case Register::kDriveStatusId:
      cyphal::SetNatural16(value, cyphal::kPubDriveStatus);
      return kReadOnly;
    case Register::kDriveStatusType:
      cyphal::SetString(value, "unimoc.cart.DriveStatus.0.3");
      return kReadOnly;
    case Register::kReadinessFrontLeftId:
    case Register::kReadinessFrontRightId:
    case Register::kReadinessRearLeftId:
    case Register::kReadinessRearRightId:
      cyphal::SetNatural16(value,
                           ReadinessPort(vehicle::WheelAt(
                               index - static_cast<std::size_t>(Register::kReadinessFrontLeftId))));
      return kReadOnly;
    case Register::kReadinessFrontLeftType:
    case Register::kReadinessFrontRightType:
    case Register::kReadinessRearLeftType:
    case Register::kReadinessRearRightType:
      cyphal::SetString(value, kReadinessType);
      return kReadOnly;
    case Register::kDriveNodeIds:
      SetNatural8Array(value, parameters_.drive_node_ids);
      return kWritable;
    case Register::kEngage:
      cyphal::SetBit(value, parameters_.engage);
      return kWritable;
    case Register::kTorqueRequest:
      cyphal::SetReal32(value, parameters_.torque_request.Value());
      return kWritable;
    case Register::kFrontShare:
      cyphal::SetReal32(value, parameters_.front_share.Value());
      return kWritable;
    case Register::kCycleRate:
      cyphal::SetReal32(value, parameters_.cycle_rate.Value());
      return kWritable;
    case Register::kReadinessRate:
      cyphal::SetReal32(value, parameters_.readiness_rate.Value());
      return kWritable;
    case Register::kStatusTimeout:
      cyphal::SetReal32(value, parameters_.status_timeout.Value());
      return kWritable;
    case Register::kDriveAvailable: {
      vehicle::PerWheel<uint8_t> available{};
      for (const Wheel kWheel : kWheels) {
        available[Index(kWheel)] = drives_.Available(kWheel, now_us_) ? 1U : 0U;
      }
      SetNatural8Array(value, available);
      return kReadOnly;
    }
    case Register::kWheelSpeed:
      SetReal32Array(value, PerWheelFloats([this](const Wheel wheel) noexcept {
                       return drives_.Report(wheel).wheel_speed.Value();
                     }));
      return kReadOnly;
    case Register::kEstimatedTorque:
      SetReal32Array(value, PerWheelFloats([this](const Wheel wheel) noexcept {
                       return drives_.Report(wheel).estimated_torque.Value();
                     }));
      return kReadOnly;
    case Register::kWheelTorque:
      SetReal32Array(value, PerWheelFloats([this](const Wheel wheel) noexcept {
                       return wheel_torques_[Index(wheel)].Value();
                     }));
      return kReadOnly;
    case Register::kPedalStateId:
      cyphal::SetNatural16(value, cyphal::kSubPedalState);
      return kReadOnly;
    case Register::kPedalStateType:
      cyphal::SetString(value, "unimoc.cart.PedalState.0.1");
      return kReadOnly;
    case Register::kPedalControl:
      cyphal::SetBit(value, parameters_.pedal_control);
      return kWritable;
    case Register::kPedalTimeout:
      cyphal::SetReal32(value, parameters_.pedal_timeout.Value());
      return kWritable;
    case Register::kRiderInput:
      cyphal::SetNatural8(value, static_cast<uint8_t>(rider_input_));
      return kReadOnly;
    case Register::kGear:
      cyphal::SetInteger8(value, pedal_map_.RequestedGear());
      return kWritable;
    case Register::kActiveGear:
      cyphal::SetInteger8(value, pedal_map_.ActiveGear());
      return kReadOnly;
    case Register::kGearRelease:
      cyphal::SetNatural8(value, static_cast<uint8_t>(pedal_map_.Release()));
      return kWritable;
    case Register::kDriveTorque:
      cyphal::SetReal32(value, parameters_.pedal_map.drive_torque.Value());
      return kWritable;
    case Register::kBrakeTorque:
      cyphal::SetReal32(value, parameters_.pedal_map.brake_torque.Value());
      return kWritable;
    case Register::kReverseSpeedLimit:
    case Register::kGear1SpeedLimit:
    case Register::kGear2SpeedLimit:
    case Register::kGear3SpeedLimit:
      cyphal::SetReal32(value, LimitsOf(index).speed_limit.Value());
      return kWritable;
    case Register::kReverseAcceleration:
    case Register::kGear1Acceleration:
    case Register::kGear2Acceleration:
    case Register::kGear3Acceleration:
      cyphal::SetReal32(value, LimitsOf(index).acceleration.Value());
      return kWritable;
    case Register::kCartSpeed:
      cyphal::SetReal32(value, CartSpeed(now_us_).Value());
      return kReadOnly;
    case Register::kRollingRadius:
      cyphal::SetReal32(value, parameters_.rolling_radius.Value());
      return kWritable;
    case Register::kGeneratorNodeId:
      cyphal::SetNatural8(value, parameters_.generator_node_id);
      return kWritable;
    case Register::kGeneratorResistance:
      cyphal::SetReal32(value, parameters_.generator_resistance.Value());
      return kWritable;
    case Register::kGeneratorAssistRatio:
      cyphal::SetReal32(value, parameters_.assist_ratio.Value());
      return kWritable;
    case Register::kGeneratorCoasterSpeed:
      cyphal::SetReal32(value, parameters_.coaster.speed.Value());
      return kWritable;
    case Register::kGeneratorCoasterResistance:
      cyphal::SetReal32(value, parameters_.coaster.resistance.Value());
      return kWritable;
    case Register::kGeneratorCoasterTorque:
      cyphal::SetReal32(value, parameters_.coaster.full_torque.Value());
      return kWritable;
    case Register::kGeneratorPedalPower:
      cyphal::SetReal32(value, PedalPower(now_us_).Value());
      return kReadOnly;
    case Register::kGeneratorTorqueId:
      cyphal::SetNatural16(value, generator_torque_publisher_.port_id);
      return kReadOnly;
    case Register::kGeneratorTorqueType:
      cyphal::SetString(value, "uavcan.si.unit.torque.Scalar.1.0");
      return kReadOnly;
    case Register::kReadinessGeneratorId:
      cyphal::SetNatural16(value, GeneratorReadinessPort());
      return kReadOnly;
    case Register::kReadinessGeneratorType:
      cyphal::SetString(value, kReadinessType);
      return kReadOnly;
    case Register::kCount:
      break;
  }
  cyphal::SetEmpty(value);
  return kReadOnly;
}

cyphal::RegisterWriteResult VdcNode::WriteGenerator(const std::size_t index,
                                                    const std::optional<float> number) noexcept {
  if (!number.has_value()) {
    return cyphal::RegisterWriteResult::kOutOfRange;
  }
  switch (static_cast<Register>(index)) {
    case Register::kGeneratorNodeId:
      if (std::nearbyint(*number) != *number ||
          (*number > 127.0F && *number != static_cast<float>(kNoDrive))) {
        return cyphal::RegisterWriteResult::kOutOfRange;
      }
      parameters_.generator_node_id = static_cast<uint8_t>(*number);
      has_generator_ = false;  // the status of the old generator does not count for the new one
      break;
    case Register::kGeneratorResistance:
      parameters_.generator_resistance = vehicle::PedalResistance{*number};
      break;
    case Register::kGeneratorCoasterSpeed:
      parameters_.coaster.speed = unit::AngularVelocity{*number};
      break;
    case Register::kGeneratorCoasterResistance:
      parameters_.coaster.resistance = vehicle::PedalResistance{*number};
      break;
    case Register::kGeneratorCoasterTorque:
      parameters_.coaster.full_torque = unit::Torque{*number};
      break;
    default:
      parameters_.assist_ratio = unit::Ratio{*number};
      break;
  }
  return cyphal::RegisterWriteResult::kAccepted;
}

cyphal::RegisterWriteResult VdcNode::Write(const std::size_t index,
                                           const cyphal::RegisterValue& value) noexcept {
  const cyphal::RegisterDescription kDescription = Describe(index);
  const std::optional<float> kNumber = GetBounded(value, kDescription);
  switch (static_cast<Register>(index)) {
    case Register::kDriveNodeIds: {
      const std::optional<vehicle::PerWheel<uint8_t>> kIds = GetNodeIds(value);
      if (!kIds.has_value()) {
        return cyphal::RegisterWriteResult::kOutOfRange;
      }
      parameters_.drive_node_ids = *kIds;
      drives_.Reset();  // the reports of the old drives do not count for the new ones
      return cyphal::RegisterWriteResult::kAccepted;
    }
    case Register::kEngage:
      if (!kNumber.has_value()) {
        return cyphal::RegisterWriteResult::kOutOfRange;
      }
      parameters_.engage = *kNumber != 0.0F;
      next_readiness_us_ = now_us_;  // the drives see the change at once
      return cyphal::RegisterWriteResult::kAccepted;
    case Register::kTorqueRequest:
      if (!kNumber.has_value()) {
        return cyphal::RegisterWriteResult::kOutOfRange;
      }
      parameters_.torque_request = unit::Torque{*kNumber};
      return cyphal::RegisterWriteResult::kAccepted;
    case Register::kFrontShare:
      if (!kNumber.has_value()) {
        return cyphal::RegisterWriteResult::kOutOfRange;
      }
      parameters_.front_share = unit::Ratio{*kNumber};
      return cyphal::RegisterWriteResult::kAccepted;
    case Register::kCycleRate:
    case Register::kReadinessRate:
    case Register::kStatusTimeout:
      if (!kNumber.has_value()) {
        return cyphal::RegisterWriteResult::kOutOfRange;
      }
      if (static_cast<Register>(index) == Register::kCycleRate) {
        parameters_.cycle_rate = unit::Frequency{*kNumber};
      } else if (static_cast<Register>(index) == Register::kReadinessRate) {
        parameters_.readiness_rate = unit::Frequency{*kNumber};
      } else {
        parameters_.status_timeout = unit::Time{*kNumber};
      }
      ApplyTiming();
      return cyphal::RegisterWriteResult::kAccepted;
    case Register::kPedalControl:
      if (!kNumber.has_value()) {
        return cyphal::RegisterWriteResult::kOutOfRange;
      }
      parameters_.pedal_control = *kNumber != 0.0F;
      pedal_map_.Reset();  // a change of the source starts the ramp from zero
      return cyphal::RegisterWriteResult::kAccepted;
    case Register::kPedalTimeout:
      if (!kNumber.has_value()) {
        return cyphal::RegisterWriteResult::kOutOfRange;
      }
      parameters_.pedal_timeout = unit::Time{*kNumber};
      return cyphal::RegisterWriteResult::kAccepted;
    case Register::kGear:
    case Register::kGearRelease:
      return WriteGear(index, kNumber);
    case Register::kDriveTorque:
    case Register::kBrakeTorque:
    case Register::kReverseSpeedLimit:
    case Register::kReverseAcceleration:
    case Register::kGear1SpeedLimit:
    case Register::kGear1Acceleration:
    case Register::kGear2SpeedLimit:
    case Register::kGear2Acceleration:
    case Register::kGear3SpeedLimit:
    case Register::kGear3Acceleration:
      if (!kNumber.has_value()) {
        return cyphal::RegisterWriteResult::kOutOfRange;
      }
      WritePedalMap(index, *kNumber);
      return cyphal::RegisterWriteResult::kAccepted;
    case Register::kRollingRadius:
      if (!kNumber.has_value()) {
        return cyphal::RegisterWriteResult::kOutOfRange;
      }
      parameters_.rolling_radius = unit::LengthPerAngle{*kNumber};
      return cyphal::RegisterWriteResult::kAccepted;
    case Register::kGeneratorNodeId:
    case Register::kGeneratorResistance:
    case Register::kGeneratorAssistRatio:
    case Register::kGeneratorCoasterSpeed:
    case Register::kGeneratorCoasterResistance:
    case Register::kGeneratorCoasterTorque:
      return WriteGenerator(index, kNumber);
    default:
      return cyphal::RegisterWriteResult::kReadOnly;
  }
}

}  // namespace unimoc::vdc
