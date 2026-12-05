/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file vdc_node.hpp
 *    @brief Cyphal application of the vehicle dynamics controller (VDC): readiness of the
 *           drives and the pedal generator, wheel command from a torque request (registers,
 *           pedals, generator assist), the drive status collected.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include "cyphal/node.hpp"
#include "cyphal/register_value.hpp"
#include "drive_monitor.hpp"
#include "gear_buttons.hpp"
#include "pedal_generator.hpp"
#include "pedal_map.hpp"
#include "units.hpp"
#include "wheel.hpp"

/**
 * @namespace unimoc::vdc the VDC, the application of the vehicle node (apps/vehicle)
 */
namespace unimoc::vdc {

using unit::operator""_Hz;
using unit::operator""_Nm;
using unit::operator""_km_per_h;
using unit::operator""_m_per_rad;
using unit::operator""_m_per_s2;
using unit::operator""_ratio;
using unit::operator""_s;

/// Value of a drive node-ID meaning "no drive on this wheel".
inline constexpr uint8_t kNoDrive = 0xFFU;

/**
 * @brief Factory parameters of the pedal map (docs/cart_mechanics_plan.md).
 *
 * The full drive torque in every gear; the gears differ in the speed limit
 * and the speed ramp: reverse 4 km/h, first gear (children, no release) 6
 * km/h, second 12 km/h, third 20 km/h without a ramp.
 */
[[nodiscard]] constexpr vehicle::PedalMapParameters FactoryPedalMap() noexcept {
  vehicle::PedalMapParameters parameters;
  parameters.gears[vehicle::GearIndex(vehicle::kReverse)] = {4.0_km_per_h, 0.5_m_per_s2};
  parameters.gears[vehicle::GearIndex(1)] = {6.0_km_per_h, 0.5_m_per_s2};
  parameters.gears[vehicle::GearIndex(2)] = {12.0_km_per_h, 1.0_m_per_s2};
  parameters.gears[vehicle::GearIndex(3)] = {20.0_km_per_h, 0.0_m_per_s2};
  parameters.drive_torque = 30.0_Nm;
  parameters.brake_torque = 30.0_Nm;
  return parameters;
}

/**
 * @brief Parameters of the VDC, the registers `unimoc.vehicle.*`.
 *
 * The defaults match the simulated cluster (`scripts/sim_cluster.sh`: drive
 * k with node-ID 10 + k on wheel k). Not stored: every start begins with them.
 */
struct VdcParameters {
  /// Node-ID of the drive of each wheel, kNoDrive for none.
  vehicle::PerWheel<uint8_t> drive_node_ids{10U, 11U, 12U, 13U};
  /// The VDC arms its drives and the generator (readiness ENGAGED) instead of holding them in STANDBY.
  bool engage{false};
  /// Total wheel torque, positive forward.
  unit::Torque torque_request;
  /// Share of the front axle, 0 to 1.
  unit::Ratio front_share{0.5_ratio};
  /// Rate of the wheel command (system plan section 6.3: 250 Hz to start).
  unit::Frequency cycle_rate{250.0_Hz};
  /// Rate of the readiness of each drive; well inside the 0.5 s readiness timeout of the drives.
  unit::Frequency readiness_rate{10.0_Hz};
  /// Age after which the drive status of a wheel counts as lost (the drives publish at 50 Hz).
  unit::Time status_timeout{0.1_s};
  /// Rolling radius of the wheels: wheel speed times it is the speed of the cart (4.00-6 tyre).
  unit::LengthPerAngle rolling_radius{0.165_m_per_rad};
  /// The torque request comes from the pedal state instead of torque_request.
  bool pedal_control{false};
  /// Age after which the pedal state counts as lost.
  unit::Time pedal_timeout{0.1_s};
  /// Pedal map: gears, drive and brake torque, speed limits and ramps.
  vehicle::PedalMapParameters pedal_map{FactoryPedalMap()};
  /// Node-ID of the pedal generator, kNoDrive for none.
  uint8_t generator_node_id{kNoDrive};
  /// Braking torque of the generator per shaft speed (the pedal feel).
  vehicle::PedalResistance generator_resistance{0.1F};
  /// Wheel power per pedal power added to the torque request.
  unit::Ratio assist_ratio{1.0_ratio};
  /// The simulated coaster brake of the generator.
  vehicle::CoasterParameters coaster{};
};

/// The rider input of pedal control: the pedal unit or the pedal generator (exchangeable inserts).
enum class RiderInput : uint8_t {
  /// Neither is fresh: brake gently (lost pedal brake).
  kNone = 0U,
  /// The pedal unit: drive and brake pedal, plus the assist and the coaster brake of a generator.
  kPedals = 1U,
  /// The pedal generator alone: the assist drives, the coaster brake brakes.
  kGenerator = 2U,
};

/**
 * @brief The VDC skeleton on a Cyphal node.
 *
 * - Publishes the readiness of each configured drive on 1024 + its node-ID:
 *   ENGAGED while `unimoc.vehicle.engage` is set, STANDBY otherwise.
 * - Collects the unimoc.cart.DriveStatus of the four wheels (vehicle::DriveMonitor).
 * - Publishes the unimoc.cart.WheelCommand at the cycle rate: the torque
 *   request split onto the available wheels (vehicle::SplitTorque()), zero
 *   for every wheel while the VDC does not engage its drives. The request
 *   is `unimoc.vehicle.torque_request`, or with `unimoc.vehicle.pedal_control` the
 *   pedal map of the unimoc.cart.PedalState and the gear (vehicle::PedalMap:
 *   brake first, reverse, speed limit and speed ramp per gear, higher gears
 *   only with the volatile release; a lost pedal state brakes gently).
 * - The pedal generator (`unimoc.vehicle.generator_node_id`, docs/system_plan.md
 *   section 7.2.3) is a drive run as a generator: its readiness follows the
 *   wheel drives, its braking torque (pedal resistance times its speed) goes
 *   out on kPubGeneratorTorque at the cycle rate, and the pedal power of its
 *   drive status times the assist ratio is added to the torque request. A
 *   vehicle with one wheel drive and a generator is a chainless e-bike.
 * - The axles and their drives are the setting `unimoc.vehicle.drive_node_ids`:
 *   the torque split counts only the wheels with a drive, so one drive on an
 *   axle (a bicycle) takes the torque of its axle alone.
 * - Reports the collected state in read-only registers and the node health:
 *   ADVISORY while a configured drive is not available (not fresh, or not
 *   engaged while the VDC engages them) or the pedal state is lost under
 *   pedal control.
 *
 * Runs in the Cyphal thread of the VDC; free of Zephyr headers.
 */
class VdcNode final : public cyphal::MessageListener, public cyphal::RegisterProvider {
 public:
  /// The register providers and subscriptions are added in Start().
  explicit VdcNode(cyphal::CyphalNode& node) noexcept : node_{&node} {}

  /**
   * @brief Adds the registers, ports and publishers and starts the node.
   * @param node_id Node-ID of the VDC, 0 to 127 (larger: plug-and-play).
   * @param now_us Monotonic time [us].
   * @return False when a port could not be added or the node did not start.
   */
  [[nodiscard]] bool Start(uint8_t node_id, uint64_t now_us) noexcept;

  /**
   * @brief Spins the node and publishes what is due.
   * @param now_us Monotonic time [us].
   */
  void Spin(uint64_t now_us) noexcept;

  /**
   * @brief Feeds the gear buttons R, N, 1, 2, 3 of one cycle (call before Spin()).
   *
   * A press requests its gear like a write of `unimoc.vehicle.gear`; a forward
   * gear above the release is refused and its lamp blinks fast for a second.
   * @param raw Raw button states, true while pressed.
   * @param now_us Monotonic time [us].
   */
  void OnGearButtons(const vehicle::GearButtonStates& raw, uint64_t now_us) noexcept;

  /**
   * @brief The lamps of the gear buttons: lit or not, blinking included.
   * @param now_us Monotonic time [us].
   */
  [[nodiscard]] vehicle::PerGearButton<bool> GearLamps(uint64_t now_us) const noexcept;

  /// The parameters in effect.
  [[nodiscard]] const VdcParameters& Parameters() const noexcept { return parameters_; }

  /// The collected drive status.
  [[nodiscard]] const vehicle::DriveMonitor& Drives() const noexcept { return drives_; }

  /// The pedal map (gear, release, last request).
  [[nodiscard]] const vehicle::PedalMap& PedalControl() const noexcept { return pedal_map_; }

  /// Braking torque of the last generator command.
  [[nodiscard]] unit::Torque GeneratorTorqueCommand() const noexcept { return generator_torque_; }

  /// Wheel torques of the last wheel command.
  [[nodiscard]] const vehicle::PerWheel<unit::Torque>& WheelTorques() const noexcept {
    return wheel_torques_;
  }

  /// Readiness subject of the drive of @p wheel, kUnsetPortId without a drive.
  [[nodiscard]] uint16_t ReadinessPort(vehicle::Wheel wheel) const noexcept;

  /// Readiness subject of the generator, kUnsetPortId without one.
  [[nodiscard]] uint16_t GeneratorReadinessPort() const noexcept;

  /// Pedal power of the generator; zero without a fresh, engaged generator.
  [[nodiscard]] unit::Power PedalPower(uint64_t now_us) const noexcept;

  /// The latched rider input of pedal control (system plan section 7.2.3).
  [[nodiscard]] RiderInput Input() const noexcept { return rider_input_; }

  /// The coaster brake of the generator.
  [[nodiscard]] const vehicle::CoasterBrake& Coaster() const noexcept { return coaster_; }

  // cyphal::MessageListener
  void OnMessage(const cyphal::Transfer& transfer, uint64_t now_us) noexcept override;

  // cyphal::RegisterProvider
  [[nodiscard]] std::size_t Count() const noexcept override;
  [[nodiscard]] std::string_view Name(std::size_t index) const noexcept override;
  [[nodiscard]] cyphal::RegisterFlags Read(std::size_t index,
                                           cyphal::RegisterValue& value) const noexcept override;
  [[nodiscard]] cyphal::RegisterWriteResult Write(std::size_t index,
                                                  const cyphal::RegisterValue& value) noexcept override;
  [[nodiscard]] cyphal::RegisterDescription Describe(std::size_t index) const noexcept override;

 private:
  void OnDriveStatus(const cyphal::Transfer& transfer, uint64_t now_us) noexcept;
  void OnPedalState(const cyphal::Transfer& transfer, uint64_t now_us) noexcept;
  /// A fresh status of the generator arrived within the status timeout.
  [[nodiscard]] bool GeneratorFresh(uint64_t now_us) const noexcept;
  /// Publishes the braking torque of the generator.
  void PublishGeneratorTorque(uint64_t now_us) noexcept;

  /// Updates the coaster brake from the generator speed (once per cycle, before the commands).
  void UpdateCoaster(uint64_t now_us) noexcept;

  /// The pedal power that counts for the assist: forward pedaling of an engaged generator only.
  [[nodiscard]] unit::Power AssistPower(uint64_t now_us) const noexcept;

  /// Latches the rider input whose node is fresh; a change only at standstill.
  void SelectInput(uint64_t now_us, unit::Velocity speed) noexcept;

  /// The latched rider input while its node is fresh, else RiderInput::kNone.
  [[nodiscard]] RiderInput FreshInput(uint64_t now_us) const noexcept;
  /// The wheels with a configured drive.
  [[nodiscard]] vehicle::PerWheel<bool> Fitted() const noexcept;
  /// The total torque request of this cycle.
  [[nodiscard]] unit::Torque TorqueRequest(uint64_t now_us) noexcept;
  /// A pedal state arrived and is not older than the pedal timeout.
  [[nodiscard]] bool PedalsFresh(uint64_t now_us) const noexcept;
  /// Speed of the cart: the mean wheel speed of the fresh drives times the rolling radius.
  [[nodiscard]] unit::Velocity CartSpeed(uint64_t now_us) const noexcept;
  void PublishWheelCommand(uint64_t now_us) noexcept;
  void PublishReadiness() noexcept;
  void UpdateHealth(uint64_t now_us) noexcept;
  /// The gear limits a reverse.* or gear<n>.* register addresses.
  [[nodiscard]] const vehicle::GearLimits& LimitsOf(std::size_t index) const noexcept;
  /// Writes a pedal map register and hands the map to the pedal control.
  void WritePedalMap(std::size_t index, float number) noexcept;
  /// Writes the gear or the gear release.
  [[nodiscard]] cyphal::RegisterWriteResult WriteGear(std::size_t index,
                                                      std::optional<float> number) noexcept;
  /// Writes a register of the pedal generator.
  [[nodiscard]] cyphal::RegisterWriteResult WriteGenerator(std::size_t index,
                                                           std::optional<float> number) noexcept;
  /// Applies a changed rate or timeout to the schedule.
  void ApplyTiming() noexcept;

  cyphal::CyphalNode* node_;
  VdcParameters parameters_;
  vehicle::DriveReport generator_{};
  bool has_generator_{false};
  uint64_t generator_us_{0U};
  unit::Torque generator_torque_;
  vehicle::CoasterBrake coaster_;
  RiderInput rider_input_{RiderInput::kNone};
  cyphal::Publisher generator_torque_publisher_;
  uint8_t generator_readiness_transfer_id_{0U};
  vehicle::DriveMonitor drives_;
  vehicle::PerWheel<unit::Torque> wheel_torques_{};
  vehicle::PedalMap pedal_map_;
  vehicle::GearButtons gear_buttons_;
  vehicle::Gear refused_gear_{vehicle::kNoGear};
  uint64_t refused_until_us_{0U};
  vehicle::Pedals pedals_;
  bool has_pedals_{false};
  uint64_t pedals_us_{0U};
  bool has_request_cycle_{false};
  uint64_t request_cycle_us_{0U};
  cyphal::Publisher wheel_command_;
  vehicle::PerWheel<uint8_t> readiness_transfer_ids_{};
  uint64_t now_us_{0U};
  uint64_t cycle_period_us_{0U};
  uint64_t readiness_period_us_{0U};
  uint64_t next_cycle_us_{0U};
  uint64_t next_readiness_us_{0U};
};

}  // namespace unimoc::vdc
