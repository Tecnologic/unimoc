/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file vdc_platform.cpp
 *    @brief The VDC on native_sim: the slcan pseudo terminals and the node-ID of the command line.
 *
 *    With the e-bike (CONFIG_UNIMOC_EBIKE) the simulated rider and display
 *    (sim_ebike.hpp) are set by volatile registers (`unimoc.sim.pedal_*`,
 *    `unimoc.sim.display_*`), for pytest and yakut.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#include "vdc_platform.hpp"
#include <zephyr/kernel.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string_view>
#include "cyphal/register_value.hpp"
#include "sim_cmdline.h"
#include "sim_ebike.hpp"
#include "slcan_ports.hpp"

namespace unimoc::hardware {

namespace {

using unit::operator""_Nm;
using unit::operator""_rad_per_s;

constexpr float kInf = std::numeric_limits<float>::infinity();

std::span<cyphal::CanMedia* const> g_interfaces;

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
     cyphal::RegisterEffect::kImmediate,
     "Crank speed of the simulated rider; 0: the crank stands still"},
    {"N m",
     -10.0F,
     200.0F,
     cyphal::RegisterEffect::kImmediate,
     "Mean reading of the simulated torque sensor; at standstill the sensor offset the VDC learns"},
    {{},
     -kInf,
     kInf,
     cyphal::RegisterEffect::kImmediate,
     "1: the simulated display polls the VDC; 0: it falls silent"},
    {{}, 0.0F, 7.0F, cyphal::RegisterEffect::kImmediate, "Assist level the simulated display requests"},
    {"km/h", 10.0F, 63.0F, cyphal::RegisterEffect::kImmediate, "Speed limit the simulated display requests"},
    {{}, -kInf, kInf, cyphal::RegisterEffect::kImmediate, "1: the simulated display asks for the light"},
    {"frames",
     -kInf,
     kInf,
     cyphal::RegisterEffect::kImmediate,
     "Status frames the VDC sent to the simulated display"},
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

  [[nodiscard]] cyphal::RegisterFlags Read(const std::size_t index,
                                           cyphal::RegisterValue& value) const noexcept override {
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

  [[nodiscard]] cyphal::RegisterWriteResult Write(const std::size_t index,
                                                  const cyphal::RegisterValue& value) noexcept override {
    const auto kNumber = cyphal::GetNumber(value);
    if (!kNumber.has_value()) {
      return cyphal::RegisterWriteResult::kTypeMismatch;
    }
    const float kValue = *kNumber;
    if (!std::isfinite(kValue)) {
      return cyphal::RegisterWriteResult::kOutOfRange;
    }
    const cyphal::RegisterDescription& limits = kRiderDescriptions[index];
    if (kValue < limits.minimum || kValue > limits.maximum) {
      return cyphal::RegisterWriteResult::kOutOfRange;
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
        return cyphal::RegisterWriteResult::kReadOnly;
    }
    Apply(static_cast<RiderRegister>(index));
    return cyphal::RegisterWriteResult::kAccepted;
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

}  // namespace

void VdcPlatformInit() noexcept { g_interfaces = sim::StartSlcanPorts(); }

std::span<cyphal::CanMedia* const> VdcPlatformInterfaces() noexcept { return g_interfaces; }

void VdcPlatformStart(cyphal::CyphalNode& node) noexcept {
  if (IS_ENABLED(CONFIG_UNIMOC_EBIKE)) {
    (void)node.AddRegisterProvider(g_rider_registers);
  }
}

uint8_t VdcPlatformNodeId(const uint8_t configured) noexcept {
  // --node-id=<n> as for the simulated drive; a value above 127 requests plug-and-play.
  const int32_t kNodeId = UnimocSimNodeIdOption();
  return (kNodeId >= 0) ? static_cast<uint8_t>(std::min<int32_t>(kNodeId, 255)) : configured;
}

}  // namespace unimoc::hardware
