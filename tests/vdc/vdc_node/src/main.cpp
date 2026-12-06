/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file main.cpp
 *    @brief ztest coverage of the VDC node: readiness, wheel command, drive status, registers, generator.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#include <reg/udral/service/common/Readiness_0_1.h>
#include <uavcan/si/unit/torque/Scalar_1_0.h>
#include <unimoc/cart/DriveStatus_0_3.h>
#include <unimoc/cart/PedalState_0_1.h>
#include <unimoc/cart/WheelCommand_0_1.h>
#include <zephyr/ztest.h>
#include <array>
#include <cstddef>
#include <cstdint>
#include <new>
#include <optional>
#include <span>
#include <string_view>
#include "can_test_bus.hpp"
#include "cyphal/canard_transport.hpp"
#include "cyphal/cyphal_interface.hpp"
#include "cyphal/node.hpp"
#include "unimoc_test.hpp"
#include "vdc_node.hpp"

namespace unimoc::vdc::test {
namespace {

using namespace unit;
using unimoc::test::CanTestBus;
using unimoc::test::CanTestMedia;
using vehicle::Index;
using vehicle::kWheels;
using vehicle::Wheel;

constexpr uint8_t kVdcId = 1U;
/// The test node plays every drive: all wheels get its node-ID.
constexpr uint8_t kDrivesId = 20U;
constexpr uint64_t kStepUs = 1'000U;
constexpr Torque kTolerance = 1.0e-2_Nm;  // float16 on the bus

/// Records the readiness and the wheel commands the VDC publishes.
class DriveSide final : public cyphal::MessageListener {
 public:
  void OnMessage(const cyphal::Transfer& transfer, uint64_t /*now_us*/) noexcept override {
    const auto* const kBytes = reinterpret_cast<const uint8_t*>(transfer.payload.data());
    std::size_t size = transfer.payload.size();
    if (transfer.port_id == cyphal::kSubWheelCommand) {
      unimoc_cart_WheelCommand_0_1 command{};
      if (unimoc_cart_WheelCommand_0_1_deserialize_(&command, kBytes, &size) >= 0) {
        ++commands;
        for (const Wheel kWheel : kWheels) {
          torques[Index(kWheel)] = Torque{command.wheel_torque[Index(kWheel)]};
        }
      }
    } else {
      reg_udral_service_common_Readiness_0_1 readiness{};
      if (reg_udral_service_common_Readiness_0_1_deserialize_(&readiness, kBytes, &size) >= 0) {
        ++readiness_count;
        readiness_port = transfer.port_id;
        readiness_value = readiness.value;
      }
    }
  }

  std::size_t commands{0U};
  vehicle::PerWheel<Torque> torques{};
  std::size_t readiness_count{0U};
  uint16_t readiness_port{cyphal::kUnsetPortId};
  uint8_t readiness_value{0xFFU};
};

struct Rig {
  Rig()
      : vdc_media{bus, cyphal::kCanFdMtu},
        drives_media{bus, cyphal::kCanFdMtu},
        vdc_interfaces{&vdc_media},
        drives_interfaces{&drives_media},
        vdc_transport{vdc_arena.bytes, vdc_interfaces},
        drives_transport{drives_arena.bytes, drives_interfaces},
        node{vdc_transport},
        drives{drives_transport},
        vdc{node} {}

  /// Starts both nodes; the VDC takes the test node as the drive of every wheel.
  void Start() {
    zassert_true(vdc.Start(kVdcId, now));
    zassert_true(
        drives.Subscribe(cyphal::kSubWheelCommand, unimoc_cart_WheelCommand_0_1_EXTENT_BYTES_, side));
    zassert_true(drives.Subscribe(cyphal::EffectiveReadinessId(cyphal::kReadinessFollowsNodeId, kDrivesId),
                                  reg_udral_service_common_Readiness_0_1_EXTENT_BYTES_,
                                  side));
    zassert_true(drives.Start(kDrivesId, now));
    WriteNodeIds({kDrivesId, kDrivesId, kDrivesId, kDrivesId});
    Run(1U);  // the transports date their first frames by the clock of their first spin
  }

  /// Advances both nodes by @p steps of 1 ms.
  void Run(const unsigned steps) {
    for (unsigned i = 0U; i < steps; ++i) {
      now += kStepUs;
      vdc.Spin(now);
      drives.Spin(now);
    }
  }

  /// Presses the gear button of @p gear for 50 ms and releases it for 50 ms, both nodes running and the
  /// drives reporting at 2 rad/s.
  void PressGear(const vehicle::Gear gear) {
    vehicle::GearButtonStates states{};
    states[vehicle::GearButton(gear)] = true;
    for (unsigned i = 0U; i < 100U; ++i) {
      if (i % 10U == 0U) {
        for (const Wheel kWheel : kWheels) {
          PublishStatus(kWheel);
        }
      }
      now += kStepUs;
      vdc.OnGearButtons((i < 50U) ? states : vehicle::GearButtonStates{}, now);
      vdc.Spin(now);
      drives.Spin(now);
    }
  }

  /// Whether the lamp of @p gear is lit at some and dark at other samples over the next second.
  [[nodiscard]] bool LampBlinks(const vehicle::Gear gear) const {
    bool lit = false;
    bool dark = false;
    for (uint64_t time_us = now; time_us < now + 1000000U; time_us += 50000U) {
      const bool kLit = vdc.GearLamps(time_us)[vehicle::GearButton(gear)];
      lit = lit || kLit;
      dark = dark || !kLit;
    }
    return lit && dark;
  }

  /// Publishes a drive status of @p wheel from the test node.
  void PublishStatus(const Wheel wheel,
                     const bool engaged = true,
                     const float drive_limit = 50.0F,
                     const float wheel_speed = 2.0F) {
    unimoc_cart_DriveStatus_0_3 status{};
    status.wheel = static_cast<uint8_t>(Index(wheel));
    status.wheel_speed = wheel_speed;
    status.estimated_torque = 3.0F;
    status.drive_torque_limit = drive_limit;
    status.brake_torque_limit = 50.0F;
    status.engaged = engaged;
    status.power_stage = engaged ? unimoc_cart_DriveStatus_0_3_POWER_STAGE_ENABLED
                                 : unimoc_cart_DriveStatus_0_3_POWER_STAGE_DISABLED;
    std::array<std::byte, unimoc_cart_DriveStatus_0_3_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
    std::size_t size = buffer.size();
    zassert_true(unimoc_cart_DriveStatus_0_3_serialize_(&status,
                                                        reinterpret_cast<uint8_t*>(buffer.data()),
                                                        &size) >= 0);
    zassert_true(drives.Publish(status_publisher, std::span<const std::byte>{buffer.data(), size}));
  }

  /// Publishes a pedal state from the test node, both channels of a pedal alike.
  void PublishPedals(const float drive, const float brake) {
    unimoc_cart_PedalState_0_1 state{};
    state.drive_pedal[0] = drive;
    state.drive_pedal[1] = drive;
    state.brake_pedal[0] = brake;
    state.brake_pedal[1] = brake;
    state.drive_pedal_plausible = true;
    state.brake_pedal_plausible = true;
    std::array<std::byte, unimoc_cart_PedalState_0_1_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
    std::size_t size = buffer.size();
    zassert_true(
        unimoc_cart_PedalState_0_1_serialize_(&state, reinterpret_cast<uint8_t*>(buffer.data()), &size) >= 0);
    zassert_true(drives.Publish(pedal_publisher, std::span<const std::byte>{buffer.data(), size}));
  }

  /// For @p cycles of 10 ms: all drives report at @p wheel_speed, the pedals are pressed as given.
  void DriveWithPedals(const float drive,
                       const float brake,
                       const unsigned cycles,
                       const float wheel_speed = 2.0F) {
    for (unsigned i = 0U; i < cycles; ++i) {
      for (const Wheel kWheel : kWheels) {
        PublishStatus(kWheel, true, 50.0F, wheel_speed);
      }
      PublishPedals(drive, brake);
      Run(10U);
    }
  }

  /// All four drives report, then both nodes run for @p steps.
  void ReportAll(const unsigned steps = 5U, const bool engaged = true) {
    for (const Wheel kWheel : kWheels) {
      PublishStatus(kWheel, engaged);
    }
    Run(steps);
  }

  [[nodiscard]] std::optional<std::size_t> Find(const std::string_view name) const {
    for (std::size_t i = 0U; i < vdc.Count(); ++i) {
      if (vdc.Name(i) == name) {
        return i;
      }
    }
    return std::nullopt;
  }

  cyphal::RegisterWriteResult WriteReal(const std::string_view name, const float number) {
    cyphal::RegisterValue value{};
    cyphal::SetReal32(value, number);
    return vdc.Write(Find(name).value(), value);
  }

  cyphal::RegisterWriteResult WriteBit(const std::string_view name, const bool bit) {
    cyphal::RegisterValue value{};
    cyphal::SetBit(value, bit);
    return vdc.Write(Find(name).value(), value);
  }

  cyphal::RegisterWriteResult WriteNodeIds(const vehicle::PerWheel<uint8_t>& ids) {
    cyphal::RegisterValue value{};
    uavcan_register_Value_1_0_select_natural8_(&value);
    for (std::size_t i = 0U; i < ids.size(); ++i) {
      value.natural8.value.elements[i] = ids[i];
    }
    value.natural8.value.count = ids.size();
    return vdc.Write(Find(cyphal::reg::kVehicleDriveNodeIds).value(), value);
  }

  [[nodiscard]] cyphal::RegisterValue Read(const std::string_view name) const {
    cyphal::RegisterValue value{};
    (void)vdc.Read(Find(name).value(), value);
    return value;
  }

  cyphal::CanardArena<32768> vdc_arena;
  cyphal::CanardArena<32768> drives_arena;
  CanTestBus bus;
  CanTestMedia vdc_media;
  CanTestMedia drives_media;
  std::array<cyphal::CanMedia*, 1> vdc_interfaces;
  std::array<cyphal::CanMedia*, 1> drives_interfaces;
  cyphal::CanardTransport vdc_transport;
  cyphal::CanardTransport drives_transport;
  cyphal::CyphalNode node;
  cyphal::CyphalNode drives;
  VdcNode vdc;
  DriveSide side;
  cyphal::Publisher status_publisher{cyphal::kPubDriveStatus, cyphal::Priority::kFast, 0U};
  cyphal::Publisher pedal_publisher{cyphal::kSubPedalState, cyphal::Priority::kFast, 0U};
  uint64_t now{1'000'000U};
};

Rig& MakeRig() {
  alignas(Rig) static std::array<std::byte, sizeof(Rig)> storage;
  static Rig* rig = nullptr;
  if (rig != nullptr) {
    rig->~Rig();
  }
  // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): placement new into static storage.
  rig = new (storage.data()) Rig{};
  return *rig;
}

}  // namespace

ZTEST(vdc_node, test_defaults_and_port_registers) {
  Rig& rig = MakeRig();
  zassert_true(rig.vdc.Start(kVdcId, rig.now));
  // The default drives follow the simulated cluster: node-ID 10 + wheel.
  zexpect_equal(rig.vdc.ReadinessPort(Wheel::kFrontLeft), 1034U);
  zexpect_equal(rig.vdc.ReadinessPort(Wheel::kRearRight), 1037U);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kPubWheelCommandId)).value_or(-1), 110);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kSubDriveStatusId)).value_or(-1), 214);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kPubReadinessRearLeftId)).value_or(-1), 1036);
  zexpect_true(cyphal::GetString(rig.Read(cyphal::reg::kPubWheelCommandType)).value_or("") ==
               "unimoc.cart.WheelCommand.0.1");
  zexpect_true(cyphal::GetString(rig.Read(cyphal::reg::kPubReadinessFrontRightType)).value_or("") ==
               "reg.udral.service.common.Readiness.0.1");
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kNodeId)).value_or(-1), kVdcId);
  // Every register name is unique and every port has its type register.
  for (std::size_t i = 0U; i < rig.vdc.Count(); ++i) {
    for (std::size_t j = i + 1U; j < rig.vdc.Count(); ++j) {
      zexpect_false(rig.vdc.Name(i) == rig.vdc.Name(j));
    }
  }
  zexpect_true(rig.vdc.Name(rig.vdc.Count()).empty());
}

ZTEST(vdc_node, test_standby_and_zero_torque_until_engaged) {
  Rig& rig = MakeRig();
  rig.Start();
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleTorqueRequest, 40.0F),
                cyphal::RegisterWriteResult::kAccepted);
  rig.ReportAll(200U, false);
  zexpect_true(rig.side.readiness_count > 0U);
  zexpect_equal(rig.side.readiness_port, 1024U + kDrivesId);
  zexpect_equal(rig.side.readiness_value, reg_udral_service_common_Readiness_0_1_STANDBY);
  // 250 Hz: about 50 commands in 200 ms, all zero.
  zexpect_true(rig.side.commands >= 45U && rig.side.commands <= 55U,
               "%u commands",
               static_cast<unsigned>(rig.side.commands));
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, 0.0_Nm, kTolerance);
  }
}

ZTEST(vdc_node, test_engaged_drives_get_the_split_torque) {
  Rig& rig = MakeRig();
  rig.Start();
  zexpect_equal(rig.WriteBit(cyphal::reg::kVehicleEngage, true), cyphal::RegisterWriteResult::kAccepted);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleTorqueRequest, 40.0F),
                cyphal::RegisterWriteResult::kAccepted);
  rig.Run(5U);
  zexpect_equal(rig.side.readiness_value, reg_udral_service_common_Readiness_0_1_ENGAGED);
  // Engaged, but no drive status yet: no wheel is available.
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, 0.0_Nm, kTolerance);
  }
  for (unsigned i = 0U; i < 4U; ++i) {
    rig.ReportAll(10U);
  }
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, 10.0_Nm, kTolerance);
  }
  for (const Wheel kWheel : kWheels) {
    zexpect_true(rig.vdc.Drives().Available(kWheel, rig.now));
    UNIMOC_EXPECT_NEAR(rig.vdc.WheelTorques()[Index(kWheel)], 10.0_Nm, kTolerance);
  }
  const cyphal::RegisterValue kAvailable = rig.Read(cyphal::reg::kVehicleDriveAvailable);
  zexpect_equal(kAvailable.natural8.value.count, 4U);
  zexpect_equal(kAvailable.natural8.value.elements[3], 1U);
  const cyphal::RegisterValue kSpeed = rig.Read(cyphal::reg::kVehicleWheelSpeed);
  zexpect_equal(kSpeed.real32.value.count, 4U);
  UNIMOC_EXPECT_NEAR(kSpeed.real32.value.elements[2], 2.0F, 1e-3F);

  // A front share of 0.75 moves torque to the front axle.
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleFrontShare, 0.75F),
                cyphal::RegisterWriteResult::kAccepted);
  rig.ReportAll(10U);
  UNIMOC_EXPECT_NEAR(rig.side.torques[Index(Wheel::kFrontLeft)], 15.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(rig.side.torques[Index(Wheel::kRearRight)], 5.0_Nm, kTolerance);

  // Disengaging zeroes the command and sends STANDBY.
  zexpect_equal(rig.WriteBit(cyphal::reg::kVehicleEngage, false), cyphal::RegisterWriteResult::kAccepted);
  rig.ReportAll(10U);
  zexpect_equal(rig.side.readiness_value, reg_udral_service_common_Readiness_0_1_STANDBY);
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, 0.0_Nm, kTolerance);
  }
}

ZTEST(vdc_node, test_a_lost_drive_moves_the_torque_to_the_other_axle) {
  Rig& rig = MakeRig();
  rig.Start();
  (void)rig.WriteBit(cyphal::reg::kVehicleEngage, true);
  (void)rig.WriteReal(cyphal::reg::kVehicleTorqueRequest, 40.0F);
  rig.ReportAll(10U);
  // The rear right drive stops reporting; after the status timeout (0.1 s) its axle is out.
  for (unsigned i = 0U; i < 20U; ++i) {
    rig.PublishStatus(Wheel::kFrontLeft);
    rig.PublishStatus(Wheel::kFrontRight);
    rig.PublishStatus(Wheel::kRearLeft);
    rig.Run(10U);
  }
  zexpect_false(rig.vdc.Drives().Available(Wheel::kRearRight, rig.now));
  UNIMOC_EXPECT_NEAR(rig.side.torques[Index(Wheel::kRearLeft)], 0.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(rig.side.torques[Index(Wheel::kRearRight)], 0.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(rig.side.torques[Index(Wheel::kFrontLeft)], 20.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(rig.side.torques[Index(Wheel::kFrontRight)], 20.0_Nm, kTolerance);
}

ZTEST(vdc_node, test_status_of_an_unconfigured_node_is_ignored) {
  Rig& rig = MakeRig();
  rig.Start();
  // Only the rear left wheel has the test node as its drive.
  zexpect_equal(rig.WriteNodeIds({10U, 11U, kDrivesId, kNoDrive}), cyphal::RegisterWriteResult::kAccepted);
  zexpect_equal(rig.vdc.ReadinessPort(Wheel::kRearRight), cyphal::kUnsetPortId);
  rig.ReportAll(5U);
  zexpect_false(rig.vdc.Drives().Fresh(Wheel::kFrontLeft, rig.now));
  zexpect_true(rig.vdc.Drives().Fresh(Wheel::kRearLeft, rig.now));
  zexpect_false(rig.vdc.Drives().Fresh(Wheel::kRearRight, rig.now));
}

ZTEST(vdc_node, test_register_writes_are_checked) {
  Rig& rig = MakeRig();
  rig.Start();
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleFrontShare, 1.5F),
                cyphal::RegisterWriteResult::kOutOfRange);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleCycleRate, 0.0F),
                cyphal::RegisterWriteResult::kOutOfRange);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleStatusTimeout, 0.5F),
                cyphal::RegisterWriteResult::kAccepted);
  UNIMOC_EXPECT_NEAR(rig.vdc.Parameters().status_timeout, 0.5_s, 1e-6_s);
  zexpect_equal(rig.WriteNodeIds({200U, 11U, 12U, 13U}), cyphal::RegisterWriteResult::kOutOfRange);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleWheelTorque, 1.0F),
                cyphal::RegisterWriteResult::kReadOnly);
  zexpect_equal(rig.WriteReal(cyphal::reg::kPubWheelCommandId, 300.0F),
                cyphal::RegisterWriteResult::kReadOnly);
}

ZTEST(vdc_node, test_pedal_control_drives_brakes_and_brakes_gently_without_pedals) {
  Rig& rig = MakeRig();
  rig.Start();
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kSubPedalStateId)).value_or(-1), 111);
  zexpect_equal(rig.WriteBit(cyphal::reg::kVehicleEngage, true), cyphal::RegisterWriteResult::kAccepted);
  zexpect_equal(rig.WriteBit(cyphal::reg::kVehiclePedalControl, true),
                cyphal::RegisterWriteResult::kAccepted);
  // The torque request register no longer counts.
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleTorqueRequest, 40.0F),
                cyphal::RegisterWriteResult::kAccepted);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGear, 1.0F), cyphal::RegisterWriteResult::kAccepted);

  // First gear: the speed ramp (0.5 m/s^2) starts gently ...
  rig.DriveWithPedals(1.0F, 0.0F, 10U);
  zexpect_true(rig.vdc.PedalControl().Request() > 3.0_Nm && rig.vdc.PedalControl().Request() < 15.0_Nm);
  // ... but the cart that does not speed up (a slope) gets the full drive torque of 30 N m.
  rig.DriveWithPedals(1.0F, 0.0F, 100U);
  UNIMOC_EXPECT_NEAR(rig.vdc.PedalControl().Request(), 30.0_Nm, kTolerance);
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, 7.5_Nm, kTolerance);
  }
  // 2 rad/s on the factory rolling radius of 0.165 m/rad.
  UNIMOC_EXPECT_NEAR(cyphal::GetNumber(rig.Read(cyphal::reg::kVehicleCartSpeed)).value_or(0.0F),
                     0.33F,
                     1e-4F);

  // Brake first: 30 N m against the motion, whatever the drive pedal says.
  rig.DriveWithPedals(1.0F, 1.0F, 2U);
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, -7.5_Nm, kTolerance);
  }

  // Pedal state lost: brake gently (0.2 of the brake torque).
  rig.ReportAll(10U);
  rig.ReportAll(10U);
  rig.ReportAll(150U);
  rig.ReportAll(10U);
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, -1.5_Nm, kTolerance);
  }
}

ZTEST(vdc_node, test_higher_gears_need_the_release_and_reverse_waits_for_standstill) {
  Rig& rig = MakeRig();
  rig.Start();
  (void)rig.WriteBit(cyphal::reg::kVehicleEngage, true);
  (void)rig.WriteBit(cyphal::reg::kVehiclePedalControl, true);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleGear)).value_or(-9),
                0);  // neutral after start
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleGearRelease)).value_or(-9), 1);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGear, 2.0F), cyphal::RegisterWriteResult::kOutOfRange);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGear, 1.5F), cyphal::RegisterWriteResult::kOutOfRange);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGearRelease, 0.0F),
                cyphal::RegisterWriteResult::kOutOfRange);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGearRelease, 2.0F),
                cyphal::RegisterWriteResult::kAccepted);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGear, 2.0F), cyphal::RegisterWriteResult::kAccepted);
  rig.DriveWithPedals(1.0F, 0.0F, 5U);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleActiveGear)).value_or(-9), 2);

  // Withdrawing the release lowers the gear at once.
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGearRelease, 1.0F),
                cyphal::RegisterWriteResult::kAccepted);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleActiveGear)).value_or(-9), 1);

  // Reverse while moving forward: neutral until the cart stands.
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGear, -1.0F), cyphal::RegisterWriteResult::kAccepted);
  rig.DriveWithPedals(1.0F, 0.0F, 5U);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleActiveGear)).value_or(-9), 0);
  rig.DriveWithPedals(1.0F, 0.0F, 5U, 0.0F);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleActiveGear)).value_or(-9), -1);
  zexpect_true(rig.vdc.PedalControl().Request() < 0.0_Nm);
}

ZTEST(vdc_node, test_pedal_map_registers) {
  Rig& rig = MakeRig();
  rig.Start();
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGear3SpeedLimit, 5.0F),
                cyphal::RegisterWriteResult::kAccepted);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleReverseAcceleration, 0.25F),
                cyphal::RegisterWriteResult::kAccepted);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleBrakeTorque, -1.0F),
                cyphal::RegisterWriteResult::kOutOfRange);
  const vehicle::PedalMapParameters& map = rig.vdc.PedalControl().Parameters();
  UNIMOC_EXPECT_NEAR(map.gears[vehicle::GearIndex(3)].speed_limit, 5.0_m_per_s, 1e-6_m_per_s);
  UNIMOC_EXPECT_NEAR(map.gears[vehicle::GearIndex(vehicle::kReverse)].acceleration,
                     0.25_m_per_s2,
                     1e-6_m_per_s2);
  UNIMOC_EXPECT_NEAR(cyphal::GetNumber(rig.Read(cyphal::reg::kVehicleGear1Acceleration)).value_or(0.0F),
                     0.5F,
                     1e-6F);
  UNIMOC_EXPECT_NEAR(cyphal::GetNumber(rig.Read(cyphal::reg::kVehicleDriveTorque)).value_or(0.0F),
                     30.0F,
                     1e-6F);
  // Factory: 6 km/h in the first gear.
  UNIMOC_EXPECT_NEAR(cyphal::GetNumber(rig.Read(cyphal::reg::kVehicleGear1SpeedLimit)).value_or(0.0F),
                     6.0F / 3.6F,
                     1e-5F);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleActiveGear, 1.0F), cyphal::RegisterWriteResult::kReadOnly);
}

ZTEST(vdc_node, test_rolling_radius_scales_the_cart_speed_into_the_speed_limit) {
  Rig& rig = MakeRig();
  rig.Start();
  UNIMOC_EXPECT_NEAR(cyphal::GetNumber(rig.Read(cyphal::reg::kVehicleRollingRadius)).value_or(0.0F),
                     0.165F,
                     1e-6F);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleRollingRadius, 0.0F),
                cyphal::RegisterWriteResult::kOutOfRange);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleRollingRadius, 1.0F),
                cyphal::RegisterWriteResult::kAccepted);
  (void)rig.WriteBit(cyphal::reg::kVehicleEngage, true);
  (void)rig.WriteBit(cyphal::reg::kVehiclePedalControl, true);
  (void)rig.WriteReal(cyphal::reg::kVehicleGear, 1.0F);
  // 2 rad/s on 1 m/rad: 2 m/s, above the 6 km/h (1.67 m/s) of the first gear plus its band (0.17 m/s):
  // full regenerative braking with the drive torque, the drive pedal pressed or not.
  rig.DriveWithPedals(1.0F, 0.0F, 5U);
  UNIMOC_EXPECT_NEAR(cyphal::GetNumber(rig.Read(cyphal::reg::kVehicleCartSpeed)).value_or(0.0F), 2.0F, 1e-5F);
  UNIMOC_EXPECT_NEAR(rig.vdc.PedalControl().Request(), -30.0_Nm, kTolerance);
}

ZTEST(vdc_node, test_gear_buttons_request_gears_and_light_their_lamps) {
  Rig& rig = MakeRig();
  rig.Start();
  (void)rig.WriteBit(cyphal::reg::kVehicleEngage, true);
  (void)rig.WriteBit(cyphal::reg::kVehiclePedalControl, true);
  zexpect_true(rig.vdc.GearLamps(rig.now)[vehicle::GearButton(vehicle::kNeutral)]);

  // Second gear without the release: refused, its lamp blinks, the gear stays.
  rig.PressGear(2);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleGear)).value_or(-9), 0);
  zexpect_true(rig.LampBlinks(2));

  // First gear: requested and, driving, in effect with its lamp lit.
  rig.PressGear(1);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleGear)).value_or(-9), 1);
  rig.DriveWithPedals(0.5F, 0.0F, 5U);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleActiveGear)).value_or(-9), 1);
  zexpect_true(rig.vdc.GearLamps(rig.now)[vehicle::GearButton(1)]);
  zexpect_false(rig.vdc.GearLamps(rig.now)[vehicle::GearButton(vehicle::kNeutral)]);

  // Reverse while rolling forward: neutral lit, reverse blinks until the cart stands.
  rig.PressGear(vehicle::kReverse);
  rig.DriveWithPedals(0.0F, 0.0F, 2U);
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleActiveGear)).value_or(-9), 0);
  zexpect_true(rig.vdc.GearLamps(rig.now)[vehicle::GearButton(vehicle::kNeutral)]);
  zexpect_true(rig.LampBlinks(vehicle::kReverse));
}

// ----- Pedal generator ----------------------------------------------------------------------------

namespace {

constexpr uint8_t kGeneratorId = 30U;

/// A pedal generator on the bus of a rig: its own node, its drive status, the torque command it receives.
struct Generator final : public cyphal::MessageListener {
  explicit Generator(Rig& rig)
      : media{rig.bus, cyphal::kCanFdMtu},
        interfaces{&media},
        transport{arena.bytes, interfaces},
        node{transport} {
    zassert_true(
        node.Subscribe(cyphal::kPubGeneratorTorque, uavcan_si_unit_torque_Scalar_1_0_EXTENT_BYTES_, *this));
    zassert_true(node.Subscribe(cyphal::EffectiveReadinessId(cyphal::kReadinessFollowsNodeId, kGeneratorId),
                                reg_udral_service_common_Readiness_0_1_EXTENT_BYTES_,
                                *this));
    zassert_true(node.Start(kGeneratorId, rig.now));
  }

  void OnMessage(const cyphal::Transfer& transfer, uint64_t /*now_us*/) noexcept override {
    const auto* const kBytes = reinterpret_cast<const uint8_t*>(transfer.payload.data());
    std::size_t size = transfer.payload.size();
    if (transfer.port_id == cyphal::kPubGeneratorTorque) {
      uavcan_si_unit_torque_Scalar_1_0 command{};
      if (uavcan_si_unit_torque_Scalar_1_0_deserialize_(&command, kBytes, &size) >= 0) {
        torque = Torque{command.newton_meter};
        ++commands;
      }
    } else {
      reg_udral_service_common_Readiness_0_1 readiness{};
      if (reg_udral_service_common_Readiness_0_1_deserialize_(&readiness, kBytes, &size) >= 0) {
        engaged = readiness.value == reg_udral_service_common_Readiness_0_1_ENGAGED;
      }
    }
  }

  /// Publishes the drive status of the generator: its speed and torque estimate.
  void Report(const float speed, const float torque_estimate) {
    unimoc_cart_DriveStatus_0_3 status{};
    status.wheel_speed = speed;
    status.estimated_torque = torque_estimate;
    status.engaged = engaged;
    status.power_stage = engaged ? unimoc_cart_DriveStatus_0_3_POWER_STAGE_ENABLED
                                 : unimoc_cart_DriveStatus_0_3_POWER_STAGE_DISABLED;
    std::array<std::byte, unimoc_cart_DriveStatus_0_3_SERIALIZATION_BUFFER_SIZE_BYTES_> buffer{};
    std::size_t size = buffer.size();
    zassert_true(unimoc_cart_DriveStatus_0_3_serialize_(&status,
                                                        reinterpret_cast<uint8_t*>(buffer.data()),
                                                        &size) >= 0);
    zassert_true(node.Publish(status_publisher, std::span<const std::byte>{buffer.data(), size}));
  }

  void Spin(const uint64_t now_us) { node.Spin(now_us); }

  Torque torque;
  std::size_t commands{0U};
  bool engaged{false};
  cyphal::CanardArena<32768> arena;
  CanTestMedia media;
  std::array<cyphal::CanMedia*, 1> interfaces;
  cyphal::CanardTransport transport;
  cyphal::CyphalNode node;
  cyphal::Publisher status_publisher{cyphal::kPubDriveStatus, cyphal::Priority::kFast, 0U};
};

/// The rear drive and the generator report every 10 ms for @p milliseconds; the generator turns at
/// @p speed with the torque it was commanded.
void Pedal(Rig& rig, Generator& generator, const float speed, const unsigned milliseconds) {
  for (unsigned i = 0U; i < milliseconds / 10U; ++i) {
    rig.PublishStatus(Wheel::kRearLeft);
    generator.Report(speed, generator.torque.Value());
    for (unsigned step = 0U; step < 10U; ++step) {
      rig.Run(1U);
      generator.Spin(rig.now);
    }
  }
}

/// All four drives report at @p wheel_speed and the generator at @p speed every 10 ms for
/// @p milliseconds; with @p pedals the pedal unit reports released pedals as well.
void Ride(Rig& rig,
          Generator& generator,
          const float speed,
          const unsigned milliseconds,
          const float wheel_speed = 2.0F,
          const bool pedals = false) {
  for (unsigned i = 0U; i < milliseconds / 10U; ++i) {
    for (const Wheel kWheel : kWheels) {
      rig.PublishStatus(kWheel, true, 50.0F, wheel_speed);
    }
    if (pedals) {
      rig.PublishPedals(0.0F, 0.0F);
    }
    generator.Report(speed, generator.torque.Value());
    for (unsigned step = 0U; step < 10U; ++step) {
      rig.Run(1U);
      generator.Spin(rig.now);
    }
  }
}

/// The rider input register as a number.
int RiderInputOf(const Rig& rig) {
  return static_cast<int>(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleRiderInput)).value_or(-1));
}

/// A cart with four drives and the generator insert, pedal control, engaged, first gear.
void StartGeneratorCart(Rig& rig) {
  rig.Start();
  zassert_equal(rig.WriteReal(cyphal::reg::kVehicleGeneratorNodeId, kGeneratorId),
                cyphal::RegisterWriteResult::kAccepted);
  zassert_equal(rig.WriteBit(cyphal::reg::kVehiclePedalControl, true),
                cyphal::RegisterWriteResult::kAccepted);
  zassert_equal(rig.WriteReal(cyphal::reg::kVehicleGear, 1.0F), cyphal::RegisterWriteResult::kAccepted);
  zassert_equal(rig.WriteBit(cyphal::reg::kVehicleEngage, true), cyphal::RegisterWriteResult::kAccepted);
}

}  // namespace

ZTEST(vdc_node, test_the_generator_insert_drives_with_the_pedal_power_and_brakes_pedaled_backward) {
  Rig& rig = MakeRig();
  StartGeneratorCart(rig);
  Generator generator{rig};
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGeneratorCoasterSpeed, 2.0F),
                cyphal::RegisterWriteResult::kAccepted);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGeneratorCoasterResistance, 2.0F),
                cyphal::RegisterWriteResult::kAccepted);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGeneratorCoasterTorque, 5.0F),
                cyphal::RegisterWriteResult::kAccepted);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleRiderInput, 1.0F), cyphal::RegisterWriteResult::kReadOnly);

  // Pedaled forward without a pedal unit: the generator is the rider input, the wheels get the pedal
  // power (160 W at 2 rad/s), limited to the drive torque of 30 N m.
  Ride(rig, generator, 40.0F, 300U);
  zexpect_equal(RiderInputOf(rig), static_cast<int>(RiderInput::kGenerator));
  zexpect_equal(rig.vdc.Input(), RiderInput::kGenerator);
  UNIMOC_EXPECT_NEAR(generator.torque, -4.0_Nm, kTolerance);
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, 7.5_Nm, kTolerance);
  }

  // Slowly backward: no coaster brake yet, and backward pedaling never drives.
  Ride(rig, generator, -1.0F, 100U);
  zexpect_false(rig.vdc.Coaster().Active());
  UNIMOC_EXPECT_NEAR(generator.torque, 0.1_Nm, kTolerance);
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, 0.0_Nm, kTolerance);
  }

  // Backward past 2 rad/s: the generator holds the cranks (2 N m s/rad), 8 N m is above the full
  // coaster torque: the full brake of 30 N m against the motion.
  Ride(rig, generator, -4.0F, 100U);
  zexpect_true(rig.vdc.Coaster().Active());
  UNIMOC_EXPECT_NEAR(generator.torque, 8.0_Nm, kTolerance);
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, -7.5_Nm, kTolerance);
  }
  // Held at 1 rad/s backward: 2 N m holding torque, 0.4 of the brake.
  Ride(rig, generator, -1.0F, 100U);
  zexpect_true(rig.vdc.Coaster().Active());
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, -3.0_Nm, kTolerance);
  }
  // The first forward turn ends the coaster brake: the pedal resistance and the assist again.
  Ride(rig, generator, 10.0F, 100U);
  zexpect_false(rig.vdc.Coaster().Active());
  UNIMOC_EXPECT_NEAR(generator.torque, -1.0_Nm, kTolerance);
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, 1.25_Nm, kTolerance);  // 10 W at 2 rad/s, a quarter per wheel
  }
}

ZTEST(vdc_node, test_the_rider_input_changes_only_at_standstill) {
  Rig& rig = MakeRig();
  StartGeneratorCart(rig);
  Generator generator{rig};
  // Both inserts report: the pedal unit comes first, the generator still assists and brakes backward.
  Ride(rig, generator, 0.0F, 100U, 2.0F, true);
  zexpect_equal(rig.vdc.Input(), RiderInput::kPedals);
  Ride(rig, generator, -4.0F, 100U, 2.0F, true);
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, -7.5_Nm, kTolerance);  // the coaster brake works with the pedal unit too
  }
  // The pedal unit drops out while driving: the cart brakes gently, the generator does not take over.
  Ride(rig, generator, 0.0F, 300U);
  zexpect_equal(rig.vdc.Input(), RiderInput::kPedals);
  zexpect_equal(RiderInputOf(rig), static_cast<int>(RiderInput::kPedals));
  for (const Torque kTorque : rig.side.torques) {
    UNIMOC_EXPECT_NEAR(kTorque, -1.5_Nm, kTolerance);  // 0.2 of the brake torque
  }
  // At standstill the generator becomes the rider input.
  Ride(rig, generator, 0.0F, 100U, 0.0F);
  zexpect_equal(rig.vdc.Input(), RiderInput::kGenerator);
}

ZTEST(vdc_node, test_a_bicycle_with_a_pedal_generator_assists_with_the_pedal_power) {
  Rig& rig = MakeRig();
  rig.Start();
  // A chainless bicycle: one drive on the rear wheel, the generator at the cranks.
  zassert_equal(rig.WriteNodeIds({kNoDrive, kNoDrive, kDrivesId, kNoDrive}),
                cyphal::RegisterWriteResult::kAccepted);
  zassert_equal(rig.WriteReal(cyphal::reg::kVehicleGeneratorNodeId, kGeneratorId),
                cyphal::RegisterWriteResult::kAccepted);
  zassert_equal(rig.WriteReal(cyphal::reg::kVehicleGeneratorResistance, 0.1F),
                cyphal::RegisterWriteResult::kAccepted);
  zassert_equal(rig.WriteReal(cyphal::reg::kVehicleGeneratorAssistRatio, 1.0F),
                cyphal::RegisterWriteResult::kAccepted);
  zassert_equal(rig.WriteBit(cyphal::reg::kVehicleEngage, true), cyphal::RegisterWriteResult::kAccepted);
  Generator generator{rig};
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kPubReadinessGeneratorId)).value_or(-1),
                1024 + kGeneratorId);

  // The cranks turn the generator at 40 rad/s: it brakes with 0.1 * 40 = 4 N m, 160 W of pedal power.
  Pedal(rig, generator, 40.0F, 500U);
  zexpect_true(generator.engaged);
  zexpect_true(generator.commands > 0U);
  UNIMOC_EXPECT_NEAR(generator.torque, -4.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(cyphal::GetNumber(rig.Read(cyphal::reg::kVehicleGeneratorPedalPower)).value_or(0.0F) *
                         1.0_W,
                     160.0_W,
                     1.0_W);
  // The rear wheel at 2 rad/s gets the pedal power: 160 W / 2 rad/s = 80 N m, limited to the drive torque.
  UNIMOC_EXPECT_NEAR(rig.side.torques[Index(Wheel::kRearLeft)], 30.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(rig.side.torques[Index(Wheel::kFrontLeft)], 0.0_Nm, kTolerance);
  // Half the ratio: 80 W at 2 rad/s, 40 N m, still above the limit; a tenth: 8 N m.
  zassert_equal(rig.WriteReal(cyphal::reg::kVehicleGeneratorAssistRatio, 0.1F),
                cyphal::RegisterWriteResult::kAccepted);
  Pedal(rig, generator, 40.0F, 100U);
  UNIMOC_EXPECT_NEAR(rig.side.torques[Index(Wheel::kRearLeft)], 8.0_Nm, 0.05_Nm);

  // The cranks stand still: no braking torque, no pedal power, no assist.
  Pedal(rig, generator, 0.0F, 100U);
  UNIMOC_EXPECT_NEAR(generator.torque, 0.0_Nm, kTolerance);
  UNIMOC_EXPECT_NEAR(rig.side.torques[Index(Wheel::kRearLeft)], 0.0_Nm, kTolerance);

  // Disengaged: the generator gets STANDBY and no braking torque.
  zassert_equal(rig.WriteBit(cyphal::reg::kVehicleEngage, false), cyphal::RegisterWriteResult::kAccepted);
  Pedal(rig, generator, 40.0F, 300U);
  zexpect_false(generator.engaged);
  UNIMOC_EXPECT_NEAR(generator.torque, 0.0_Nm, kTolerance);
}

ZTEST(vdc_node, test_a_silent_generator_gets_no_braking_torque_and_gives_no_assist) {
  Rig& rig = MakeRig();
  rig.Start();
  zexpect_equal(cyphal::GetInteger(rig.Read(cyphal::reg::kVehicleGeneratorNodeId)).value_or(-1), kNoDrive);
  zexpect_equal(rig.WriteReal(cyphal::reg::kVehicleGeneratorNodeId, 128.0F),
                cyphal::RegisterWriteResult::kOutOfRange);
  zassert_equal(rig.WriteReal(cyphal::reg::kVehicleGeneratorNodeId, kGeneratorId),
                cyphal::RegisterWriteResult::kAccepted);
  zassert_equal(rig.WriteBit(cyphal::reg::kVehicleEngage, true), cyphal::RegisterWriteResult::kAccepted);
  rig.ReportAll(200U);
  UNIMOC_EXPECT_NEAR(rig.vdc.PedalPower(rig.now), 0.0_W, 1e-3_W);
  UNIMOC_EXPECT_NEAR(rig.vdc.GeneratorTorqueCommand(), 0.0_Nm, kTolerance);
}

ZTEST_SUITE(vdc_node, nullptr, nullptr, nullptr, nullptr, nullptr);

}  // namespace unimoc::vdc::test
