/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // // /  / / / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file commissioning.hpp
 *    @brief Commissioning over Cyphal: the commands, the status message and the results of the startup aid.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#pragma once

#include <unimoc/drive/CommissioningStatus_0_1.h>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include "cyphal/node.hpp"
#include "hw_startup.hpp"
#include "motor_identification.hpp"
#include "settings_register_provider.hpp"

namespace unimoc::drive {

/**
 * @brief The commissioning interface of the drive (docs/motor_identification_plan.md, section 5.4).
 *
 * - **Actions** are ExecuteCommand codes (COMMAND_* of
 *   unimoc.drive.CommissioningStatus.0.1): start the startup aid (refused
 *   while engaged or after an emergency stop), continue with the confirmation
 *   the step waits for, a meter reading ("vdc=48.1", "current=0.85"), abort,
 *   and the apply of the identification's results to the settings (one
 *   validated transaction, applied like a register write).
 *   The answer says at once whether the action was taken, with the reason in
 *   the output text.
 * - **Progress and completion** are the status message, published on every
 *   change and at 2 Hz while a run is active, at 0.5 Hz otherwise.
 * - **Values** stay registers: `unimoc.startup.results` (natural8[14], read
 *   only, 1 per passed step) and the identification's
 *   `unimoc.identify.result.*` (real32, read only, NaN until measured) here,
 *   the calibration among the persistent settings
 *   (`unimoc.startup.adc_offset_*`, `gain_*`).
 *
 * The two procedures exclude each other; the status message is about the
 * running one, else the last one started.
 *
 * The provider runs in the Cyphal thread, like the FSM it controls.
 */
class Commissioning final : public cyphal::RegisterProvider {
 public:
  /// Period of the status message while a run is active.
  static constexpr uint64_t kActivePeriodUs = 500'000U;
  /// Period of the status message otherwise.
  static constexpr uint64_t kIdlePeriodUs = 2'000'000U;

  /**
   * @param fsm Startup FSM; must outlive the provider.
   * @param identification Motor identification; must outlive the provider.
   * @param engaged True while the drive is engaged; a start is refused then.
   * @param emergency_stop True while an emergency stop is latched; a start is refused then.
   * @param settings The settings registers APPLY_IDENTIFICATION writes through; must outlive the provider.
   */
  Commissioning(startup::HwStartup& fsm,
                identification::MotorIdentification& identification,
                const bool& engaged,
                const bool& emergency_stop,
                SettingsRegisterProvider& settings) noexcept
      : fsm_{&fsm},
        identification_{&identification},
        engaged_{&engaged},
        emergency_stop_{&emergency_stop},
        settings_{&settings} {}

  /// True while the startup aid or the identification runs.
  [[nodiscard]] bool Active() const noexcept { return fsm_->IsActive() || identification_->IsActive(); }

  /// True for the command codes this interface takes.
  [[nodiscard]] static bool Handles(uint16_t command) noexcept;

  /// Executes one commissioning command.
  [[nodiscard]] cyphal::CommandResult OnCommand(uint16_t command,
                                                std::span<const uint8_t> parameter) noexcept;

  /// The status message of the present state.
  [[nodiscard]] unimoc_drive_CommissioningStatus_0_1 Status() const noexcept;

  /**
   * @brief True when the status message is due: it changed, or its period passed.
   * @param now_us Present time.
   * @param status Receives the message when due.
   */
  [[nodiscard]] bool Due(uint64_t now_us, unimoc_drive_CommissioningStatus_0_1& status) noexcept;

  [[nodiscard]] std::size_t Count() const noexcept override;
  [[nodiscard]] std::string_view Name(std::size_t index) const noexcept override;
  [[nodiscard]] cyphal::RegisterFlags Read(std::size_t index,
                                           cyphal::RegisterValue& value) const noexcept override;
  [[nodiscard]] cyphal::RegisterWriteResult Write(std::size_t index,
                                                  const cyphal::RegisterValue& value) noexcept override;
  [[nodiscard]] cyphal::RegisterDescription Describe(std::size_t index) const noexcept override;

 private:
  [[nodiscard]] cyphal::CommandResult Start() noexcept;
  [[nodiscard]] cyphal::CommandResult StartIdentification(std::string_view measurements) noexcept;
  /// CONTINUE during the identification: the confirmation "shaft-free" of M3.
  [[nodiscard]] cyphal::CommandResult ContinueIdentification(std::string_view confirmation) noexcept;
  [[nodiscard]] unimoc_drive_CommissioningStatus_0_1 IdentificationStatus() const noexcept;
  [[nodiscard]] cyphal::CommandResult Continue(std::string_view confirmation) noexcept;
  [[nodiscard]] cyphal::CommandResult SetReading(std::string_view reading) noexcept;
  /// APPLY_IDENTIFICATION: the named results (empty: every passed one) into the settings.
  [[nodiscard]] cyphal::CommandResult ApplyIdentification(std::string_view names) noexcept;

  startup::HwStartup* fsm_;
  identification::MotorIdentification* identification_;
  bool identification_last_{false};  ///< The last procedure started was the identification.
  const bool* engaged_;
  const bool* emergency_stop_;
  SettingsRegisterProvider* settings_;
  unimoc_drive_CommissioningStatus_0_1 last_{};
  bool published_{false};
  uint64_t next_us_{0U};
};

}  // namespace unimoc::drive
