/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file ebike_registers.hpp
 *    @brief The e-bike registers of the VDC (`unimoc.vehicle.ebike.*`): the parameters of the e-bike control.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#pragma once

#include <cstddef>
#include <string_view>
#include "cyphal/node.hpp"
#include "cyphal/register_value.hpp"
#include "ebike_control.hpp"

namespace unimoc::vdc {

/**
 * @brief The parameters of the e-bike control as registers (docs/ebike_plan.md).
 *
 * Held in RAM like every register of the VDC: every start begins with the
 * defaults of ebike::EbikeParameters. A write applies at once
 * (EbikeControl::Configure(): the pedal observer and the assist ramp
 * restart from zero).
 */
class EbikeRegisters final : public cyphal::RegisterProvider {
 public:
  /// @param control The e-bike control the parameters go to; must outlive the registers.
  explicit EbikeRegisters(ebike::EbikeControl& control) noexcept : control_{&control} {
    control_->Configure(parameters_);
  }

  /// The parameters in effect.
  [[nodiscard]] const ebike::EbikeParameters& Parameters() const noexcept { return parameters_; }

  // cyphal::RegisterProvider
  [[nodiscard]] std::size_t Count() const noexcept override;
  [[nodiscard]] std::string_view Name(std::size_t index) const noexcept override;
  [[nodiscard]] cyphal::RegisterFlags Read(std::size_t index,
                                           cyphal::RegisterValue& value) const noexcept override;
  [[nodiscard]] cyphal::RegisterWriteResult Write(std::size_t index,
                                                  const cyphal::RegisterValue& value) noexcept override;
  [[nodiscard]] cyphal::RegisterDescription Describe(std::size_t index) const noexcept override;

 private:
  ebike::EbikeControl* control_;
  ebike::EbikeParameters parameters_;
};

}  // namespace unimoc::vdc
