/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // // /  / / / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file hall_sweep.hpp
 *    @brief Hall offset and order from a forced rotation (identification M5).
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#pragma once

#include <array>
#include <cstdint>
#include <numbers>
#include "angle_wrap.hpp"
#include "atan2.hpp"
#include "hall_decoder.hpp"
#include "sin_cos.hpp"
#include "units.hpp"

namespace unimoc::identification {

/**
 * @brief Collects the Hall edges of a forced rotation against the forced angle.
 *
 * Measurement M5 of the motor identification (docs/motor_identification_plan.md,
 * section 4.5). A d current at the forced angle pulls the rotor's magnet
 * axis along; each Hall edge is recorded with the forced angle at that time
 * and the direction of the rotation. The edge between two sectors lies at
 * `offset + 60 deg * b` with b the sector boundary of `HallDecoder` (the start
 * of the later sector in the forward sense), so every edge is one sample of
 * the offset. Per direction the samples are averaged as unit vectors (no
 * wrap at +-180 deg).
 *
 * The rotor lags the forced angle by its load angle, ahead of it backward:
 * the mean of both directions cancels the lag (and a Hall hysteresis), half
 * their difference is the lag. A swapped pair of Hall lines or of motor
 * phases reverses the code sequence: the sweep evaluates the edges as wired
 * (map 0) and with B and C swapped (map 1) and reports the map whose codes
 * follow the field, with the offset in that map (MapHallCode()); no
 * rewiring is needed. Invalid codes and jumps over a sector are counted.
 *
 * Pure accumulation in Add() (the observer calls it); the result is computed
 * by the reader.
 */
class HallSweep {
 public:
  /// Directions of the forced rotation.
  static constexpr std::size_t kDirections = 2U;
  /// Largest deviation of a sector boundary from the 60 deg grid that passes.
  static constexpr unit::Angle kMaxDeviation{10.0F * std::numbers::pi_v<float> / 180.0F};
  /// The maps M5 chooses from: as wired (0) and with B and C swapped (1); see MapHallCode().
  static constexpr std::size_t kMaps = 2U;

  /// The evaluation of the sweep.
  struct Result {
    bool valid{false};  ///< Every boundary seen both ways in the order of the map, within the grid.
    uint8_t map{0U};    ///< The map in whose order the codes follow the field (`unimoc.observer.hall.map`).
    unit::Angle
        offset;  ///< Electrical angle at which Hall A rises with that map (`unimoc.observer.hall.offset`).
    unit::Angle lag;           ///< Half the difference of the directions: the load angle and the hysteresis.
    unit::Angle deviation;     ///< Largest deviation of a boundary from the grid of its direction.
    uint32_t edges{0U};        ///< Edges in the order of the map.
    uint32_t wrong_order{0U};  ///< Edges against it.
    uint32_t invalid{0U};      ///< Invalid codes and jumps over a sector.
  };

  /// Forgets every edge.
  constexpr void Reset() noexcept { *this = HallSweep{}; }

  /**
   * @brief One change of the Hall inputs during the sweep.
   * @param previous Code of the inputs before the change (as wired, bit 0 = input A).
   * @param code Code of the inputs after the change.
   * @param forced_angle Electrical forced angle at the change.
   * @param forward True while the field turns forward (the forced speed is positive).
   */
  constexpr void Add(const uint8_t previous,
                     const uint8_t code,
                     const unit::Angle forced_angle,
                     const bool forward) noexcept {
    for (std::size_t map = 0U; map < kMaps; ++map) {
      const auto kMap = static_cast<uint8_t>(map);
      orders_[map].Add(observer::MapHallCode(kMap, previous),
                       observer::MapHallCode(kMap, code),
                       forced_angle,
                       forward);
    }
  }

  /// The evaluation of the edges so far, in the map the codes follow the field with.
  [[nodiscard]] constexpr Result GetResult() const noexcept {
    // Swapping B and C reverses the sequence: the edges of one map run against the other.
    const uint8_t kMap = orders_[1].Edges() > orders_[0].Edges() ? 1U : 0U;
    Result result = orders_[kMap].GetResult();
    result.map = kMap;
    return result;
  }

 private:
  /// The edges of one map.
  class Order {
   public:
    constexpr void Add(const uint8_t previous,
                       const uint8_t code,
                       const unit::Angle forced_angle,
                       const bool forward) noexcept {
      const auto kFrom = observer::HallDecoder::Sector(previous);
      const auto kTo = observer::HallDecoder::Sector(code);
      if (!kFrom || !kTo) {
        ++invalid_;
        return;
      }
      constexpr uint8_t kSectors = observer::HallDecoder::kSectors;
      const bool kStepForward = *kTo == (*kFrom + 1U) % kSectors;
      const bool kStepBackward = *kFrom == (*kTo + 1U) % kSectors;
      if (!kStepForward && !kStepBackward) {
        ++invalid_;
        return;
      }
      if (kStepForward != forward) {
        ++wrong_order_;
        return;
      }
      // The boundary is the start of the later sector in the forward sense.
      const uint8_t kBoundary = kStepForward ? *kTo : *kFrom;
      const system::SinCos<unit::Ratio> kSample{observer::WrapAngle(
          forced_angle - (observer::HallDecoder::kSectorWidth * static_cast<float>(kBoundary)))};
      Boundary& boundary = boundaries_[forward ? 0U : 1U][kBoundary];
      boundary.sin = boundary.sin + kSample.sin;
      boundary.cos = boundary.cos + kSample.cos;
      ++boundary.count;
      ++edges_;
    }

    [[nodiscard]] constexpr uint32_t Edges() const noexcept { return edges_; }

    [[nodiscard]] constexpr Result GetResult() const noexcept {
      Result result{};
      result.edges = edges_;
      result.wrong_order = wrong_order_;
      result.invalid = invalid_;
      std::array<unit::Angle, kDirections> mean{};
      bool complete = true;
      for (std::size_t direction = 0U; direction < kDirections; ++direction) {
        unit::Ratio sin_sum{};
        unit::Ratio cos_sum{};
        for (const Boundary& boundary : boundaries_[direction]) {
          complete = complete && boundary.count > 0U;
          sin_sum = sin_sum + boundary.sin;
          cos_sum = cos_sum + boundary.cos;
        }
        mean[direction] = observer::Atan2(sin_sum, cos_sum);
      }
      if (!complete) {
        return result;
      }
      const unit::Angle kHalfDifference = observer::WrapAngle(mean[0] - mean[1]) * 0.5F;
      result.offset = observer::WrapAngle(mean[1] + kHalfDifference);
      result.lag = kHalfDifference;
      for (std::size_t direction = 0U; direction < kDirections; ++direction) {
        for (const Boundary& boundary : boundaries_[direction]) {
          const unit::Angle kDeviation =
              unit::Abs(observer::WrapAngle(observer::Atan2(boundary.sin, boundary.cos) - mean[direction]));
          result.deviation = unit::Max(result.deviation, kDeviation);
        }
      }
      // A few glitches pass; more invalid codes than a tenth of the edges do not.
      result.valid = wrong_order_ < edges_ && !(result.deviation > kMaxDeviation) && invalid_ * 10U <= edges_;
      return result;
    }

   private:
    /// The offset samples of one sector boundary, as unit vectors.
    struct Boundary {
      unit::Ratio sin;
      unit::Ratio cos;
      uint32_t count{0U};
    };

    std::array<std::array<Boundary, observer::HallDecoder::kSectors>, kDirections> boundaries_{};
    uint32_t edges_{0U};
    uint32_t wrong_order_{0U};
    uint32_t invalid_{0U};
  };

  std::array<Order, kMaps> orders_{};
};

}  // namespace unimoc::identification
