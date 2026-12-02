/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // // /  / / / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file hall_sweep_test.cpp
 *    @brief ztest coverage of the Hall sweep of identification M5.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#include "hall_sweep.hpp"
#include <zephyr/ztest.h>
#include <array>
#include <cstdint>
#include <numbers>
#include "angle_wrap.hpp"
#include "unimoc_test.hpp"

namespace unimoc::identification::test {

using namespace unit;

namespace {

constexpr Angle kDegree{std::numbers::pi_v<float> / 180.0F};

// Forward sequence of the codes, sector 0 first (HallDecoder).
constexpr std::array<uint8_t, 6> kForwardCodes = {5U, 1U, 3U, 2U, 6U, 4U};

/// Two revolutions each way of a rotor @p lag behind the field, the sensors at @p offset;
/// @p swapped swaps Hall B and C (the codes run backward).
HallSweep Sweep(const Angle offset, const Angle lag, const bool swapped = false) {
  HallSweep sweep;
  const auto kCode = [swapped](const std::size_t sector) {
    const uint8_t kCode = kForwardCodes[sector % 6U];
    if (!swapped) {
      return kCode;
    }
    const auto kHallB = static_cast<uint8_t>((kCode >> 1U) & 1U);
    const auto kHallC = static_cast<uint8_t>((kCode >> 2U) & 1U);
    return static_cast<uint8_t>((kCode & 1U) | static_cast<uint8_t>(kHallC << 1U) |
                                static_cast<uint8_t>(kHallB << 2U));
  };
  for (std::size_t edge = 1U; edge <= 12U; ++edge) {
    // The rotor reaches the boundary `edge` when the field is the lag ahead.
    const Angle kForced = offset + (60.0F * kDegree * static_cast<float>(edge)) + lag;
    sweep.Add(kCode(edge - 1U), kCode(edge), observer::WrapAngle(kForced), true);
  }
  for (std::size_t edge = 12U; edge >= 1U; --edge) {
    const Angle kForced = offset + (60.0F * kDegree * static_cast<float>(edge)) - lag;
    sweep.Add(kCode(edge), kCode(edge - 1U), observer::WrapAngle(kForced), false);
  }
  return sweep;
}

}  // namespace

ZTEST(hall_sweep, test_the_offset_is_the_mean_of_both_directions) {
  const HallSweep::Result kResult = Sweep(40.0F * kDegree, 7.0F * kDegree).GetResult();
  zassert_true(kResult.valid);
  zexpect_equal(kResult.map, 0U, "as wired");
  UNIMOC_EXPECT_NEAR(kResult.offset, 40.0F * kDegree, 0.01F * kDegree, "the lag cancels");
  UNIMOC_EXPECT_NEAR(kResult.lag, 7.0F * kDegree, 0.01F * kDegree);
  UNIMOC_EXPECT_NEAR(kResult.deviation, Angle{}, 0.01F * kDegree);
  zexpect_equal(kResult.edges, 24U);
}

ZTEST(hall_sweep, test_an_offset_near_half_a_turn_does_not_wrap) {
  const HallSweep::Result kResult = Sweep(-178.0F * kDegree, 5.0F * kDegree).GetResult();
  zassert_true(kResult.valid);
  UNIMOC_EXPECT_NEAR(observer::WrapAngle(kResult.offset + 178.0F * kDegree), Angle{}, 0.01F * kDegree);
}

ZTEST(hall_sweep, test_swapped_lines_give_the_map_that_swaps_them_back) {
  const HallSweep::Result kResult = Sweep(10.0F * kDegree, 5.0F * kDegree, true).GetResult();
  zassert_true(kResult.valid, "no rewiring needed");
  zexpect_equal(kResult.map, 1U, "B and C swapped");
  UNIMOC_EXPECT_NEAR(kResult.offset, 10.0F * kDegree, 0.01F * kDegree);
  zexpect_equal(kResult.edges, 24U);
  zexpect_equal(kResult.wrong_order, 0U);
}

ZTEST(hall_sweep, test_the_maps_reorder_the_inputs) {
  // Map 0 is the identity, 1 swaps B and C, every map is its own permutation of the bits.
  for (uint8_t code = 0U; code < 8U; ++code) {
    zexpect_equal(observer::MapHallCode(0U, code), code);
    zexpect_equal(observer::MapHallCode(1U, observer::MapHallCode(1U, code)), code);
    zexpect_equal(observer::MapHallCode(7U, code), code, "an unknown map leaves the code");
  }
  zexpect_equal(observer::MapHallCode(1U, 0b010U), 0b100U);
  zexpect_equal(observer::MapHallCode(3U, 0b010U), 0b001U, "map 3: A takes input B");
  // A rotation of the inputs keeps the direction of the sequence: forward stays forward.
  for (uint8_t map = 0U; map < observer::kHallMaps; ++map) {
    const bool kRotation = map == 0U || map == 3U || map == 4U;
    const auto kFrom = observer::HallDecoder::Sector(observer::MapHallCode(map, kForwardCodes[0]));
    const auto kTo = observer::HallDecoder::Sector(observer::MapHallCode(map, kForwardCodes[1]));
    zassert_true(kFrom.has_value() && kTo.has_value());
    zexpect_equal(*kTo == (*kFrom + 1U) % 6U, kRotation, "map %u", map);
  }
}

ZTEST(hall_sweep, test_a_missing_boundary_or_one_off_the_grid_fails) {
  HallSweep sweep;
  sweep.Add(5U, 1U, 60.0F * kDegree, true);  // one forward edge only
  zexpect_false(sweep.GetResult().valid);

  sweep = Sweep(0.0F * kDegree, 0.0F * kDegree);
  // A sample 90 degrees off pulls the mean of its boundary off the grid (one against two).
  sweep.Add(5U, 1U, 60.0F * kDegree + 90.0F * kDegree, true);
  const HallSweep::Result kResult = sweep.GetResult();
  zexpect_false(kResult.valid);
  zexpect_true(kResult.deviation > HallSweep::kMaxDeviation);
}

ZTEST(hall_sweep, test_invalid_codes_and_jumps_are_counted) {
  HallSweep sweep = Sweep(20.0F * kDegree, 3.0F * kDegree);
  sweep.Add(5U, 7U, Angle{}, true);  // invalid code
  sweep.Add(5U, 3U, Angle{}, true);  // a jump over a sector
  const HallSweep::Result kResult = sweep.GetResult();
  zexpect_equal(kResult.invalid, 2U);
  zexpect_true(kResult.valid, "a few glitches pass");
  for (int i = 0; i < 3; ++i) {
    sweep.Add(0U, 5U, Angle{}, true);
  }
  zexpect_false(sweep.GetResult().valid, "more than a tenth of the edges invalid");
}

ZTEST_SUITE(hall_sweep, nullptr, nullptr, nullptr, nullptr, nullptr);

}  // namespace unimoc::identification::test
