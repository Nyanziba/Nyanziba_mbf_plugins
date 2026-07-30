// Copyright 2026 Nyanziba
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.


/// @file
/// @brief texnitis_nav_core::PlanResult / ControllerResult ↔ mbf
///        outcome の対応表。エラー変換を 1 箇所に集約する。
///
/// mbf は `uint32_t outcome` を返す（`mbf_msgs/GetPathResult`,
/// `mbf_msgs/ExePathResult` 参照）。SUCCESS=0、planner 系は 50 番台、
/// controller 系は 100 番台。一覧は
/// [docs/reference/error_codes.md](../../docs/reference/error_codes.md)
/// に転記する。

#pragma once

#include <cstdint>

#include <texnitis_nav_core/result.hpp>

namespace texnitis::mbf_common::error_codes {

// -----------------------------------------------------------------------------
// Numeric outcome constants (mirrors mbf_msgs/{GetPathResult,ExePathResult}).
// We hold our own copy here to avoid pulling mbf_msgs into header consumers
// who only care about the mapping.
//
// These MUST stay in sync with the pinned upstream action definitions
// (third_party/move_base_flex.repos). Do not edit by hand without re-reading
// mbf_msgs/action/{GetPath,ExePath}.action: a client that decodes our outcome
// with the mbf_msgs constants will otherwise report a different error name.
// test/test_error_codes.cpp static_asserts every constant below against
// mbf_msgs, so a drift breaks the build instead of lying at runtime.
// -----------------------------------------------------------------------------

/// @name Planner outcomes (mbf_msgs/GetPath: 50..70)
/// @{
inline constexpr uint32_t kSuccess          = 0u;
inline constexpr uint32_t kFailure          = 50u;  ///< unspecified; non-mbf_core plugins only
inline constexpr uint32_t kCancelled        = 51u;
inline constexpr uint32_t kInvalidStart     = 52u;
inline constexpr uint32_t kInvalidGoal      = 53u;
inline constexpr uint32_t kBlockedStart     = 54u;
inline constexpr uint32_t kBlockedGoal      = 55u;
inline constexpr uint32_t kNoPathFound      = 56u;
inline constexpr uint32_t kPatExceeded      = 57u;
inline constexpr uint32_t kEmptyPath        = 58u;
inline constexpr uint32_t kTfErrorPlanner   = 59u;
inline constexpr uint32_t kNotInitialized   = 60u;
inline constexpr uint32_t kInvalidPlugin    = 61u;
inline constexpr uint32_t kInternalError    = 62u;
/// @}

/// @name Controller outcomes (mbf_msgs/ExePath: 100..120)
/// @{
inline constexpr uint32_t kCtrlSuccess          = 0u;
inline constexpr uint32_t kCtrlFailure          = 100u;  ///< unspecified; non-mbf_core plugins only
inline constexpr uint32_t kCtrlCancelled        = 101u;
inline constexpr uint32_t kCtrlNoValidCmd       = 102u;
inline constexpr uint32_t kCtrlPatExceeded      = 103u;
inline constexpr uint32_t kCtrlCollision        = 104u;
inline constexpr uint32_t kCtrlOscillation      = 105u;
inline constexpr uint32_t kCtrlInvalidPath      = 111u;
inline constexpr uint32_t kCtrlTfError          = 112u;
inline constexpr uint32_t kCtrlNotInitialized   = 113u;
inline constexpr uint32_t kCtrlInvalidPlugin    = 114u;
inline constexpr uint32_t kCtrlInternalError    = 115u;
/// @}

// -----------------------------------------------------------------------------
// Mapping
// -----------------------------------------------------------------------------

/// @brief PlanResult → mbf planner outcome.
///
/// `switch` で全ケースを書いてあるので、enum が拡張されたら
/// コンパイル時に警告が出る。
[[nodiscard]] inline constexpr uint32_t toMbfPlannerOutcome (
    ::texnitis::nav_core::PlanResult result) noexcept {
    using PR = ::texnitis::nav_core::PlanResult;
    switch (result) {
        case PR::Success:           return kSuccess;
        case PR::StartOutOfBounds:  return kInvalidStart;
        case PR::GoalOutOfBounds:   return kInvalidGoal;
        case PR::StartInCollision:  return kBlockedStart;
        case PR::GoalInCollision:   return kBlockedGoal;
        case PR::NoPathFound:       return kNoPathFound;
        case PR::InvalidMap:        return kInvalidStart;
        case PR::Cancelled:         return kCancelled;
        case PR::NotInitialized:    return kNotInitialized;
        case PR::InternalError:     return kInternalError;
    }
    return kInternalError;
}

/// @brief ControllerResult → mbf controller outcome.
[[nodiscard]] inline constexpr uint32_t toMbfControllerOutcome (
    ::texnitis::nav_core::ControllerResult result) noexcept {
    using CR = ::texnitis::nav_core::ControllerResult;
    switch (result) {
        case CR::Success:               return kCtrlSuccess;
        case CR::GoalReached:           return kCtrlSuccess;
        case CR::EmptyPath:             return kCtrlInvalidPath;
        case CR::PathTooFarFromRobot:   return kCtrlInvalidPath;
        case CR::ComputationFailed:     return kCtrlNoValidCmd;
        case CR::Cancelled:             return kCtrlCancelled;
        case CR::NotInitialized:        return kCtrlNotInitialized;
        case CR::InternalError:         return kCtrlInternalError;
    }
    return kCtrlInternalError;
}

}  // namespace texnitis::mbf_common::error_codes
