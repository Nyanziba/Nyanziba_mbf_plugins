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
/// @brief error_codes.hpp の数値が、vcs import で固定している上流 mbf_msgs の
///        action 定義と一致していることを保証する。
///
/// ここが食い違うと、アダプタは「正しく」失敗を返しているのに、mbf_msgs の
/// 定数でデコードするクライアント側には別のエラー名として見える。実行時には
/// 何のエラーも出ないまま誤った outcome が伝播するので、ビルド時に落とす。
///
/// static_assert なので、テストの実行を待たずコンパイル時点で検出される。
/// TEST 本体は「このファイルがビルド対象に入っていること」を示すためだけの
/// ものであり、実質的な検証は下の static_assert 群が担っている。

#include <gtest/gtest.h>

#include <mbf_msgs/action/exe_path.hpp>
#include <mbf_msgs/action/get_path.hpp>

#include <texnitis_mbf_common/error_codes.hpp>

namespace {

namespace ec = ::texnitis::mbf_common::error_codes;

using GetPathResult = ::mbf_msgs::action::GetPath_Result;
using ExePathResult = ::mbf_msgs::action::ExePath_Result;

// -----------------------------------------------------------------------------
// Planner outcomes (mbf_msgs/GetPath)
// -----------------------------------------------------------------------------

static_assert(ec::kSuccess        == GetPathResult::SUCCESS);
static_assert(ec::kFailure        == GetPathResult::FAILURE);
static_assert(ec::kCancelled      == GetPathResult::CANCELED);
static_assert(ec::kInvalidStart   == GetPathResult::INVALID_START);
static_assert(ec::kInvalidGoal    == GetPathResult::INVALID_GOAL);
static_assert(ec::kBlockedStart   == GetPathResult::BLOCKED_START);
static_assert(ec::kBlockedGoal    == GetPathResult::BLOCKED_GOAL);
static_assert(ec::kNoPathFound    == GetPathResult::NO_PATH_FOUND);
static_assert(ec::kPatExceeded    == GetPathResult::PAT_EXCEEDED);
static_assert(ec::kEmptyPath      == GetPathResult::EMPTY_PATH);
static_assert(ec::kTfErrorPlanner == GetPathResult::TF_ERROR);
static_assert(ec::kNotInitialized == GetPathResult::NOT_INITIALIZED);
static_assert(ec::kInvalidPlugin  == GetPathResult::INVALID_PLUGIN);
static_assert(ec::kInternalError  == GetPathResult::INTERNAL_ERROR);

// -----------------------------------------------------------------------------
// Controller outcomes (mbf_msgs/ExePath)
// -----------------------------------------------------------------------------

static_assert(ec::kCtrlSuccess        == ExePathResult::SUCCESS);
static_assert(ec::kCtrlFailure        == ExePathResult::FAILURE);
static_assert(ec::kCtrlCancelled      == ExePathResult::CANCELED);
static_assert(ec::kCtrlNoValidCmd     == ExePathResult::NO_VALID_CMD);
static_assert(ec::kCtrlPatExceeded    == ExePathResult::PAT_EXCEEDED);
static_assert(ec::kCtrlCollision      == ExePathResult::COLLISION);
static_assert(ec::kCtrlOscillation    == ExePathResult::OSCILLATION);
static_assert(ec::kCtrlInvalidPath    == ExePathResult::INVALID_PATH);
static_assert(ec::kCtrlTfError        == ExePathResult::TF_ERROR);
static_assert(ec::kCtrlNotInitialized == ExePathResult::NOT_INITIALIZED);
static_assert(ec::kCtrlInvalidPlugin  == ExePathResult::INVALID_PLUGIN);
static_assert(ec::kCtrlInternalError  == ExePathResult::INTERNAL_ERROR);

// -----------------------------------------------------------------------------
// 変換関数が返す値も上流の定義どおりか
// -----------------------------------------------------------------------------

using PR = ::texnitis::nav_core::PlanResult;
using CR = ::texnitis::nav_core::ControllerResult;

static_assert(ec::toMbfPlannerOutcome(PR::Success) == GetPathResult::SUCCESS);
static_assert(ec::toMbfPlannerOutcome(PR::NoPathFound) == GetPathResult::NO_PATH_FOUND);
static_assert(ec::toMbfPlannerOutcome(PR::StartOutOfBounds) == GetPathResult::INVALID_START);
static_assert(ec::toMbfPlannerOutcome(PR::GoalOutOfBounds) == GetPathResult::INVALID_GOAL);
static_assert(ec::toMbfPlannerOutcome(PR::StartInCollision) == GetPathResult::BLOCKED_START);
static_assert(ec::toMbfPlannerOutcome(PR::GoalInCollision) == GetPathResult::BLOCKED_GOAL);
static_assert(ec::toMbfPlannerOutcome(PR::Cancelled) == GetPathResult::CANCELED);
static_assert(ec::toMbfPlannerOutcome(PR::NotInitialized) == GetPathResult::NOT_INITIALIZED);
static_assert(ec::toMbfPlannerOutcome(PR::InternalError) == GetPathResult::INTERNAL_ERROR);

static_assert(ec::toMbfControllerOutcome(CR::Success) == ExePathResult::SUCCESS);
static_assert(ec::toMbfControllerOutcome(CR::GoalReached) == ExePathResult::SUCCESS);
static_assert(ec::toMbfControllerOutcome(CR::EmptyPath) == ExePathResult::INVALID_PATH);
static_assert(ec::toMbfControllerOutcome(CR::PathTooFarFromRobot) == ExePathResult::INVALID_PATH);
static_assert(ec::toMbfControllerOutcome(CR::ComputationFailed) == ExePathResult::NO_VALID_CMD);
static_assert(ec::toMbfControllerOutcome(CR::Cancelled) == ExePathResult::CANCELED);
static_assert(ec::toMbfControllerOutcome(CR::NotInitialized) == ExePathResult::NOT_INITIALIZED);
static_assert(ec::toMbfControllerOutcome(CR::InternalError) == ExePathResult::INTERNAL_ERROR);

// -----------------------------------------------------------------------------
// 上流が定義しているエラー範囲から外れていないか
// -----------------------------------------------------------------------------

static_assert(ec::kNoPathFound >= GetPathResult::ERROR_RANGE_START &&
              ec::kNoPathFound <= GetPathResult::ERROR_RANGE_END);
static_assert(ec::kInternalError >= GetPathResult::ERROR_RANGE_START &&
              ec::kInternalError <= GetPathResult::ERROR_RANGE_END);
static_assert(ec::kCtrlInternalError >= ExePathResult::ERROR_RANGE_START &&
              ec::kCtrlInternalError <= ExePathResult::ERROR_RANGE_END);

// plugin 固有コードの予約域を勝手に使っていないか
static_assert(ec::kInternalError < GetPathResult::PLUGIN_ERROR_RANGE_START);
static_assert(ec::kCtrlInternalError < ExePathResult::PLUGIN_ERROR_RANGE_START);

TEST (ErrorCodes, MatchesUpstreamMbfMsgs) {
    // 実質的な検証は上の static_assert が済ませている。
    // ここでは代表値をランタイムにも確認しておく。
    EXPECT_EQ (ec::toMbfPlannerOutcome (PR::NoPathFound), GetPathResult::NO_PATH_FOUND);
    EXPECT_EQ (ec::toMbfControllerOutcome (CR::NotInitialized), ExePathResult::NOT_INITIALIZED);
}

}  // namespace
