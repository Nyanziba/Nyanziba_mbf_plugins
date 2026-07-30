# エラーコード対応表

mbf アクションの `outcome` (uint32_t) と `texnitis_nav_core` の
`PlanResult` / `ControllerResult` enum の双方向対応表です。
実装は
[`texnitis_mbf_common/include/texnitis_mbf_common/error_codes.hpp`](../../texnitis_mbf_common/include/texnitis_mbf_common/error_codes.hpp)
に集約されています。

## Planner 系 outcome

数値は上流 `mbf_msgs/action/GetPath.action` の定義そのものです（`third_party/move_base_flex.repos`
で固定している SHA を正とする）。`texnitis_mbf_common/test/test_error_codes.cpp` が
`static_assert` で突き合わせているので、ずれたらビルドが落ちます。

| outcome | 名称 | nav_core 由来 | 典型的な原因 |
|---|---|---|---|
| 0 | SUCCESS | `Success` | OK |
| 50 | FAILURE | — | 上流の未分類失敗。mbf_core 非対応の旧プラグイン用で、こちらからは返さない |
| 51 | CANCELED | `Cancelled` | クライアントが cancel |
| 52 | INVALID_START | `StartOutOfBounds` / `InvalidMap` | start がマップ外 |
| 53 | INVALID_GOAL | `GoalOutOfBounds` | goal がマップ外 |
| 54 | BLOCKED_START | `StartInCollision` | start が壁の中 |
| 55 | BLOCKED_GOAL | `GoalInCollision` | goal が壁の中 |
| 56 | NO_PATH_FOUND | `NoPathFound` | 探索完走したが解なし |
| 57 | PAT_EXCEEDED | — | 計画の patience 超過。mbf 側が返す（`planner_patience`） |
| 58 | EMPTY_PATH | — | 結果 path が空（現状 nav_core からは出ない） |
| 59 | TF_ERROR | — | TF 解決失敗 |
| 60 | NOT_INITIALIZED | `NotInitialized` | /map 未到着 / HeightProvider 未到着 |
| 61 | INVALID_PLUGIN | — | pluginlib がクラスを解決できない |
| 62 | INTERNAL_ERROR | `InternalError` | 実装バグ。issue 起票推奨 |

## Controller 系 outcome

数値は上流 `mbf_msgs/action/ExePath.action` の定義そのものです。ExePath 系は
**100 番台**で、GetPath 系（50 番台）とは別の採番になっている点に注意してください。

| outcome | 名称 | nav_core 由来 | 典型的な原因 |
|---|---|---|---|
| 0 | SUCCESS | `Success` / `GoalReached` | OK |
| 100 | FAILURE | — | 上流の未分類失敗。こちらからは返さない |
| 101 | CANCELED | `Cancelled` | controller cancel |
| 102 | NO_VALID_CMD | `ComputationFailed` | NaN / Inf / アルゴリズム failure |
| 103 | PAT_EXCEEDED | — | 制御の patience 超過。mbf 側が返す |
| 104 | COLLISION | — | 衝突検知（コア未対応、シミュレータ側で集計） |
| 105 | OSCILLATION | — | 振動検知（現状未対応） |
| 111 | INVALID_PATH | `EmptyPath` / `PathTooFarFromRobot` | setPlan が空 / 経路から離脱 |
| 112 | TF_ERROR | — | TF 解決失敗 |
| 113 | NOT_INITIALIZED | `NotInitialized` | 必須パラメータ未設定 |
| 114 | INVALID_PLUGIN | — | pluginlib がクラスを解決できない |
| 115 | INTERNAL_ERROR | `InternalError` | 実装バグ |

上流には `ROBOT_STUCK` (106)、`MISSED_GOAL` (107)、`MISSED_PATH` (108)、
`BLOCKED_GOAL` (109)、`BLOCKED_PATH` (110)、`OUT_OF_MAP` (116)、`MAP_ERROR` (117)、
`STOPPED` (118) もあります。こちらからは返していませんが、mbf 本体が返すことは
あるので、クライアント側では未知の値も扱えるようにしてください。

## 設計判断

- **`Success` と `GoalReached` を controller では同じ outcome=0 にマップ**
  しています。mbf 上の意味が同じため。区別したい場合は `nav_core::ControllerResult`
  を見るか、controller の `isGoalReached` を別途呼びます。
- **`COLLISION (104)` / `OSCILLATION (105)`** は現状 nav_core 側で検知して
  いません。これらの assert はシミュレータ (`tests_python/test_sim_scenarios.py`)
  で `metrics.collision_count` を見て行います。
- enum を拡張するときは `error_codes.hpp` の `switch` 文を更新すれば
  コンパイラが警告を出すので、対応漏れを機械的に防げます。
