# Dynamic Window Pure Pursuit (DWPP)

`texnitis::nav_core::DwppController` は、pure pursuit の曲率 κ に対して指令
(v, ω) を **「1 制御周期で到達可能な速度矩形（dynamic window）の中で直線
ω = κ v に最も近い点」** として選ぶ追従器。Nav2 Lyrical の
`nav2_regulated_pure_pursuit_controller` に `use_dynamic_window` として統合された
手法の純 C++ 実装で、MPPI より桁違いに軽い（1 tick あたり O(経路長) の線形探索のみ）。

## アルゴリズム要点

1. lookahead 距離 = `clamp(last_vx * lookahead_time, [min, max])`（APP）
2. 曲率 `κ = 2 sin φ / l`（φ: ロボット前方から lookahead 点への角、l: 距離）
3. dynamic window: `v ∈ [max(0, v - a_dec dt), min(v_max, v + a_acc dt)]`、ω も同様
4. 並進 regulation（RPP）: `R < min_turning_radius` で `v_reg = v_max R / R_min`、
   ゴール残距離 `< approach_distance` で線形減速（下限 `approach_min_velocity`）
5. window を `[0, v_reg]` と交差させ、直線 ω = κ v と交わる点のうち v 最大を採用。
   交わらなければ 4 頂点のうち直線に最も近いもの
6. XY 到達後は v=0（window 内で 0 に最も近い値）で `wz = yaw_alignment_gain * yaw_err` によりゴール yaw に回頭

vy は常に 0。純関数部（`controllers/dynamic_window.hpp`）は単体テスト可能。

## 主なパラメータ（`DwppParams`）

| フィールド | 既定 | 意味 |
|---|---|---|
| `max_linear_velocity` | 0.50 | 並進上限 [m/s]（前進のみ） |
| `max_angular_velocity` | 1.00 | ヨー上限 [rad/s] |
| `max_linear_acceleration` / `max_linear_deceleration` | 0.50 / 0.50 | [m/s^2]、正で指定 |
| `max_angular_acceleration` / `max_angular_deceleration` | 1.50 / 1.50 | [rad/s^2] |
| `lookahead_time`, `min/max_lookahead_distance` | 0.80, 0.30, 1.00 | lookahead |
| `min_turning_radius` | 0.50 | 曲率減速のしきい半径 [m]。0 で無効 |
| `approach_distance` / `approach_min_velocity` | 0.50 / 0.05 | ゴール近接減速 |
| `min_regulated_velocity` | 0.05 | 曲率減速後の下限 [m/s] |
| `yaw_alignment_gain` | 2.0 | 到達後の回頭 P ゲイン [1/s] |
| `control_dt` | 0.05 | 制御周期 [s] |
| `goal_checker.*` | — | 到達判定（stateful） |

## 参考文献

- Ohnishi, F., Takahashi, M. (2026). *DWPP: Dynamic Window Pure Pursuit Considering
  Velocity and Acceleration Constraints*. arXiv:2601.15006.
- Macenski, S. et al. (2023). *Regulated Pure Pursuit for Robot Path Tracking*. Autonomous Robots.
