# rm_behavior_tree → new_behavior_tree 功能移植分析（详细版）

> 生成日期：2026-08-25
> 范围：完整对比参考项目 `rm_behavior_tree`（功能完整）与主项目 `new_behavior_tree`（功能缺失），逐点列出**需要移植 / 重构 / 修改**的内容，并细化到**函数签名 / 类结构**级别。
> 说明：本文只做分析，不含移植实现。

---

## 0. 结论速览（TL;DR）

| 维度 | rm_behavior_tree（参考） | new_behavior_tree（主项目） |
|---|---|---|
| 架构 | **薄行为树 + 胖 C++ 决策类**：BT 只有 `Sequence/Switch3`，决策在 `SimpleAction`/`ConditionNode`/`complex_behavior` | **胖行为树 + 薄工具类**：决策写死在 XML，每动作一个 BT 节点，工具在 `tools` 命名空间 |
| 注册节点数 | ~18（条件 3 + 动作 12 + 自定义 3） | ~50（大量 leaf 节点） |
| tick 频率 | 100 Hz | **2000 Hz（疑似 bug）** |
| 决策复杂度 | 完整优先级链 + 开/中/后三阶段巡航 + 追击门 + 能量机关 + 工程车策略 | 粗糙 `0~120s / 120s+` 二分；多个条件节点 TODO 空实现 |
| 测试 | 13 个 gtest 套件 + 空间配置测试 + 大量仿真驱动 | 无 C++ 单测 |

**最核心的一句话**：两个项目是**相反方向的两套实现**。主项目不是参考项目的"删减版"，而是用"纯 BT"重写了同一个机器人。**移植的本质不是复制文件，而是把参考项目里的"决策逻辑"抽取出来，改写成主项目"BT 节点 + tools 工具类"框架下的形态**。参考项目里无 ROS 依赖的纯策略类可**近乎原样复用**；依赖 ROS/指令发送的逻辑要**改写成主项目的 BT 节点**。

---

## 1. 两项目架构对比

### 1.1 参考项目（完整）分层

```
main.cpp (100Hz)
 ├─ BasicControl ── 持有 controller_manager / UnionCommandSender / 各 behavior / PostureManager / 重定位线程
 ├─ ConditionNode ── 态势判断类（isRefereeOnline / resolveChaseGate / 攻击性…，非 BT 节点）
 ├─ SimpleAction  ── 动作+决策分发类（decideChassisMode/GimbalMode/ShooterMode，非 BT 节点）
 │    ├─ AutoControlInfo + AutoControlInputSnapshot ── 共享状态 + 输入快照
 │    ├─ complex_behavior/{BehaviorBase, ChassisBehavior, GimbalBehavior, ShooterBehavior, Manual}
 │    └─ common/ 策略头文件（chase_policy / tactical_policy / enemy_attackability / …）
 └─ 树：Sequence → IsRemoteControlTurnOn → OutputRightSwitchState → Switch3(auto/manual/idle)
       └─ Auto: ReviveIfDead → GetSentryCmd → RefreshAutoControl → SetPidPlannerParam
                → ReviveExecutionGuard → (GetChassisDecisions→SendChassisCommand)×3
```

### 1.2 主项目（缺失版）分层

```
main.cpp (2000Hz)
 ├─ perception::{Subscriber, TfAccessor, Publisher}
 ├─ tools::{CmdTools, NavigationTools, MiniMapTools, GimbalTools, ControllerTools, PlannerTools}
 ├─ posture::PostureManager
 ├─ SentryParamLoader（参数→黑板）
 └─ 树：ReactiveSequence → RemoteControl → IsRefereeOnline/VisionCalibrate → OutputRightSwitchState
       → Switch3(auto/manual/idle)
       └─ auto: IsGameInBattle → Parallel(复活/回血 | timeBasedDecision | gimbal | shooter)
```

### 1.3 关键差异

| 差异点 | 参考项目 | 主项目 |
|---|---|---|
| 决策位置 | C++ 类（可单测） | XML 树（难单测） |
| 底盘模式实现 | `ChassisBehavior` 集中 + `patrolAreaForMode` 表 | 分散的 `PatrolXxx` BT 节点 |
| 云台模式 | 11 个（含 FanSearch/AimBuffFan/LidarTowardsFront/DebugHoldCurrent） | 5 个 |
| 追击 | 追击门 `chaseGateAllows` | `ChaseEnemy` TODO 空实现 |
| 无敌检测 | `EnemyHpStateTracker` 复活无敌 | `IsTargetNotInvincible` 空返回 SUCCESS |
| 裁判指令 | `GetSentryCmd` 节流发布 | **`sentry_cmd_pub_` 只 advertise 从未 publish** |

---

## 2. 逐项详细分析（函数签名级）

下面按「能否原样移植」分两类展开。每个功能点给出：**参考签名 → 主项目现状 → 移植/适配要点**。

### 2.1 可近乎原样移植的纯策略类（无 ROS 业务依赖）

这些类只依赖 `ros/time.h` 或纯 C++，不含话题/服务/指令发送，是参考项目"可单测"的核心资产，移植后其 gtest 也能一并搬来。

#### 2.1.1 chase_policy.h — 追击策略门（P0）

参考文件 `include/rm_behavior_tree/common/chase_policy.h`，`namespace rm_behavior_tree`，纯逻辑，无 ROS 依赖（除 `<string>`）。

```cpp
struct ChaseContinuationInput {
  bool has_bullets{false}; bool track_enemy{false};
  bool current_mode_is_chase{false}; bool goal_active{false};
  double seconds_since_last_track{0.0}; double max_continuation_sec{0.0};
};
inline bool shouldAttemptChase(const ChaseContinuationInput& input);

struct ChaseGateInput {
  bool enabled{false}; bool target_area_allowed{false}; bool staying_area_allowed{false};
  bool staying_area_restricted{false}; bool target_fresh{false};
  bool ally_in_target_area{false}; bool target_attackable{false};
};
inline bool chaseGateAllows(const ChaseGateInput& input);   // 全条件 AND
inline bool chaseForcesMovePosture(const bool track_enemy);  // 返回 !track_enemy
```

- **主项目现状**：`chassis_action_node.h: ChaseEnemy` 类上标注 `// TODO: 未完成追击优先级判断`，`onRunning()` 无条件 `navigation_tools_.chase()`。追击无任何门槛。
- **移植要点**：这三个纯函数**直接复制**即可。消费点 `chaseGateAllows` 需要把 7 个输入从参考的 `resolveChaseGate()`（`condition_node.h`）里对应逻辑拆出来，映射到主项目：`target_fresh` ← `IsTargetEffective` + 新鲜度；`ally_in_target_area` ← 主项目缺失（需补 `hasAliveOwnRobotInArea`）；`target_attackable` ← 依赖 2.1.2。`shouldAttemptChase` 可用作 `ChaseEnemy` 节点的运行/退出条件。

#### 2.1.2 enemy_attackability.h — 敌人攻击性/无敌检测（P0）

参考 `include/rm_behavior_tree/common/enemy_attackability.h`，`namespace rm_behavior_tree`，仅依赖 `ros/ros.h`（`ros::Time`）。

```cpp
enum class EnemyLifeState { UNKNOWN, ALIVE, DEAD, REVIVE_INVINCIBLE };
enum class EnemyAttackabilityReason {
  ATTACKABLE, UNKNOWN, DEAD, REVIVE_INVINCIBLE, IN_SUPPLY_BASE, ENGINEER_EXCHANGE_AREA
};
inline bool isAttackable(const EnemyAttackabilityReason);
inline bool isShootingAllowedForTrackedTarget(const EnemyAttackabilityReason); // 仅补给区/交换区硬禁止
inline bool isAuthorizedShootingTarget(const uint8_t id);                       // 1..7，排除 8 基地
inline EnemyAttackabilityReason evaluateStructureAttackability(const bool hp_source_fresh, const int hp);

struct EnemyLifeSnapshot { EnemyLifeState state; ros::Time revive_invincible_until; int hp; };
class EnemyHpStateTracker {
  struct Config { double source_timeout_sec{1.0}; int confirm_samples{2};
                  double normal_revive_invincible_sec{10.0}; double sentry_revive_invincible_sec{60.0}; };
  explicit EnemyHpStateTracker(std::size_t robot_count = 8);
  void configure(const Config&);
  void reset();
  void observe(std::size_t robot_index, int hp, bool is_sentry,
               const ros::Time& receive_stamp, const ros::Time& now);
  EnemyLifeSnapshot snapshot(std::size_t robot_index, const ros::Time& now) const;
};
```

- **主项目现状**：`condition_node.h: IsTargetNotInvincible` 标注 `//TODO: 需重写无敌检测算法`，`tick()` 恒返 SUCCESS。`types.h` 有 `InvincibleMode` 枚举但无状态机实现。
- **移植要点**：`EnemyHpStateTracker` 是**纯状态机**，可直接复制；`observe()` 的输入 `receive_stamp` 需要主项目 `Subscriber` 增加**敌机无线雷达 HP 话题**（当前主项目未订阅 `radar_wireless_enemy_robot_hp`，见 3.4）。`evaluateStructureAttackability` 供前哨/基地结构攻击性判定。`isShootingAllowedForTrackedTarget` 供射击决策（区别于云台攻击性判定）。主项目的 `types.h::InvincibleMode` 与参考 `EnemyLifeState` 语义不同，建议保留参考的枚举、在主项目 `Subscriber` 侧做一次转换。

#### 2.1.3 input_freshness.h — 输入新鲜度基础设施（P1）

参考 `include/rm_behavior_tree/common/input_freshness.h`，`namespace rm_behavior_tree`，仅依赖 `ros/time.h`。

```cpp
struct InputFreshnessConfig {
  double referee_heartbeat_timeout_sec{2.1}; double referee_source_future_tolerance_sec{0.05};
  double referee_offline_confirm_sec{1.0}; double referee_online_recover_sec{0.3};
  double game_status_timeout_sec{2.5}; double game_robot_status_timeout_sec{1.0};
  double game_robot_hp_timeout_sec{1.5}; double rfid_timeout_sec{1.0};
  double battle_restart_jump_sec{5.0};
};
inline bool isFreshInputSample(source_stamp, receive_stamp, timeout_sec, now, source_future_tolerance_sec);
inline bool isFreshReceivedSample(receive_stamp, timeout_sec, now, future_tolerance_sec);
class OnlineStatusHysteresis { bool update(bool raw_online, const ros::Time&, double offline_confirm_sec, double online_recover_sec); };
class BattleLifecycleTracker {
  bool update(bool sample_fresh, uint8_t game_progress, uint8_t in_battle_progress,
              double stage_remain_time, double restart_jump_sec);
  uint64_t battleEpoch() const;
};
```

- **主项目现状**：新鲜度判断零散硬编码在各条件节点（如 `IsRefereeOnline` 硬编码 `0.3s`，`IsClientMapUpdate` 硬编码 `0.5s`）。
- **移植要点**：整文件可复制。主项目 `Subscriber` 已记录 `stamp`（收到时刻），但**没有**记录各消息的 `source stamp`（`message.header.stamp` 等），`isFreshInputSample` 需要 source+receive 双时间戳，因此需在 `perception::Subscriber::ReturnMsg` 之外补充 source-stamp 记录（或直接传 `message` 的 header）。`OnlineStatusHysteresis` 用于替换 `IsRefereeOnline` 的裸 0.3s 判定。

#### 2.1.4 control_mode_transition.h — 控制模式切换（P1）

参考 `include/rm_behavior_tree/common/control_mode_transition.h`。

```cpp
enum class ControlMode { Unknown, Auto, Manual, Idle };
class ControlModeTransitionTracker {
  bool enter(const ControlMode mode, const std::uint64_t session_generation); // 同 mode+同代 返回 false
  ControlMode mode() const;
};
```

- **主项目现状**：`OutputRightSwitchState` 只维护 `state_` 字符串，无"会话代数"概念。
- **移植要点**：直接复制。`session_generation` 对应参考项目 `BasicControl::control_session_generation_`（DBUS 断线重连 +1），主项目需在 `OutputRightSwitchState` 或 `ControllerTools` 中维护该代数，用于"DBUS 恢复后重新进入模式"。

#### 2.1.5 patrol_retry_cooldown.h — 巡逻失败冷却（P1）

参考 `include/rm_behavior_tree/common/patrol_retry_cooldown.h`。

```cpp
class PatrolRetryCooldown {
  bool isCoolingDown(int mode, const std::string& area, const ros::Time& now);
  bool start(int mode, const std::string& area, const ros::Time& now, double cooldown_sec);
  void clear(int mode, const std::string& area);
  void clearAll();
};
```

- **主项目现状**：无；`NavigationTools::patrol()` 超时后仅置 `TIMEOUT` 再重试，无冷却/阻塞。
- **移植要点**：直接复制，挂到 `NavigationTools`（或新建 `tools::PatrolRetryCooldown`）。消费点：参考项目在 `ChassisBehavior` 中"同一 mode+area 连续 3 次导航失败 → 冷却 15s"。主项目需在 `patrol()` 的 `TIMEOUT`/`FAILURE` 分支累计失败次数并 `start()`。

#### 2.1.6 aim_buff_flow.h — 能量机关运行时状态机（P1）

参考 `include/rm_behavior_tree/common/aim_buff_flow.h`，仅依赖 `ros/ros.h`。

```cpp
class AimBuffFlow {
  enum class State { Idle, SwitchingVision, AimFan, TrackWarmup, Confirming, Failed };
  struct TrackInput { uint8_t id; bool tracking; bool finite_position;
                      ros::Time stamp, now; double timeout_sec{0.3}; double loss_grace_sec{0.15}; };
  void enter(); void leave();
  void markVisionSwitching(); void markVisionReady(const ros::Time&); void markVisionFailed();
  void updateTrack(const TrackInput&, double track_before_shoot_sec = 0.0);
  bool active() const; bool isVisionReady() const; bool shouldTrack() const;
  bool shouldConfirmRune() const; bool shouldShoot() const;
  double trackElapsedSec(const ros::Time&) const; State state() const;
  // 内部常量 kBuffTrackId = 12
};
```

- **主项目现状**：完全缺失（能量机关整个流程无）。
- **移植要点**：`AimBuffFlow` 是纯状态机，直接复制。但完整能量机关还需要 `VisionTargetSwitcher`（2.2.4）与 `AimBuffAttemptTracker`（`tactical_policy.h`，2.1.8）配套。主项目需要在 `Subscriber` 里订阅 `SentryInfoBaseline`（能量机关激活状态）与 buff 相关的 track（id=12）。

#### 2.1.7 round_search_flow.h — 环形搜索决策（P1）

参考 `include/rm_behavior_tree/common/round_search_flow.h`。

```cpp
enum class RoundSearchFlowDecision { RoundSearchEnemy, InverseGimbal, TrackEnemy };
inline RoundSearchFlowDecision resolveRoundSearchFlow(
    bool inverse_window_active, bool track_enemy_allowed,
    bool inverse_preempts_track, bool inverse_allowed);
```

- **主项目现状**：`gimbal_behavior` 子树用 `ReactiveIfThenElse` 硬编码了类似的顺序，但没有"反云台窗口激活/抢占"概念。
- **移植要点**：纯函数直接复制，可作为 `gimbal_behavior` 子树的决策依据，或改成一个 `Script`/条件节点组合。

#### 2.1.8 tactical_policy.h — 战术策略（P0，最大的一块）

参考 `include/rm_behavior_tree/common/tactical_policy.h`。此文件同时含 `rm_behavior_tree` 命名空间（纯策略）与全局命名空间（`PostureManager`）。

`namespace rm_behavior_tree` 下：

```cpp
class FixedPriorityArbiter { using Attempt = std::function<bool()>; static bool select(...); };
class ChassisModeAvailabilityResolver { using Unavailable = std::function<bool(int)>; static int resolve(...); };
class AmmoSupplyArrivalWatchdog { void configure(...); void observe(...); void resetArrival(); void resetBattle(); bool blockedForBattle() const; };
struct AimBuffActivationInput {...}; bool shouldEnterAimBuff(const AimBuffActivationInput&);
class OpeningObjectiveTracker { enum Phase{OpeningOutpost, NormalStrategy}; void syncBattle(...); void completeOutpost(); Phase phase() const; };
enum class EngineerPhase { Unknown, Mining, LeftMining, ExchangeReached, AssemblyConfirmed };
class EngineerPhaseTracker { void reset(); bool update(const EngineerRegionObservation&, bool hp_fresh, bool pos_fresh, bool engineer_alive, double present_time, double stable_sec); EngineerPhase phase() const; };
struct EngineerPostOutpostContext/Decision {...}; bool evaluateEngineerPostOutpost(...); bool shouldApplyEngineerPostureRequest(...);
class AimBuffAttemptTracker { /* 完整尝试状态机 */ void syncBattle(...); void beginAttempt(...); ... };
bool isGotoMode(int); bool shouldStartProtectHeroDepartureNoGyro(...); bool shouldKeepProtectHeroDepartureNoGyro(...);
```

全局命名空间 `PostureManager`（比主项目版本更完整）：

```cpp
class PostureManager {
  void update(...); void updateAt(...); void resetOutsideBattle(...);
  static PostureMode decideBaseModeAt(...); void buildEffect(...); void fillSentryCmd(...);
  static bool canAdoptCandidate(...); static bool forceSafetyMove(...);
  static bool refereePostureIsFresh(...); static bool shouldUseEnhancedDefense(...);
  static bool shouldRequestEnhanced(...); ...
  // 阈值成员：switch_cooldown_sec_=5.0, posture_decay_threshold_sec_=180.0,
  // enhanced_posture_limit_sec_=15.0, track_enemy_attack_hold_after_exit_sec_=5.0,
  // enhanced_defense_base_hp_threshold_=2000, enhanced_defense_fortress_hold_sec_=12.0 …
};
```

- **主项目现状**：
  - `FixedPriorityArbiter` / `ChassisModeAvailabilityResolver`：无（主项目无决策仲裁）。
  - `AmmoSupplyArrivalWatchdog` / `OpeningObjectiveTracker` / `EngineerPhaseTracker` / `AimBuffAttemptTracker`：无。
  - `posture::PostureManager`（`src/common/posture_manager.cpp`）：已有 Move/Attack/Defense + 冷却 + 衰减 + TrackEnemy 逻辑，但**缺**增强姿态、工程车姿态请求、裁判姿态同步。
- **移植要点**：这是移植量最大的文件。纯状态机（`FixedPriorityArbiter`、`AmmoSupplyArrivalWatchdog`、`OpeningObjectiveTracker`、`EngineerPhaseTracker`、`AimBuffAttemptTracker`、`EngineerPostOutpost*`）可原样复制。`ChassisModeAvailabilityResolver` 依赖主项目的模式枚举，需适配枚举编号。全局 `PostureManager` 应**与主项目 `posture::PostureManager` 合并**，把增强姿态/工程车请求/裁判同步补进主项目版本，而非整体替换。

#### 2.1.9 target_id_compat.h — 目标 ID 兼容（P1）

参考 `include/rm_behavior_tree/common/target_id_compat.h`，`namespace rm_behavior_tree::target_id_compat`。

```cpp
constexpr uint8_t kInternalOutpostId = 6, kInternalSentryId = 7;
constexpr uint8_t kLegacyDxTrackSentryId = 6, kLegacyDxTrackOutpostId = 12;
inline rm_msgs::TrackData normalizeTrackData(const rm_msgs::TrackData&, bool legacy_dx_track_ids);
inline uint8_t normalizeDetectionId(uint8_t id, bool legacy_dx_track_ids);
inline rm_msgs::TargetDetectionArray normalizeDetectionArray(const rm_msgs::TargetDetectionArray&, bool legacy_dx_track_ids);
```

- **主项目现状**：无。主项目 `CheckTargetType`/`UpdateAimPriority` 直接用 `TrackData.id` / `TargetDetection.id`，未处理 legacy dx_track 的 `id=12`(前哨)/`id=6`(哨兵) 冲突。
- **移植要点**：直接复制，在 `Subscriber` 回调里对 `TrackData`/`TargetDetectionArray` 做归一化后缓存。

#### 2.1.10 search_enable_point_async.h — 异步追击点选择（P1）

参考 `include/rm_behavior_tree/common/search_enable_point_async.h`。

```cpp
class SearchEnablePointAsyncCaller {
  using CallFunction = std::function<bool(service_processor::SearchEnablePoint&)>;
  enum class Status { Idle, Pending, Success, TimedOut, Failed };
  struct PollResult { Status status; service_processor::SearchEnablePoint service; };
  explicit SearchEnablePointAsyncCaller(std::string service_name, CallFunction = {});
  bool start(service_processor::SearchEnablePoint service, const ros::Time& now);
  PollResult poll(const ros::Time& now, double timeout_sec);
  void invalidate(); bool hasCallInFlight() const;
};
```

- **主项目现状**：`NavigationTools::chase()` 用**同步** `service_client_.call(srv)`（`src/common/tools.cpp`），会阻塞 BT tick。
- **移植要点**：直接复制，替换 `NavigationTools::chase()` 里的同步调用。主项目 `Relocate` 节点已示范了 `std::thread(...).detach()` 模式，风格一致。

### 2.2 需要改写成 BT 节点 / tools 工具的 ROS 依赖逻辑

这些类依赖指令发送器 / 话题 / 服务，不能原样搬，需按主项目"BT 节点 + tools"改造。

#### 2.2.1 决策流水线 decideChassisMode / decideGimbalMode / decideShooterMode（P0）

参考 `action_node.h: SimpleAction` 的私有方法（非 BT 节点）：

```cpp
// SimpleAction 私有决策（约 3700 行文件的主体）
decideChassisMode();  // 裁判在线 → 战斗 → inBattle → applyDefaultChassisDecision()
                      //   = FixedPriorityArbiter 链：恢复→客户端按键→保护基地→能量机关→
                      //     开局前哨→工程车→堡垒→中期(<240s)/后期(≥240s)；后过滤：模式覆盖/位姿合法性/可用性回退
decideGimbalMode();   // debug 覆盖 → 能量机关视觉窗 → 前哨瞄准 → 正常战斗优先级
                      //   (Snapshot → 反云台 hold → Track override → 反云台 → 兜底搜索)
decideShooterMode();  // 执行阻塞 → 子弹 → 能量机关确认 → buff 跟踪 → Track 授权
```

- **主项目现状**：无统一决策类；决策硬编码在 XML（`timeBasedDecision` 子树只有 `0~120s打前哨 / 120s+守堡垒` 二分；`gimbal_behavior`/`shooter_behavior` 子树也是硬编码）。
- **移植要点（关键设计选择）**：主项目是"胖 BT"架构，两种适配路径：
  - **路径 1（推荐）**：新增 `tools::ChassisDecisionPolicy` / `GimbalDecisionPolicy` / `ShooterDecisionPolicy` 类（对应参考 `SimpleAction` 的 decide* 私有方法 + `tactical_policy.h` 的仲裁器），由一个新的 `DecideChassisMode`/`DecideGimbalMode`/`DecideShooterMode` BT 节点调用，把结果写入黑板 `chassis_mode/gimbal_mode/shooter_mode`；XML 树改为"Decide → Send"两步（对齐参考 Auto 子树结构）。
  - **路径 2**：把优先级链展开成 `ReactiveFallback` 子树。缺点是决策不易单测、优先级顺序改动要动 XML。
- **建议**：选路径 1，同时把参考的 13 个决策 gtest 一并迁移。

#### 2.2.2 complex_behavior 模式实现（P0/P1）

参考 `include/rm_behavior_tree/complex_behavior/`。主项目对应逻辑分散在 `chassis_action_node.h` / `gimbal_action_node.h` / `shooter_action_node.h` / `manual_action_node.h` 的 BT 节点里。

**BehaviorBase（`complex_behavior/common/behavior_base.h`）** 提供底层原语：

```cpp
class BehaviorBase {
  virtual void sendChassisCmd(); virtual void cancelGoal(); virtual void sendShooterCmd();
  void sendGimbalSafeHold(); void setGimbalDirectPoint(PointStamped map_pt);
  void setGimbalTrajPoint(PointStamped); void setGimbalTraj(yaw, pitch, frame_id);
  void setGimbalRate(); void setGyroInCombat(); void setGyroBeforeCombat();
  void stopAllMotion(); bool timeoutJudgement(begin, duration);
  void lidarTwist(yaw_vel); void yawStrafe(left, right, interval);
  void pitchStrafe(min, max, outside_vel, inside_vel, breach_threshold);
};
```

- **主项目现状**：`tools::GimbalTools` 已有 `lidarTwist/updatePitchStrafeDirect/setStackGimbalRate/setGimbalDirectPoint/setStackGimbalTrack`，`CmdTools` 已有 `setGyroInCombat` 的部分（在 `SetGyroInCombat` 节点）。**缺** `setGyroBeforeCombat`、`yawStrafe`、`alignToRoadAreaYaw`。
- **移植要点**：不引入 `BehaviorBase` 基类（主项目没有"behavior 对象"概念），而是把缺失原语补进 `GimbalTools`/`CmdTools`/`NavigationTools`。

**ChassisBehavior（`chassis_behavior.h`，22 模式）** 的关键方法签名（主项目已分散实现部分）：

```cpp
// 命名巡逻区跳转（每个 → gotoPatrolArea("<area_name>")）
protectHeroSnipeOutpost() gotoCentralTableLands() gotoHitEnemyLowGroundRobot()
gotoOwnFortressArea() gotoProtectBaseArea() gotoEnemyExpresswayStandby()
gotoOwnExpresswayStandby() gotoOwnBasePatrolArea() gotoProtectHeroSnipeArea()
gotoEnemyBasePatrolArea() gotoEnemyFortressArea() gotoHitBuffFanArea()
gotoAimBuffArea() gotoEnemyBaseArea() gotoDefenseOwnBase() gotoHpReturnArea()
gotoOwnOutpost() gotoHoleUPArea() gotoSentryPatrolArea() gotoAttackEngineer()
abnormalBackHome() avoidDrone()
// 特殊动作
alignToRoadAreaYaw() gotoEnemyOutpost() gotoConductPoint() gotoConductPointAndStand()
conductAbnormalGyro() chassisSlowGyro() abnormalStill() safeStopForInvalidPose()
chase() unChase() patrol(point, residence, is_conduct)
// 状态机/查询
setOpeningOutpostCycleEnabled() isOpeningOutpostCycleFinished()
isOpeningOutpostCycleRetryExhausted() resetOpeningOutpostState()
isPatrolModeBlocked(ChassisMode) resetPatrolRetryStateForBattle() hasPatrolPoints(area)
getPatrolPoint(area) getResidenceTimeAtPoint(area) getConductPoint() checkActionConnect()
```

- **主项目现状对照**：`chassis_action_node.h` 已实现 `ChassisSlowGyro/AbnormalStillStopAllMotion/PatrolAbnormalBackHomeGoal/PatrolAttackEnemyPositiveArea/PatrolOwnOutpostArea/PatrolEnemyOutpostArea/PatrolSentryPatrolArea/GotoReturnBloodArea/PatrolHoleUpArea/GotoEnemyBaseArea/GotoAttackEnemyEngineer/GotoConductPoint/ChaseEnemy(未完成)/SetGyroInCombat/PatrolTestArea/GotoTrapezoidArea/GotoBaseDefenceArea/GotoOwnFortress`。
- **缺失**：`gotoCentralTableLands`、`gotoHitEnemyLowGroundRobot`、`gotoEnemyExpresswayStandby`、`gotoOwnExpresswayStandby`、`gotoOwnBasePatrolArea`、`gotoProtectHeroSnipeArea`、`gotoEnemyBasePatrolArea`、`gotoEnemyFortressArea`、`gotoHitBuffFanArea`、`gotoAimBuffArea`、`gotoDefenseOwnBase`、`gotoOwnOutpost`、`gotoHoleUPArea`、`gotoSentryPatrolArea`、`avoidDrone`、`alignToRoadAreaYaw`、开局前哨循环、巡逻失败冷却阻塞、`hpReturnAreaName` 的动态回血区选择。
- **移植要点**：这些"命名巡逻区跳转"本质都是 `gotoPatrolArea(name)` 的薄封装。主项目已有 `NavigationTools::patrol` + `getPatrolPoint`，只需：① 补一个 `mode→area_name` 映射表（参考 `patrolAreaForMode`）；② 补齐缺失 area 的 `PatrolXxx` BT 节点；③ 把 `patrol(point, residence, is_conduct)` 的失败冷却/缺失点阻塞逻辑补进 `NavigationTools`。

**GimbalBehavior（`gimbal_behavior.h`，11 模式）**：

```cpp
yawSlowRound() abnormalStill() debugHoldCurrent() lidarTowardsFront()
roundSearchEnemy() fanSearchEnemy() inverseGimbal() aimOutpost() aimBuffFan() aimBase() trackEnemy()
// 查询
isInverseTrajInProgress() hasInverseLock() isInverseWindowActive()
```

- **主项目现状**：`gimbal_action_node.h` 已有 `YawSlowRound/InverseGimbal(仅后摄)/TrackEnemy/PreAimingOutpost/PreAimingBase/SetGimbalMode/UpdateAimPriority`。
- **缺失**：`fanSearchEnemy`（扇形搜索）、`lidarTowardsFront`、`aimBuffFan`、`debugHoldCurrent`、`roundSearchEnemy`（主项目用 `YawSlowRound` 近似）、反云台的**左右侧检测 + 侧向 ID 保持 + 抢占 Track**、前哨瞄准 2 轮未命中回退。
- **移植要点**：`fanSearchEnemy`/`lidarTowardsFront`/`aimBuffFan` 需在 `GimbalTools` 补 `yawStrafe` 原语与静态点集加载（参考 `aimStaticPointSet`/`loadStaticPointSet`）。反云台左右侧检测依赖主项目缺失的左右 `Processor_left/right` 检测话题（见 3.4）。

**ShooterBehavior**（`shooter_behavior.h`）：

```cpp
void push(); void ready(); void stop();   // 对应 ShootCmd::PUSH/READY/STOP
```

- **主项目现状**：`shooter_action_node.h` 已有 `ShooterStop/ShooterReady/ShooterPush/SetShooterMode`，基本等价。无缺口。

**Manual**（`manual.h`）：

```cpp
void sendChassisCmd(); void sendGimbalCmd(); void sendShooterCmd();
```

- **主项目现状**：`manual_action_node.h` 已有 `ManualSendChassisCmd/ManualSendGimbalCmd/ManualSendShooterCmd`，逻辑与参考基本一致。无缺口。

#### 2.2.3 双云台 / 视觉切换 DxTrackSwitchCaller（P1）

参考 `include/rm_behavior_tree/common/dx_track_switch_caller.h`：

```cpp
class DxTrackSwitchCaller {
  static std::vector<int> armorTargetIds(int armor_target_type);  // ARMOR_OUTPOST_BASE→{6}…
  static bool hasRequiredConnections();
  static int processorRequestColor(int color);                    // buff 请求颜色反相
  bool callService(); bool isCalling(); bool getIsSwitch(); void resetSwitchResult();
  void setEnemyColor(int); void setTargetType(int); void setArmorTargetType(int);
  void setExplicitArmorTargetIds(std::vector<int>); ...
  void setExposureLevel(int);
};
```

- **主项目现状**：`VisionCalibrate` 节点内只有一个 `rm_common::SwitchDetectionCaller`（`/Processor/status_change`），无左右 Processor、无 buff/曝光/预测切换、无 explicit target ids。
- **移植要点**：把 `DxTrackSwitchCaller` 改造成 `tools` 下的一等工具类（或直接复制后把 `BasicControl` 依赖去掉，注入 `ros::NodeHandle`），并在 `CmdTools` 或新建 `VisionTools` 中持有实例。主项目还需补订阅左右检测话题。

#### 2.2.4 VisionTargetSwitcher / PlannerPolicyManager（P1）

参考 `include/rm_behavior_tree/common/control_managers.h`（模板类，依赖 `BasicControlT`）：

```cpp
template <class BasicControlT> class PlannerPolicyManager {
  void apply(); bool gyroEnabled(); double sideWindow(); double minForwardVel(); ...
};
template <class BasicControlT> class VisionTargetSwitcher {
  enum Result{Ready, Switching, Failed}; enum Service{Detection, Exposure, Forecast, Buff};
  void setRetryInterval(double); void enterSmallBuffWindow(); void enterBigBuffWindow();
  void enterBuffWindow(); void restoreArmorWindow(); ...
};
```

- **主项目现状**：`PlannerTools` 已有 `setLimitVelAndSlideWindow/setGyroSpeed`，但无"运动策略（side_window_mode/min_forward_vel）"概念；`VisionTargetSwitcher` 完全缺失。
- **移植要点**：模板参数 `BasicControlT` 在主项目无对应，改为注入 `ros::NodeHandle` + 发送器引用。`PlannerPolicyManager` 逻辑并入 `PlannerTools`；`VisionTargetSwitcher` 新建 `tools::VisionTargetSwitcher`（依赖 2.2.3 的切换 caller）。

#### 2.2.5 SentryCmd 发布（P0，含修复）

参考 `action_node.h: GetSentryCmd` 节点 + `union_command_sender.h: SentryCommandManager`：

```cpp
class SentryCommandManager {
  // 节流周期：符文确认 0.1s / 复活 0.1s / 默认 1.0s；变化检测 isSameCommand
};
// GetSentryCmd: BT::SyncActionNode，统一节流发布 /sentry_cmd
```

- **主项目现状**：**`sentry_cmd_pub_` 只 advertise 从未 publish**（`src/perception_layer.cpp:32` 广告，`posture_manager.cpp` 只 `fillSentryCmd()` 填 `posture_cmd` 不发布）。`ReviveIfDead` 把 `confirm_respawn/need_supply/has_revived/self_is_weak` 写成**黑板输出**而非写入 `SentryCmd`。
- **移植要点**：新增一个 `PublishSentryCmd` BT 节点（或主循环里节流发布），把黑板里的 `confirm_respawn`/`posture_cmd`/`confirm_rune_activating` 汇总到 `rm_msgs::SentryCmd` 后发布；移植 `SentryCommandManager` 的节流/变化检测。

### 2.3 共享状态结构移植

参考 `include/rm_behavior_tree/common/auto_control_info.h`（全局命名空间）定义了完整共享状态，主项目对应物是**黑板 + `types.h`**。

```cpp
// 全局命名空间
class AutoControlFeedbackSink { /* 纯虚：updateRefereeStatus/updateTrackData/sendMoveBaseGoal/… */ };
class AutoControlInputSnapshot {  // 输入快照（const 视图）
  enum class InverseSide { NONE, LEFT, RIGHT };
  // 全部消息成员 + freshness 方法 + 6 个敌机雷达话题时间戳
};
class AutoControlInfo {           // 共享可变状态
  enum class ChassisMode { /* 22 值 */ };
  enum class GimbalMode { /* 11 值 */ };
  enum class BoosterMode { Stop, Ready, Push };
  enum class PostureMode : uint8_t { Move=0, Attack=1, Defense=2 };
  enum class TacticalIntent : uint8_t { Transit, Engage, Hold, Recover, DefendBase, AttackObjective };
  enum class RobotType { HERO=1, ENGINEER, STANDARD_3, STANDARD_4, STANDARD_5, OUTPOST, SENTRY, BASE };
  struct ENEMY_INFO { ... life_state/aim_priority/invincible_mode/hp ... };
  std::unordered_map<RobotType, ENEMY_INFO> enemy_info_; std::unordered_map<RobotType, OWN_INFO> own_info_;
  // 大量配置/状态成员（zones_/patrols_/chase_restricted_zones_/aim_priority_/…）
};
```

- **主项目现状**：`types.h` 有 `ChassisMode(22)/GimbalMode(9)/ShooterMode(3)/InvincibleMode/RobotType/ENEMY_INFO/CHASE_JUDGE`，但 `ENEMY_INFO` 未被完整消费，无 `own_info_` 聚合，无 `BoosterMode`/`TacticalIntent` 对齐，无敌机雷达话题。
- **移植要点**：**不要照搬 `AutoControlInfo` 单例**。建议把其中"决策需要的状态"精简为黑板键 + 一个 `tools::EnemyInfoTable`（对应 `enemy_info_`/`own_info_` + `EnemyHpStateTracker`）。枚举编号需与主项目 `types.h` 对齐（两项目 `ChassisMode` 编号不同，见附录 6.1）。

### 2.4 需要新增的订阅/发布（ROS 接口面）

主项目 `perception::Subscriber` / `Publisher` 与参考项目相比的缺口：

| 接口 | 参考项目 | 主项目 | 用途 |
|---|---|---|---|
| 订阅 `radar_wireless_enemy_robot_hp`（及位置/弹药/金币/buff/callsign 共 6 个） | ✅ | ❌ | 敌人 HP 无敌检测、工程车策略 |
| 订阅左/右检测 `Processor_left/right` result | ✅ | ❌ | 反云台左右侧检测 |
| 订阅 `SentryInfoBaseline`（能量机关状态） | ✅ | ❌ | AimBuff 流程 |
| 发布 `/sentry_cmd` | ✅ 节流 | ⚠️ advertise 未 publish | 裁判指令 |
| 发布 `/map_sentry_data` | ✅ 1Hz | ⚠️ advertise 未 publish | 小地图路径 |
| 发布 `/sentry_target_to_referee` | ✅ | ⚠️ advertise 未 publish | 攻击目标上报 |
| 服务 `/get_enable_point` | ✅ 异步 | ⚠️ 同步 | 追击点选择 |
| 服务 `buff/forecast/exposure status_switch` | ✅ | ❌ | 视觉切换 |

---

## 3. 需要重构的点（主项目自身问题）

| # | 问题 | 位置 | 建议 |
|---|---|---|---|
| R1 | 决策逻辑写死在 XML，难复用/单测 | `config/untitled_1.xml`、`test.xml` | 决策下沉到 C++ 策略类（见 2.2.1），XML 只编排 |
| R2 | `SentryParamLoader` 单类 9 个加载函数，构造函数带 `ROS_INFO("1".."9")` 调试输出 | `include/common/sentry_param_loader.h` | 按域拆分；删调试输出 |
| R3 | `types.h` 的 `ENEMY_INFO/CHASE_JUDGE` 定义了几乎未用 | `include/common/types.h` | 对齐参考 `enemy_info_` 结构并真正消费 |
| R4 | 动作节点头文件混入 `.cpp` | `include/behavior_tree/common/action_node.cpp` | 移到 `src/` |
| R5 | 6 个 TODO 空条件节点 | `include/behavior_tree/condition_node.h` | 用参考逻辑填充或删除 |
| R6 | `main.cpp` 硬编码 `untitled_1.xml`，忽略 launch 的 `xml_file_path` | `src/main.cpp:63` | 读 `~xml_file_path` 参数 |
| R7 | 底盘/云台枚举编号与参考不一致，用 `int` 黑板传模式 | `types.h` + 各 `SetXxxMode` | 统一枚举 + 命名 |
| R8 | 重复 include / 多余依赖 | `src/main.cpp`、`CMakeLists.txt` | 清理 |

---

## 4. 需要修复的 bug / 不一致

| # | 问题 | 位置 | 修复 |
|---|---|---|---|
| F1 | **`SentryCmd` 从未发布** | `src/perception_layer.cpp:32`；`posture_manager.cpp` 只填不发布 | 新增发布逻辑 |
| F2 | **`MapSentryData` 路径从未发布**（`pathTransform` 死代码） | `src/common/tools.cpp:212`；`main.cpp` | 主循环接线 `sendPathData` |
| F3 | **`SentryAttackingTarget` 从未发布** | `src/perception_layer.cpp:34` | 接线 |
| F4 | tick 频率 2000Hz 异常 | `src/main.cpp:78` | 改 100Hz |
| F5 | launch 传 `test.xml` 而 main 硬编码 `untitled_1.xml` | `launch/new_behavior_tree.launch` vs `main.cpp` | 统一走参数 |
| F6 | `CMakeLists.txt` 的 `FILE(GLOB ALL_SOURCES)` 未使用，`add_executable` 手写源列表且 `common/action_node.h` 重复 | `CMakeLists.txt` | 规范化 |
| F7 | `ReactiveIfThenElse` 条件返回 RUNNING 抛异常 | `include/behavior_tree/common/control_node.h` | 容错 |
| F8 | `IsBulletsRemain` 硬编码上限 2000（参考 5000） | `condition_node.h` | 对齐参数 |
| F9 | `PreAimingOutpost/Base` 越界/无限循环风险 | `gimbal_action_node.h` | 对齐参考 2 轮回退 |

---

## 5. 移植建议顺序（依赖关系）

1. **基础设施 + 修复**（P0）：F1/F2/F3 接线 → 移植 `input_freshness.h`、`target_id_compat.h`、`enemy_attackability.h` → 补齐敌机雷达/左右检测订阅（2.4）→ 对齐共享状态（2.3）。
2. **决策策略**（P0）：`chase_policy.h`、`search_enable_point_async.h` → `tactical_policy.h` 的仲裁器 + `SimpleAction` 的 decide* 逻辑，改造成 `Decide*` 策略类/节点（2.2.1）。
3. **复杂流程**（P1）：AimBuff（`aim_buff_flow` + `AimBuffAttemptTracker` + `VisionTargetSwitcher`）、工程车（`EngineerPhaseTracker`）、补给回血（`AmmoSupplyArrivalWatchdog` + 键盘命令解析）。
4. **周边**（P1/P2）：云台/底盘增强、双云台切换、重定位增强、姿态增强、测试与 RViz。

---

## 6. 附录：枚举/节点对照

### 6.1 底盘模式（ChassisMode）对照

| 参考 AutoControlInfo::ChassisMode | 主项目 types::ChassisMode | 主项目实现 |
|---|---|---|
| ProtectHeroSnipeOutpost | （无） | 缺失 |
| GotoCentralTableLands | GotoTrapezoidalHighland（近似） | 部分 |
| GotoHitEnemyLowGroundRobot | （无） | 缺失 |
| GotoOwnFortressArea | GotoOwnFortress | 有 |
| GotoProtectBaseArea | GotoBaseDefenseArea | 有 |
| GotoEnemyExpressWayStandby / GotoOwnExpressWayStandby | （无） | 缺失 |
| GotoOwnBasePatrolArea / GotoProtectHeroSnipeArea | （无） | 缺失 |
| GotoEnemyBasePatrolArea | GotoEnemyBase（近似） | 近似 |
| GotoEnemyFortressArea | （无） | 缺失 |
| GotoAimBuffArea / GotoHitBuffFanArea | （无） | 缺失 |
| GotoHitEnemyOutpostArea | GotoHitEnemyOutpostArea | 有 |
| GotoEnemyBaseArea | GotoEnemyBase | 有 |
| GotoDefenseOwnBase | GotoBaseDefenceArea | 有 |
| ChassisSlowGyro / AbnormalStill / AbnormalBackHome / GotoHpReturnArea | 同名 | 有 |
| Chase / UnChase | Chase / UnChase | Chase 未完成 |

### 6.2 云台模式（GimbalMode）对照

| 参考项目 | 主项目 | 主项目状态 |
|---|---|---|
| YawSlowRound / AbnormalStill / TrackEnemy | 同名 | 有 |
| LidarTowardsFront | （无） | 缺失 |
| RoundSearchEnemy | YawSlowRound（近似） | 近似 |
| FanSearchEnemy | （无） | 缺失 |
| InverseGimbal | InverseGimbal | 有（仅后摄） |
| AimBuffFan / DebugHoldCurrent | （无） | 缺失 |
| AimOutpost / AimBase | PreAimingOutpost / PreAimingBase | 近似 |

### 6.3 参考项目 13 个 gtest 套件（可随策略类一并迁移）

`chase_policy_test`、`enemy_attackability_test`、`posture_manager_test`、`aim_buff_flow_test`、`architecture_contract_test`、`auto_control_refresh_test`、`client_map_chassis_mode_test`、`control_mode_transition_test`、`dx_track_switch_caller_test`、`engineer_post_outpost_policy_test`、`fixed_priority_arbiter_test`、`input_freshness_test`、`xmlrpc_validation_test`。

---

*（完）*
