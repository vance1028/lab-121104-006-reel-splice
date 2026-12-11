# 放线滚轮与交班卡扣：仲裁器契约

本文件把现场要求逐条落到 `rtl/spool_arbiter.v` 的接口与行为，并给出可执行的验证入口。
`fixture/source.v`、`fixture/bench.v` 以及 `samples/` 是冻结的夹具与工单，未做任何改动；
仲裁器只通过端口与之连接，台架 `bench/arbiter_tb.v` 把冻结夹具当作真实机械来驱动。

运行：

```
sh bench.sh verify            # 仿真 + 无锁存器综合
sh bench.sh simulate-arbiter  # 仅仿真，波形 build/arbiter.vcd
sh bench.sh synthesize-arbiter
```

台架最后一行 `RESULT: all checks passed …` 表示全部场景通过；失败会返回非零。
读者时钟按契约取 A ≈ 12 MHz、B = 20 MHz；时钟监督窗口按
`FMIN_A/FMAX_A/FMIN_B/FMAX_B`（每 64 个系统拍内的边沿数）判定，约等于 9–16 MHz 与 17–23 MHz。

## 1. 计数与标记

| 要求 | 实现 |
| --- | --- |
| 两只读头计数不同时清零 | 每个读头各有自己的 `pos_a/pos_b` 有向位置、`epoch_a/epoch_b` 代数；没有任何“同时清零”的假设 |
| 滚轮计数回绕与新代重新上电分开 | 同代 63→0（正转）或 0→63（反转）只把有向位置加/减一并给出 `wrap_a/wrap_b` 单拍脉冲；读头局部复位给出 `epoch_pulse_*` 并作废该读头锚点。两者互不冒充；台架 `scenario_wrap`、`scenario_reset_not_wrap`、`scenario_reset_with_pulse` 分别覆盖 |
| 读头局部复位同轮复制脉冲 | 复位优先：`scenario_reset_with_pulse` 断言该轮只出 epoch、不出 wrap、不配对、不签发 |
| 复制脉冲 | 格雷码只能一格步进；一格以上的跳变置 `glitch_alarm` 且不推进位置。`scenario_copied_pulse` 与 `scenario_copied_pair` 覆盖单头与双头同拍复制 |
| 不该在某一时刻把两路最近计数相减 | 段长只在“共标”之后计算：两只读头都看到同一 `(mark_id, piece)` 才各取一个锚点，段长是**各自**相对**自己**锚点的有向位移换算后相减 |

## 2. 共标（common tag）与四拍保证

- 端口 `mark_hit_a/b`、`mark_id_a/b`、`mark_piece_a/b`：每个读头的实物标记传感器。
- 一对匹配在 `LAG_CYCLES`（默认 12 拍）内到达才算确认；同拍到达时相对次序只作为**区间**处理
  （`join_ambig=1`，区间按拍宽展开），不会退化成一次点减。
- 契约：**后到的那只读头进入仲裁域后的第四拍之前**，`join_valid` 必给出，且 `join_ok` 或
  `join_pending` 恰有其一。台架 `pair_due` 检查器对每一对验证这一点。
- 同一标记在同一卡扣上重复经过（线缆短暂后退）**不重新取锚**；台架 `scenario_ownership`
  断言重复经过不改变已交付段（重复后会重锚的话 16 mm 会变成 2 mm）。
- 每个锚点最多兑现一次（`anch_used`）；同一卡扣同一标记的第三次经过不能再出一段实物线。
- 不同实物件即使 `mark_id` 相同也是不同身份：身份是 `(mark_id, physical_piece)`。

## 3. 有向余长与可证区间

```
len  = (pos_a - anchor_a) * MM_A - (pos_b - anchor_b) * MM_B
lo/hi = 锚点区间的上下端 × 各自比例，再加上 offset 修正 adj_lo/adj_hi
```

- 输出 `issue_lo_mm/issue_hi_mm`、`join_lo_mm/join_hi_mm`、`print_lo_mm/print_hi_mm` 都是
  **有符号**（`signed [7:0]`，单位 mm）。线停止时区间收敛到单点（台架按精确值比较：+14、−13、+7、+8 mm）；
  线在过标时仍在运动，区间按拍宽展宽并从两侧夹住真实段（`scenario_ambiguous_order` 断言区间
  非单点、不反向）。
- 可证范围必须覆盖将要放线的真实一段：
  - 资格按**整个区间**判定，而不是中点或均值；
  - 区间完全在 `eligible_min_mm..eligible_max_mm` 之外 → `ST_RANGE`；
  - 区间跨越边界 → `ST_PENDING`（保留旧票、继续等）；
  - 只有区间整体落在许可界内 → `ST_OK`。
- 合格打印时隙**不能**把余长变合格：`window_clip/open/close` 只产生 `print_req`，
  不参与任何长度判定。`scenario_window_independence` 用完全敞开的窗口 + 必然超界的余长，
  断言结果为 `ST_RANGE`。

## 4. 签发、暂扣与打印

- `issue_status`：`0=OK` 新凭据、`1=PENDING` 明确待证、`2=RANGE` 越界、`3=REPLAY` 只能重打。
  `issue_event` 每笔卡扣一拍；`issue_valid` 仅在 `OK` 时置位。
- 签发是寄存的：已挂出的凭据不被后续跨域确认改写（台架对 `print_lo/hi` 与 `issue_lo/hi`
  逐字段比对；`scenario_backlog` 断言前一张未取走的凭据仍在队首、次序与区间不变）。
- 打印队列 `QDEPTH=4`：先挂出的凭据先打；`print_take` 只取队首；空取绝不完成旧票、
  绝不制造物理交班（`scenario_take_empty`）。
- 打印位在 `print_take` 前不归还：`print_req` 需要窗口、读头方向和队首凭据同时到位。
- 暂扣线头：`hold_valid/hold_lo_mm/hold_hi_mm` 在 `stop_once` 时钉住一段仍可能有效的余长区间
  （`scenario_short_stop`）。`stop_once` 同时压住当圈可直通的打印位（`print_req` 被 `stop_hold` 屏蔽），
  已验证不会把该圈时隙放过。
- 打印完成可能迟于下一次开线：`print_window_miss` 记录“合格凭据在窗口内未取走”，
  不据此推断线位已空或物理交班已结束。
- `print_only`：只按旧票重打，不动卡扣、不产生新的实物出线，并把原 `seq/lo/hi` 原样带出
  （`scenario_duplicate_print`）。

## 5. 跨代

- B 的代由 `generation_b` 驱动（每次局部复位轮恰好 +1）；A 无该计数器，由 `cold` 或可选
  `reset_a` 推进代数。
- 复位后同一实物件必须在**两读头**都重新取到同一 `(mark, piece)`，`join_cross` 才置位；
  只有 B 的局部零点不能交割（`scenario_cross_generation`、`scenario_reset_a`）。
- 换成另一实物件时不得继承连续性（`scenario_cross_generation_mismatch`）。
- 已收的旧标签在复位前保持有效（claim 表 `UTAB=8` 不随读头复位清空，只有 `cold` 清空）。

## 6. 卡扣归属

- `clip_cmd` 且 `print_only=0` 表示真实换位；`actual_holder` 随之后移。
- 同一固定接头随后经过回转时，只有卡扣**实际换位**并重新共标后才变更归属
  （`reanchor` 要求标记 / 实物件 / 卡扣三者之一真正改变）。同标记同卡扣的重复经过不重锚。
- 重复打印不会在旧标签已领取后凭另一盘重复标再出一份实物线。

## 7. 时钟域与确认

- 所有读头域信号（格雷码、复位、代、标记命中与标签字段）都经两级同步后使用，并进行代数限定。
- 首先在仲裁域观测到的边沿最多比物理边沿晚三拍；锚点因此存放为覆盖这段历史的区间，
  再外加同拍未同步的一格裕量（按每头一格计），所以打印区间可证覆盖真实段。
- 跨域确认不会让已挂出的段变动（见 §4 的寄存与逐字段比对）。
- `freq_ok/freq_alarm` 在两个约定频率下通过；`scenario_*` 中还断言了无锁存器综合。

## 8. 参数

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| `MM_A` / `MM_B` | 5 / 3 | 每个有向格对应的毫米数 |
| `LAG_CYCLES` | 12 | 两读头标记命中的最大仲裁拍间隔 |
| `QDEPTH` | 4 | 打印回执队列深度 |
| `UTAB` | 8 | 已接受凭据表深度（跨读头复位保持，`cold` 清空） |
| `FMIN_A/FMAX_A` | 12/20 | 每 64 拍的 A 边沿数窗口（≈9–16 MHz） |
| `FMIN_B/FMAX_B` | 22/30 | 每 64 拍的 B 边沿数窗口（≈17–23 MHz） |

## 9. 台架场景对照

| 场景 | 覆盖 |
| --- | --- |
| `routine` | 正向放线、共标、精确 +14 mm、打印取走 |
| `reverse` | 负向余长、精确 −13 mm |
| `short_stop` | 止转窗钉住暂扣线头、压住当圈可直通的打印位 |
| `cross_generation` | B 复位、同标重取、跨代续段 +7 mm |
| `wrap` | 同代 63→0 延展（+8 mm），不重锚 |
| `ownership` | 重复经过不重锚；已消耗锚点不出第二段 |
| `duplicate_print` / `number_reuse` | 旧票重打；编号复用但实物件不同仍是新身份 |
| `window_independence` | 合格时隙不能把越界余长变合格 |
| `reset_not_wrap` / `reset_a` / `reset_with_pulse` | 复位与回绕、局部复位、复位同轮复制脉冲 |
| `cross_generation_mismatch` | 另一实物件不继承连续性 |
| `backlog` / `take_empty` | 未取回执不丢、空取不是物理交班 |
| `ambiguous_order` | 运动中配对只确定区间，区间覆盖真实段 |
| `copied_pulse` / `copied_pair` | 复制脉冲单头/双头均被拒绝 |
