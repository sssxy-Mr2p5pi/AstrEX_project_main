# 固定腕抓取仿真验收 · 2026-12-05

同一份三头 YOLO 控制器经 AstrBotEX 驱动，Isaac 的 8 个场景全部完成抓取，MuJoCo 的 5 个杯、瓶场景完成抓取，3 个纸盒未通过。原调用方取回了全部 16 个物理终态，EX 账本中的命令与原生 ROS Goal 逐项吻合。

## 逐例结果

每例使用 A1、0.30 N·m、摩擦系数 0.60、固定腕和 120 Hz 控制。Isaac 物理频率为 120 Hz，MuJoCo 为 480 Hz。物理通过要求双侧接触、物体抬升至少 40 mm、相对滑移至多 20 mm、连续保持至少 0.50 s，并取得放回和张爪回执。表中三列数值来自完整抬升阶段。未到达该阶段的场景以“—”标记，双侧接触取自闭合阶段。

| 引擎 | 场景 | EX 终态 | 控制器结果 | 接触 | 抬升 mm | 滑移 mm | 保持 s | 最终操作 | 物理回执 SHA-256 前 12 位 |
|---|---|---|---|---|---:|---:|---:|---|---|
| mujoco | O001 | succeeded | `GRASP_PASS` | 双侧 | 40.71 | 0.27 | 1.72 | 放回、张开 | cc543a905450 |
| mujoco | O007 | succeeded | `GRASP_PASS` | 双侧 | 40.73 | 0.24 | 1.75 | 放回、张开 | db4811434356 |
| mujoco | O009 | succeeded | `GRASP_PASS` | 双侧 | 40.78 | 0.30 | 1.63 | 放回、张开 | d528bca42cd9 |
| mujoco | O019 | succeeded | `GRASP_PASS` | 双侧 | 40.48 | 2.07 | 1.57 | 放回、张开 | fab27d10ad18 |
| mujoco | O025 | succeeded | `GRASP_PASS` | 双侧 | 40.59 | 1.81 | 1.70 | 放回、张开 | b96fa0b16bfe |
| mujoco | O038 | failed | `GRASP_SLIP_OR_DROP_AT_PRELIFT` | 双侧 | — | — | — | 回落、张开 | bb8bc5cab2d4 |
| mujoco | O041 | failed | `GRASP_SLIP_OR_DROP_AT_PRELIFT` | 双侧 | — | — | — | 回落、张开 | d06264827076 |
| mujoco | O043 | failed | `GRIPPER_HOLD_TIMEOUT` | 双侧 | — | — | — | 恢复张开 | 821f3abd1078 |
| isaac | O001 | succeeded | `GRASP_PASS` | 双侧 | 40.22 | 0.10 | 1.68 | 放回、张开 | 9902d56a14ff |
| isaac | O007 | succeeded | `GRASP_PASS` | 双侧 | 40.75 | 0.14 | 1.72 | 放回、张开 | e44a647b3750 |
| isaac | O009 | succeeded | `GRASP_PASS` | 双侧 | 40.56 | 0.13 | 1.63 | 放回、张开 | d0751c28082b |
| isaac | O019 | succeeded | `GRASP_PASS` | 双侧 | 40.36 | 0.14 | 1.67 | 放回、张开 | 46a7474cabd0 |
| isaac | O025 | succeeded | `GRASP_PASS` | 双侧 | 40.42 | 0.12 | 1.70 | 放回、张开 | 22cbae4c5bab |
| isaac | O038 | succeeded | `GRASP_PASS` | 双侧 | 40.04 | 0.20 | 1.70 | 放回、张开 | 8767dbb17f6a |
| isaac | O041 | succeeded | `GRASP_PASS` | 双侧 | 40.21 | 0.90 | 1.68 | 放回、张开 | 14c54f17e05d |
| isaac | O043 | succeeded | `GRASP_PASS` | 双侧 | 40.46 | 0.07 | 1.70 | 放回、张开 | 3b5add92efa8 |

## 与历史结果对照

12 月 5 日原报告中的 Isaac 8/8 使用较早的绿色爪体视觉，本表给出了三头 YOLO 发布版的八次独立闭环。历史 MuJoCo 为 5/8，失败集中在相同的三个纸盒。O038 的历史结果为抬升时保压超时。O043 的历史结果为试抬时保压超时，并由阶段记录为 `CONTROL_STAGE_FAILED`。下列原运行器对照绕开 EX，由同一份控制器直接连接同一引擎。

- O038 经 EX 回报 `GRASP_SLIP_OR_DROP_AT_PRELIFT`。使用相同场景、力矩和步频直接运行原控制器，结果为 `GRASP_SLIP_OR_DROP_AT_PRELIFT`，张爪确认值为 `true`。
- O043 经 EX 回报 `GRIPPER_HOLD_TIMEOUT`。使用相同场景、力矩和步频直接运行原控制器，结果为 `CONTROL_STAGE_FAILED`，详细原因 `GRIPPER_HOLD_TIMEOUT`，张爪确认值为 `true`。

试抬拒抓与保压超时都发生在引擎执行中。失败触发的先后顺序可能随运行改变，现有证据不足以确定每次差异的单一原因。

## 调用、权限与恢复

1. 假 AstrBot 原会话通过真实 A.E.B. v2 连接 8771。逐例读取目录和 Skill、提交请求、复用同一请求 ID 重试、查询、评估。验收器只读查询 EX 的 SQLite 段账本，核对每例只有一个原生 Goal。其他会话的查询和评估都被拒绝。
2. MuJoCo O001 在首个张爪子命令执行中收到取消。网关为该子命令记录 `canceled / TRIAL_CANCEL`，后端采到新的停稳状态，EX 释放资源。重启 EX 后由原调用方重新查询，终态事件仍是 `2f8a37523ac84b6d93d981fadc061b2e`。重启前后都只有一个原生 Goal 和一个已接受的运动子命令，两份清单逐项相同。
3. 在只有杯子的 O001 请求纸盒。修复前的负例中，YOLO 报告了 `office_cup`，类别门禁仅检查是否存在有效检测，导致误抓。发布版在首次定位时按请求类别筛选同帧实例。重测取得 `REQUESTED_CLASS_NOT_CONFIRMED`，外层 Action 向 EX 返回失败，开爪、下探和其他运动子命令均为 0。另有 4 项回归覆盖异类、空画面、异类共存及同类歧义。
4. 初期联调中，O038 的停稳证明引用错误，EX 将该次执行记为 `unknown` 并保留资源。发布版将新采的停稳状态绑定到对应的 ROS Goal UUID，再由 EX 校验原生回执。早期预热期间的过期反馈按 200 ms 门限拒绝，没有发出运动命令。

## 软件与复现

| 范围 | 实测结果 |
|---|---|
| 内置 EX 的 JetMax 合同与仿真适配 | 137 项通过，另有 66 个子测试通过。覆盖域 71/74、相机来源、引擎会话和成功所需的物理证据。真机 manifest 回归读取控制仓的归档。 |
| A.E.B. v2 客户端 | 39 项通过，包括 localhost 控制通道。 |
| 主仓原有启动器和域预检 | 41 项通过，含工作站 GPU 环境下的启动锁检查。 |
| 固定腕控制器回归 | 375 项通过（含 4 项新增类别用例），1 项跳过，13 项失败。失败名与历史记录一致，涉及旧四轴协议、静态视觉测试、关节及生成模型哈希、旧关节路径。 |
| 干净检出与模型 | 本地构建 ROS 接口及桥接包，独立安装 MuJoCo 和 YOLO 依赖。验证 69 份仿真资产与 36 份办公室环境资产。额外从供应方公开源重建一次，逐文件校验通过。 |
| 真机及外部模型 | 两个仿真域仅在 localhost 通信，全程真机运动 Goal、真机底盘速度发布和 Qwen-VL 调用均为 0。真实 AstrBot 会话仍待联调。 |

控制器以 12 月 5 日原版 249 个文件的 SHA-256 清单为基线。三个权重分别使用通用 COCO 头、办公物体头、夹爪分割头。内置 AstrBotEX 来自上游 `689acade`，A.E.B. 固定在 `c807841c`。[历史冻结清单](config/baseline-sha256.json) · [发布版资产](config/distribution.json) · [安装与会话接入](README.md)

## 回执与校验

下载回执包后，按 `<引擎>/<场景>/` 查找 `terminal.json`、`frontend.json` 和 `result.json`。表中哈希对应 `terminal.json` 的原始字节，其中 `result_sha256` 指向控制器明细。归档顶层的 `index.json` 列出执行引用、终态事件、命令、原生 Goal 和对应引擎会话。取消与错类回执分别位于 `cancel/` 和 `wrong-class/`。原运行器复核的结果位于 `original/mujoco/`。[下载发行附件](https://github.com/sssxy-Mr2p5pi/AstrEX_project_main/releases/tag/jetmax-sim-20261205)

| 发行附件 | SHA-256 |
|---|---|
| `jetmax-sim-assets.tar.gz` | `3c5e6f2ab16aa24326220e0002feafab59102ac6c5e322394b62ac4edfd44530` |
| `jetmax-sim-receipts.tar.gz` | `a2444b1ca406189e45216e5ace96f2982ca06a05a5307b62ea76a377e8280da5` |
