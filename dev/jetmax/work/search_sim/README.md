# JetMax 固定腕抓取仿真

这个后端通过真实 A.E.B. v2 和 AstrBotEX 执行一次桌面抓取。成功时，机械臂定位目标、闭合、试抬、抬升、放回并张爪。假前端只代替 AstrBot 会话。EX 使用本地结构化绑定，两个物理引擎都使用同一份固定腕控制器和三头 YOLO。

## 准备

在仓库根目录运行以下命令。工作站需要 Ubuntu 24.04、系统 Python 3.12、ROS 2 Jazzy、MoveIt 2、ros2_control 和 colcon。图像推理使用项目 Isaac 基线配置的 Python 3.11 与 Torch。Isaac 场景还需要该配置中的 Isaac Sim 5.1、Isaac Lab 2.3.2 和 RTX GPU。MuJoCo 使用 EGL 离屏渲染。[Isaac 环境配置](../../../../config/isaac_baseline.env)

```bash
bash dev/jetmax/work/search_sim/prepare.sh
```

准备命令检出指定的 A.E.B. 子模块，在本目录的 `.cache/` 安装 Python 依赖和 Jazzy 接口。缺少仿真关节插件时，它会从系统配置的 ROS 软件源下载并解包到本目录。权重、MuJoCo 机器人模型和可分发资产随 Release 提供。YCB 扫描和 NVIDIA Office 素材从各自来源获取并在本地转换。解包和转换后的文件均核对 SHA-256。[发行资产与来源](config/distribution.json) · [文件哈希](config/assets-sha256.json) · [Office 哈希](config/desk-sha256.json)

已有发行包时，可传入 `--archive /path/to/jetmax-sim-assets.tar.gz`。离线数据缓存可通过 `--cache /path/to/cache` 指定，文件名为其 SHA-256。历史 CAD 单测另需 `--test-sources`，其中厂商产品页需要与归档日期一致的缓存副本。

## 从假前端抓取

```bash
/usr/bin/python3 dev/jetmax/work/search_sim/run.py --engine mujoco --scene O001 --text '抓起桌上的杯子'
```

将 `--engine` 改为 `isaac` 可运行同一工位。引擎和前端在本机通信，Isaac 使用域 71，MuJoCo 使用域 74。一次启动只接受一个抓取 Goal。再次抓取时重新启动场景，以恢复相同初始条件。程序输出本次运行目录。

| 项目 | 接口 |
|---|---|
| 调用顺序 | `jetmax.catalog.get → jetmax.skill.get → jetmax.execution.submit → jetmax.execution.get → jetmax.execution.assess` |
| EX 动作 | `jetmax_sim.grasp.v1`，参数 `target_class` 可取 `cup`、`bottle`、`carton` |
| 原生 ROS Action | `/jetmax_sim/visual_grasp`，类型 `jetmax_sim_interfaces/action/VisualGrasp` |
| 前端绑定 | A.E.B. 监听 `tcp://127.0.0.1:8771`，EX peer 为 `jetmax-sim-ex`，robot 为 `jetmax-sim`，route 为 `jetmax-simulation` |
| 中文输入 | “抓起桌上的杯子”“抓起桌上的瓶子”“抓起桌上的纸盒”或“抓取杯子”等单步指令。类别无法绑定时返回 `need_intent` |
| 证据 | `frontend.json` 含原调用方获得的 EX 终态和评估，`terminal.json` 含 ROS Goal UUID、引擎会话和物理读数，`result.json` 保留控制器明细 |

场景编号只用于布置工位。请求绑定的类别传到控制器，控制器用当前双摄观测选目标。每次实验使用独立数据目录、仿真 owner 和 localhost DDS 配置。停稳证明指向原 ROS Goal UUID，`evidence_refs` 中的哈希对应本次物理回执。

## 验收与真实 AstrBot 的接入点

```bash
/usr/bin/python3 dev/jetmax/work/search_sim/acceptance.py /tmp/jetmax-grasp-results.json
```

验收器核对 A.E.B. 回执、EX 账本、受控 ROS 子命令和引擎实测。再次执行同一条命令可从已有报告续跑。物理拒抓也会写入报告。测试运行器可加 `--cancel` 在子命令执行中取消，可加 `--restart-check` 在终态后重启 EX 并通过原调用方重新读取账本。[逐例验收报告](ACCEPTANCE.md)

接入真实 AstrBot 时，在同机 A.E.B. 插件中设置以下字段，重载插件后启动仿真。真实会话与假前端共用 8771，每次启动其中一个前端。

```json
{
  "jetmax_enabled": true,
  "control_bind_host": "127.0.0.1",
  "jetmax_control_port": 8771,
  "jetmax_peer_id": "jetmax-sim-ex",
  "jetmax_robot_id": "jetmax-sim",
  "jetmax_route_ref": "jetmax-simulation"
}
```

```bash
/usr/bin/python3 dev/jetmax/work/search_sim/run.py --engine mujoco --scene O001
```

服务模式会等待原会话发起请求。按 Ctrl+C 结束该仿真实例。真实 AstrBot 消息路由仍待现场联调。
