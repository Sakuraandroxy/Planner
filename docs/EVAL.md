# 评测子系统

这个系统对 Planner 在 TravelUAV（UE4 AirSim）数据集上的端到端能力做闭环打分。
把自然语言指令跑成真实飞行轨迹，再按官方 `metric.py` 算出 SR / OSR / NE / SPL，产出可被仪表盘读取的运行记录。

这套东西和主 Planner 仓库是**完全隔离**的：它不复用主服务的 HTTP 接口，而是直接在进程里装配 Planner 的 visual-goal 工作流，连 UE4 仿真器自己拉起、自己连端口、自己 spawn 目标物。
跑评测时只管在 `eval/` 目录下执行。

## 能做什么

| 模式 | 命令                                                                | 干的事                                                                      |
| ---- | ------------------------------------------------------------------- | --------------------------------------------------------------------------- |
| 单集 | `python eval/run.py one --scenes TropicalIsland --limit-episodes 1` | 跑一个 episode，看这一条指令到底飞没飞到，产出一份 per-episode 记录         |
| 批量 | `python eval/run.py batch --scenes TropicalIsland,ModularPark`      | 按场景分组跑整批，算出聚合指标，写 CSV + metrics.json                       |
| 看板 | `python eval/run.py serve`                                          | 启动 HTTP 仪表盘（默认 8010），轮询 run 目录，看进度、轨迹、缩略图、AI 评语 |

跑完一批之后，终端会打印类似下面的汇总：

```
[eval] 完成 12 集，success=7
    9ea4e7cd scene=TropicalIsland success=True ne=2.34m
    ...
[eval] ===== 官方 metric.py 打分 =====
[eval] SR=58%  OSR=75%  NE=6.8m  SPL=52%  n=12
```

指标口径直接对齐仓库内置的官方 `eval/vendor/metric.py`（取自 3DG-VLN）：`SR` 是以 `success_` 前缀的目录比例，`OSR` 是轨迹任一点落在成功半径内的比例，`NE` 是末帧到目标的平均距离，`SPL` 是按专家轨迹长度归一化的路径效率。

## 目录

```
eval/                          评测子系统根（独立于主 Planner）
├── run.py                     # CLI 入口：one / batch / serve 三种模式
├── evalcore/                  # 核心包，与主 Planner 完全隔离
│   ├── config.py              # 评测配置，读 config/eval.yml，命令行可覆盖
│   ├── dataset.py             # 加载 TravelUAV episode（起点、目标、指令、专家轨迹）
│   ├── sim.py                 # AirSim-UE4 适配层：拉起仿真进程、连端口、控 Drone_1
│   ├── planner_runtime.py     # 复用 Planner visual-goal 工作流跑 episode，后台采样位姿
│   ├── runner.py              # 单 episode 回合执行器（薄封装，实际逻辑在 planner_runtime）
│   ├── writer.py              # 磁盘契约写入器：产出 metric.py 能直接吃的目录结构
│   ├── metrics.py             # 调用官方 metric.py 打分，解析 stdout 得 SR/OSR/NE/SPL
│   ├── report.py              # 结果落盘：per_episode.csv、metrics.json、progress.json
│   ├── dashboard.py           # Phase 2 在线仪表盘，纯标准库 http.server，端口 8010
│   └── ai_report.py           # 调大模型生成评测报告里的 AI 评语
├── web/                       # 仪表盘前端（index.html / app.js / style.css / echarts）
├── vendor/metric.py           # 官方打分脚本，3DG-VLN 原汁原味
├── saved/                     # 历史评测记录（按指令名命名的 record.json）
├── output/                    # 评测运行产出（run_<时间戳>/，含 progress.json、metrics.json 等）
├── eval_serve.log             # 服务日志
└── served_run_last.log        # 上次 serve 启动的评测子进程日志
```

## 跑起来

环境是 **vln-ue4**（自带 airsim 0.5.6 + numpy/httpx/PIL），跟主 Planner 的 vln 环境分开，因为两套 AirSim 客户端库撞同一个模块名。密钥跟主 Planner 共用 `VLN_API_KEY`。

```bash
conda activate vln-ue4
export VLN_API_KEY='你的密钥'

# 跑一条
python eval/run.py one --scenes TropicalIsland --limit-episodes 1

# 跑一批（多个场景用逗号分隔）
python eval/run.py batch --scenes TropicalIsland,ModularPark,NewYorkCity

# 只起看板（看已有运行记录，不发新评测）
python eval/run.py serve
# 打开 http://<主机>:8010/
```

常用可选参数：

| 参数                | 说明                                                                              |
| ------------------- | --------------------------------------------------------------------------------- |
| `--config`          | 评测配置路径，默认 `config/eval.yml`                                              |
| `--scenes`          | 逗号分隔场景名，缺省跑数据集全部场景                                              |
| `--uuids`           | 只跑指定 episode（"点哪个跑哪个"）                                                |
| `--limit-episodes`  | 只跑前 N 个（0=不限）                                                             |
| `--gpus`            | 逗号分隔 GPU 索引，如 `0` 或 `0,1`                                                |
| `--planner-profile` | 规划器 profile（`default` 世界模型 / `vlm` 普通 VLM），缺省跟随主服务当前 profile |
| `--dashboard-port`  | 仪表盘端口，默认 8010                                                             |

配置文件 `config/eval.yml` 里的关键字段：

| 字段                             | 默认            | 说明                                                   |
| -------------------------------- | --------------- | ------------------------------------------------------ |
| `maps_path`                      | `TravelUAV_env` | 数据集根，含 `closeloop_envs/`、`carla_town_envs/`     |
| `dataset_path`                   | `UAV-VLN-FOV`   | 数据集根，含 `test/`、`unscene/`、`unobject/`、`meta/` |
| `split`                          | `test`          | 数据集切分：`test` / `unscene` / `unobject`            |
| `output_dir`                     | `eval/output`   | 运行产出目录，相对仓库根                               |
| `dashboard_port`                 | `8010`          | 仪表盘 HTTP 端口                                       |
| `success_radius_m`               | `10.0`          | 判成功的半径（米）                                     |
| `max_steps`                      | `40`            | 每回合最多飞几个 5-航点 chunk                          |
| `planner.profile`                | `default`       | 规划器 profile，与主界面「世界模型 / 普通 VLM」对齐    |
| `planner.disable_sliding_window` | `false`         | 关闭滑窗时工作流走 stopped-segments，便于对照          |
| `ai_report.*`                    | -               | 生成 AI 评语用的模型端点，密钥默认读 `VLN_API_KEY`     |

## 核心设计

**没有独立规划器。** 评测不自己造一套规划逻辑，每个 episode 都交给 `evalcore.planner_runtime.run_episode_real`，在进程内复用 Planner 的 visual-goal 工作流（真检测 + 真 VLM 规划 + 完成判定 + 滑窗续规划）。`sim.py` 负责把 TravelUAV 数据集拉起来、spawn 目标物、teleport 起点；`planner_runtime` 把活着的 AirSim 端口交给 Planner 自己的 `AirSimMissionSession` + `assemble_missions`，装配出完整工作流去跑自然语言指令。

**与主 Planner 完全隔离。** UE4 的任务循环跑在子进程里，是因为它的客户端库不能在主服务进程加载（msgpack 版本冲突），不是因为 UE4 只能做更少的事。eval 走自己的进程、自己的端口、自己的 `vln-ue4` 环境，和主服务的 ProjectAirSim（UE5）不会打架。

**成功率不采信模型自判。** 一个后台线程按约 5Hz 记录无人机真实位姿，写 metric 能吃的帧；评测结束后由 `metric.py` 按真值距离判定成功与否。模型自己说"到了"只会记进 `result.json`，不影响最终打分。

**目录结构对齐官方 metric.py。** 每个 episode 产出 `<out>/<success_?><uuid>/log/000000.json ...`，文件名带 `success_` 前缀表示成功，与官方 `check_batch_termination` 的口径一致，`metric.py` 可以直接吃。

**仪表盘只读磁盘，不参与执行。** `dashboard.py` 是纯标准库 `http.server`，轮询 run 目录上的 `progress.json` / `metrics.json` / per-episode log 并渲染网页。评测进程和看板进程解耦，看板挂了不影响正在跑的评测，反之亦然。

## 注意

- 起评测前，确保 `config/eval.yml` 里的 `maps_path` 指向引擎包目录，且对应场景的启动脚本（`closeloop_envs/<scene>.sh`）存在。
- 单集模式下 `eval_save_path` 只含那一集，`metric.py` 才会只打这一条分。
- 评测把无人机先起飞再悬停，如果本 build 在 `ClockSpeed=1` 下表现不稳定，可检查 `sim.py` 里的 takeoff/hover 逻辑。
- 仪表盘默认绑定 `0.0.0.0`，局域网可访问；要公网访问，前面加反向代理和鉴权。
