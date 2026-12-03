# SCOT 定性 debug 启动器: 命令清单

一条命令起完整闭环(Gazebo、感知前端、SCOT 跟踪、T-MPC), 可选 Gazebo 窗口、RViz 窗口和视频。这是定性辅助工具, 不替代批量实验: debug run 写在 `RUNS_DIR` 下以 `dbg-` 开头的目录, 不要拿它的数字当结果。

主机路径(`SF`、`OVERLAY`、`OVERLAY_V11`、`SCRIPTS`、`RUNS_DIR`、`VIDEOS_ROOT`、`IMG`、`RENDER`、`GPU_DISPLAY`、`TMUX_SESSION`)全部来自 `harness/scot.env`(或 `$SCOT_ENV`), 这个文件必须存在, 启动器不再有任何机器相关的默认路径。其余参数的默认值和取值范围在 `debug.conf` 里, 每个 key 一行注释。

## 前端

`--frontend` 取论文用的几个前端, 参数和批量跑一致(SCOT 的固定 V11 参数只在 `harness/arena/arena_scot_run.sh` 的 `V11_DEFAULT_ARGS` 一处):

```bash
./scot_debug.sh --frontend v11velrm          # SCOT (默认): 带批量跑的 V11 参数 (segfirst, confirm 1-of-1, dinov2_vits14 ...)
./scot_debug.sh --frontend gt                # 真值 (camera-limited oracle)
./scot_debug.sh --frontend dodt              # DODT
./scot_debug.sh --frontend dodtl             # DODT-L
./scot_debug.sh --frontend fapp              # FAPP
./scot_debug.sh --frontend v11velgeo         # SCOT 的纯几何变体
```

其他固定值: `--export-level det`, `--start-mode progress`(`time` 模式已退役)。额外的 `arena_scot_run.sh` 参数用 `EXTRA_ARGS`。

## 启动与查看

```bash
cd harness/debug
./scot_debug.sh --dry-run                       # 只打印解析后的参数和命令, 什么都不启动
./scot_debug.sh --frontend gt --seed 1001       # 起一次 run (场景 = pilot_v1 的 P1 seed 1001)
./scot_debug.sh list                            # pilot 场景、study cells 和最近的 debug run
./scot_debug.sh stop [run-id]                   # 停 run, 默认停最新的 dbg-* / replay-*
```

任何 `debug.conf` 的 key 都能在命令行覆盖: `--key value`, key 取小写、下划线改连字符(`GZ_GUI` 对应 `--gz-gui`)。窗口(Gazebo 客户端和 RViz)只在 `RENDER=gpu` 且 `DISPLAY_HOST` 上有人登录时出现; 无显示的机器用 `--gz-gui false --rviz false`(或 `--render cpu`)。

run 在 tmux 窗口里跑(session = `TMUX_SESSION`, 窗口名 = run id, 结束后窗口保留), `cmd.txt` 和 `run.log` 在 `RUNS_DIR/<run-id>/`。run 结束时脚本打印 headline 指标(`valid`、`path_length_m`、`goal_success`、`min_clearance_ped_m` 等); 判断一次 run 是否有效看这些指标, 不看 EXIT=0。

场景模式: `pilot`(默认, `scenes/pilot_v1` 的 `--variant` + `--seed`)、`study`(`scenes/study_v1` 的 `--cell` + `--seed`)、`gen`(现场生成)。这三种场景集还没有处理完, 当前批量实验用的是 `scenes/fb`; 启动器还没有 fb 模式。

## 回放

```bash
./scot_debug.sh bag-replay <run-id|run dir> [--rate 0.5] [--start 10]   # 在 RViz 里回放一个 run 的 bag (没有 Gazebo)
./scot_debug.sh list-runs [pattern] [--limit N]                          # BATCH_RUNS 下的 run, 是否有完整的 replay 输入
./scot_debug.sh replay <批量 run id|run dir> [--checkout]                 # 按记录的 cmd.sh 原样再跑一次, 带窗口和视频
```

`replay` 会先核对 run 目录记录的代码树和 overlay 版本; 有差别时拒绝, `--checkout` 用 git worktree 还原记录的版本。

## 文件

`scot_debug.sh`(入口)、`debug.conf`(参数)、`dbg_inside.sh`(容器内起窗口)、`scot_debug_viz.py` 和 `scot_debug.rviz`(RViz 标记)、`scot_debug_gen.py`(gen 模式的场景生成)、`scot_debug_replay.py`(replay 和 list-runs)、`topics.md`(话题表)。
