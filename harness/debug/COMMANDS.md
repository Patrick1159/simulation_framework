# SCOT 定性 debug 启动器: 命令清单

在 omen 本机屏幕(或在它上面的远程桌面)前操作。一条命令起 Gazebo 窗口 + RViz 窗口 + 完整闭环(感知前端、SCOT 跟踪、T-MPC)。这是定性辅助工具, 不替代纯数值实验: 这里的 run 写在 `/data/scot_debug/runs`, 不进 pilot 结果目录, 不要把它们的数字和正式结果混用。

文件都在 `~/SCOT/debug/`(由 git snapshot 导出, 见 `SNAPSHOT.txt`)。所有参数的默认值和取值范围在 `debug.conf` 里, 每个 key 一行中文注释。

## 0. 2026-11-25 新增: 分割在前 vs 当前主线, 直接对比着看

`PIPELINE` 选整套管线, 树和参数和 11-25 闭环轮次完全一样(sfa = 分割在前 1-of-1, p1 = U-depth + 深度上限修复):

```bash
cd ~/SCOT/debug
./scot_debug.sh                                            # 默认 = 分割在前 (PIPELINE=segfirst), P1 seed 1011
./scot_debug.sh --pipeline segfirst --variant P4 --seed 1011    # 分割在前, M1 走廊 4 人双向人流 (提升最大的场景)
./scot_debug.sh --pipeline p1       --variant P4 --seed 1011    # 同一场景, 当前主线, 对照着看
./scot_debug.sh --pipeline segfirst --variant P3 --seed 1013    # 分割在前两轮都输的场景 (行人 1 m 内没检测)
./scot_debug.sh --pipeline segfirst --confirm-m 3 --confirm-n 5 # 第二阶段 3-of-5 确认 (sfb)
./scot_debug.sh --pipeline custom                               # 旧行为: 用 debug.conf 最下面的树 (11-24 标定版)
```

RViz 里看什么: 紫色方块 = 前端给出的 3-D 检测框(分割在前时就是分割块的框), 橙色圆 = 送进规划器的跟踪; 同一个人身上出现两个橙色圆 = 重复轨迹(分割在前的已知代价)。`bbox_rgb_visualization` 面板是 U-depth 的调试图, 分割在前时是空的; 分割在前看新的 `segfirst viz` 面板(见下一节)。

不重跑, 直接回放闭环轮次里的原始 run 的 bag(命令 `bag-replay`, 没有 GPU 占用, 只有 RViz; 机器人相机画面看 `/data/scot_pilot/videos/<run-id>/robot.mp4`; 想把同样的 run 重新跑一遍见"复现批量跑里的某一次"):

```bash
./scot_debug.sh bag-replay sfar2-P4s1011-20261125    # 分割在前, 第 2 轮
./scot_debug.sh bag-replay p1r2-P4s1011-20261125     # 当前主线, 第 2 轮
./scot_debug.sh bag-replay p1r2-P1s1012-20261125     # 当前主线第 2 轮覆盖率掉到 0.40 的那次
./scot_debug.sh bag-replay sfa-P3s1013-20261125      # 分割在前在 P3 s1013 输的那次
```

run id 规则: `sfa-` / `sfb-` = 分割在前第 1 轮 (1-of-1 / 3-of-5), `sfar2-` = 分割在前第 2 轮, `p1-` / `p1r2-` = 当前主线第 1 / 2 轮, 后面跟 `<变体>s<seed>-20261125`, 例如 `p1-P4s1011-20261125`。

注意: 有别人的 Arena 容器在跑时不要开(启动时会警告); debug run 不进正式结果, 只用来看。

## 更困难的场景 (study_v1, 2026-11-25)

`SCENE_MODE=study` 直接用预先生成好的 study_v1 场景集(23 个 cell, 163 个场景), 用 `--cell` + `--seed` 选(同 pilot 的 `--variant` + `--seed`)。`./scot_debug.sh list` 末尾的 study cells 表列出每个 cell 的交互类型、地图、人数和可用的 seed。场景里的旧占位皮肤 arena_actor1/2 在暂存副本里被换成当前在用的 hc 皮肤(`STUDY_SKINS=hc`, 默认; 改成 `stock` 则原样用 Arena 自带旧皮肤), 场景集本身不改。这些场景都比 P1 难, 时长 30 s 左右; 先用 `--dry-run` 看一眼解析结果。

```bash
cd ~/SCOT/debug
./scot_debug.sh list                                                                    # 末尾是 study cells 表
./scot_debug.sh --scene-mode study --cell M1_I6_high_S1  --seed 5 --pipeline segfirst   # M1 走廊, 5 人密集双向人流
./scot_debug.sh --scene-mode study --cell M2_I6_high_S1  --seed 4 --pipeline segfirst   # M2 货架大厅, 3 人双向人流 (货架挡视线)
./scot_debug.sh --scene-mode study --cell M2_I4_low_S1   --seed 1 --pipeline segfirst   # M2 遮挡: 行人被柜子挡住后重新出现
./scot_debug.sh --scene-mode study --cell M4_I9short_low_S1 --seed 1 --pipeline segfirst # M4 T 形路口, 拐角处突然出现 (遮挡最短档)
./scot_debug.sh --scene-mode study --cell M2_I10cart_low_S1 --seed 2 --pipeline segfirst # M2 低矮非人移动物 (推车迎面)
./scot_debug.sh --scene-mode study --cell M3_I1_low_S1   --seed 1 --pipeline segfirst   # M3 办公室, 1 人
./scot_debug.sh --scene-mode study --cell M1_I6_high_S1  --seed 5 --pipeline p1          # 对照: 同一个密集人流场景, 当前主线 p1
```

怎么读新的 `segfirst viz` 面板(RViz 右侧, 话题 `/v11/segfirst_node/viz`, 每 2 帧刷新一次): 每个半透明色块是本帧参与投票的一个分割块(同一个 id 颜色固定), 标签是轨迹 id; 实线轮廓 = 已确认轨迹, 细虚线加 `id?` = 暂定轨迹(还不发布), 粗轮廓加 `id M` = 已被粗跟踪器锁定为动态; 灰块 `mrg` = 里面的点属于多条轨迹(合并, 无人认领); 小圆点 = 该轨迹的跟踪点, 小叉 = 本帧丢掉的点(KLT / 前后向检验 / 无深度); 被过滤的背景块和被外层块吞掉的嵌套块不画; 顶栏依次是时间戳、原始分割块数、保留块数、轨迹数(已确认 c / 暂定 t)、锁定数、点数、worker 耗时。关掉用 `--seg-viz false`。

## 1. 启动一次 run

```bash
cd ~/SCOT/debug
./scot_debug.sh                    # 默认: 分割在前 (PIPELINE=segfirst), P1 seed 1011, v11velgeo
./scot_debug.sh --dry-run          # 只打印解析后的参数和将要执行的命令, 什么都不启动
```

启动时打印一个参数块(run id, 场景, run 目录, 怎么停)。约 30-60 秒后 Gazebo 窗口(右侧)和 RViz 窗口(左侧)出现; 终端会一直等到这次 run 结束, 然后打印 headline 指标。Ctrl-C 只是让脚本退出, run 继续在 tmux 里跑, 用 `stop` 停。

run 在哪里结束: 和实验 harness 一样, 机器人到达目标并停留 1 s 后结束, 或到 `DURATION` 结束; 容器退出时两个窗口一起关闭。想多看一会儿(比如机器人被卡住时)就把时长调大: `--duration 90`。

## 2. 常用参数修改

任何 `debug.conf` 的 key 都能在命令行覆盖: `--key value`, key 取小写、下划线改连字符(`BACKBONE` 对应 `--backbone`, `GZ_GUI` 对应 `--gz-gui`)。想永久改就直接编辑 `debug.conf`。

```bash
# 换变体 / seed (pilot 场景; seed 见 ./scot_debug.sh list)
./scot_debug.sh --variant P2 --seed 1012           # P2 = 同 P1 但所有人同一皮肤
./scot_debug.sh --variant P4 --seed 1011           # M1 走廊 4 人双向人流
./scot_debug.sh --variant P3 --seed 1013           # 遮挡后再出现

# 改人数: 现场生成场景 (SCENE_MODE=gen); 1 人=单人, 2 人=交叉, >=3 人=双向人流
./scot_debug.sh --scene-mode gen --peds 6 --seed 1011
./scot_debug.sh --scene-mode gen --peds 4 --gen-map M1 --skin-mode identical
./scot_debug.sh --scene-mode gen --peds 0 --gen-interaction I4 --gen-map M2      # 不指定人数, 指定交互类型

# 改前端
./scot_debug.sh --frontend v11velgeo               # 纯几何 (外观相似度关)
./scot_debug.sh --frontend gt                      # 真值 oracle
./scot_debug.sh --backbone dinov3_vits16           # clip_vitb32 | dinov2_vits14 | dinov3_vits16 | resnet50
./scot_debug.sh --velmeas false                    # 关闭跟踪点速度量测

# 时长, 多轮, 视频, 只开一个窗口
./scot_debug.sh --duration 90                      # 仿真时长 90 s (auto = 场景自带 29.95 s)
./scot_debug.sh --repeats 3 --seed 1011            # 连续跑 seed 1011, 1012, 1013 (pilot 模式要求这些 seed 存在)
./scot_debug.sh --videos false                     # 默认录 overview / robot mp4 (VIDEOS=true), 在 /data/scot_debug/videos/<run-id>/; 不想录就关
./scot_debug.sh --gz-gui false                     # 只开 RViz
./scot_debug.sh --rviz false                       # 只开 Gazebo 窗口
```

`gen` 模式下人数不是生成器的直接参数: 生成器按"同时进入视野的人数"取带宽, `--peds N` 把带宽设成 [N, N+2], 实际人数不等于 N 时换一个随机流重试(最多 `GEN_RETRIES` 次)。生成后会打印实际人数、每人皮肤和 `pilot_validity` 的判定; 判定无效时 run 照样启动, 只是警告, 结果要谨慎解读。生成的场景在 `/data/scot_debug/runs/<run-id>-gen/scene.yaml`。

## 3. 看场景列表和最近的 run

```bash
./scot_debug.sh list
```

列出 pilot 场景(变体, seed, 人数, 地图, 皮肤模式, 是否有效)和最近 8 个 debug run 的 headline 指标。

## 4. 回放一个已经跑完的 run 的 bag (RViz + rosbag, 命令 `bag-replay`)

```bash
./scot_debug.sh bag-replay cal-P1s1011-v11velgeo-20261124            # 校准 run (在 /data/scot_pilot/runs, 只读)
./scot_debug.sh bag-replay dbg-P1s1011-v11vel-20261124-232435        # 自己的 debug run
./scot_debug.sh bag-replay cal-P1s1011-v11velgeo-20261124 --rate 0.5 --start 10   # 半速, 从第 10 s 开始 (bag 内时间)
```

回放跑在 tmux 窗口 `replay-...` 里, 前台是 `rosbag play`: 在那个窗口里按 `space` 暂停/继续, 暂停时按 `s` 单步。进窗口: 在计算机上运行 `tmux attach -t scot`, 然后 `Ctrl-b w` 选窗口。

回放没有 Gazebo, 而且 bag 里没有 RGB 图像和点云(harness 不录), 所以回放里 RGB 面板和深度点云是空的; 跟踪(id、速度箭头、1 s 预测)、GT 行人、机器人、3-D 检测框、参考路径、静态通道 costmap 都在。录视频的 run 想看相机画面: 看 `/data/scot_pilot/videos/<run-id>/robot.mp4`。

11 次 robot_moving 碰撞(calib_runs.md 的 11 是碰撞事件数, 分布在 8 个 run), 回放这些最有信息量:

| run | robot_moving 碰撞数 |
|---|---|
| `cal-P1s1011-v11velgeo-20261124` | 2 |
| `cal-P1s1012-v11velgeo-20261124` | 1 |
| `cal-P1s1014-v11velgeo-20261124` | 1 |
| `cal-P2s1011-v11velgeo-20261124` | 2 |
| `cal-P2s1012-v11velgeo-20261124` | 1 |
| `cal-P2s1014-v11velgeo-20261124` | 1 |
| `cal-P4s1012-v11velgeo-20261124` | 2 |
| `cal-P5s1012-v11velgeo-20261124` | 1 |

```bash
./scot_debug.sh bag-replay cal-P1s1011-v11velgeo-20261124
./scot_debug.sh bag-replay cal-P4s1012-v11velgeo-20261124
```

## 复现批量跑里的某一次

`replay <批量 run>` 把批量跑(pilot / 闭环轮次, `/data/scot_pilot/runs/<run id>`)里的某一次原样再跑一遍, 带 Gazebo 窗口、RViz 和视频。输入只来自那个 run 目录自己记下的东西: 用它自己的 `scene.yaml`(行人、皮肤、seed、机器人起点都不变), 从它的 `cmd.sh` 里解析出完整的 `arena_scot_run.sh` 参数(世界和光照、start mode、vref、参考路径、前端和管线、全部 `--v11-arg`), 并用它记录的树和 overlay 路径。和原命令相比只多一个 `--videos`(批量跑默认不录, debug 默认录, `--videos false` 关掉), 加上 `--scene` 指向这次 run 的暂存副本; `--dry-run` 会把参数 diff 打出来。

启动前核对代码: run 目录记录的 SF、DOA、v1.1 DOA 的 git 版本和两个 overlay 的 BUILT_FROM 戳, 和现在要挂载的树逐项比较。有差别就打印两边并拒绝; 加 `--checkout` 则在 `~/SCOT/replay_trees/` 下为记录的版本建 detached `git worktree`(已有就复用)并挂载它(宿主路径换成 worktree, 容器里的路径不变)。overlay 的 C++ 二进制如果和记录的构建不一致, 会警告需要重新编译, 不会自动编。批量跑当时没提交的改动(untracked 文件, 例如 `v2_doa/`)不在任何 git 版本里, worktree 里没有, 也会警告。replay 起跑前先拿 GPU 锁 `~/SCOT/runs/.gazebo_1up.lock`(别人的批量跑占着就等, 不会去打断; `--gpu-lock ""` 不加锁)。结果在新 run 目录 `/data/scot_debug/runs/dbg-replay-<原 run id>-<时间>/`, 里面有自己的 `cmd.txt`、`run.log` 和 `replay_of.txt`(指向原 run 目录), tmux 窗口同名。批量跑多半用了 `--no-process`, 所以这里没有 `planning_metrics.json`, 数字看原 run。

```bash
cd ~/SCOT/debug
./scot_debug.sh list-runs sfspeed                        # 列出批量 run: 场景、seed、前端, 复现输入是否齐全
./scot_debug.sh replay sfspeed3b-P1s1011-20261125 --dry-run   # 先看参数 diff 和树核对结果, 什么都不启动
./scot_debug.sh replay sfspeed3b-P1s1011-20261125        # 原样复现 (窗口 + RViz + 视频)
./scot_debug.sh replay sfdiag-M1_I6_high_S1s5-20261125b --checkout   # 当时的 v1.1 树已经变了: 用 worktree 复现记录的版本
```

## 5. 停止

```bash
./scot_debug.sh stop                       # 停最新的 dbg-* / replay-* 容器 (dbg-replay-* 也算 dbg-*)并关它的 tmux 窗口
./scot_debug.sh stop dbg-P1s1011-v11vel-20261124-232435
```

只会动 `dbg-*` 和 `replay-*`, 不碰别人的容器和窗口。

## 6. 输出在哪里, 怎么读指标

```bash
ls /data/scot_debug/runs/<run-id>/                          # cmd.txt (完整命令 + git 状态), run.log, render.txt, data/, debug/ (rviz.log, gzclient.log, viz.log)
ls /data/scot_debug/runs/<run-id>/data/*/scot_v2/run_*/     # raw.bag, planning_metrics.json, tracking_metrics.json, scene.yaml, v11_config.txt, ...
python3 ~/SCOT/v_ws/harness/arena/show_metrics.py /data/scot_debug/runs/<run-id>/data/*/scot_v2/run_*   # 完整指标
python3 -c "import json,glob,sys;m=json.load(open(glob.glob('/data/scot_debug/runs/<run-id>/data/*/scot_v2/run_*/planning_metrics.json')[0]));print({k:m.get(k) for k in ('valid','path_length_m','goal_success','min_clearance_ped_m','collision_events_ped','rematch_msgs','planner_obstacle_msgs')})"
```

`scot_debug.sh` 在 run 结束时自动打印同样的 headline(`valid`, `path_length_m`, `goal_success`, `min_clearance_ped_m`, `collision_events_ped`, `rematch_msgs`, `planner_obstacle_msgs`, MOT)。判断一次 run 有没有真跑起来看这几个数, 不看 `EXIT=0`: `path_length_m` 应远大于 0.5, `rematch_msgs` 和 `planner_obstacle_msgs` 应大于 0。视频(`--videos true`)在 `/data/scot_debug/videos/<run-id>/{overview,robot}.mp4`。

RViz 里的东西: 橙色圆 = SCOT 跟踪(`T<id> v=速度`, `M` = mover, `coast` = 滑行, 灰色 = 判定静止), 红色箭头 = 跟踪速度(长度 = 速度 × 1 s), 浅橙色幽灵圆 = 1 s 匀速预测; 青色圆 `GT<id>` + 蓝箭头 = 真值行人; 绿色圆 = 机器人, 青色扇形 = 相机视野, 头顶文字 = 速度和到最近 GT 行人的圆心距离(小于 0.55 m 变红写 CONTACT, 近似碰撞); 紫色方块 = v1.1 的 3-D 检测框; 蓝线 = T-MPC 参考路径; `T-MPC planned trajectory` / `obstacle predictions` = 规划器自己的输出; 灰/彩色栅格 = 静态地图和静态通道 costmap。话题清单见 `topics.md`。

## 7. 清理

```bash
tmux list-windows -t scot                  # 看有哪些窗口
tmux kill-window -t scot:<run-id>          # 只关你自己的; 正常结束的 run 默认已自动关掉 (KEEP_WINDOW=false)
du -sh /data/scot_debug/runs /data/scot_debug/tmp /data/scot_debug/videos
rm -rf /data/scot_debug/runs/<run-id> /data/scot_debug/runs/<run-id>-gen    # 不要的 debug run (只删 /data/scot_debug 下你自己的)
rm -rf /data/scot_debug/runs/_stage/<run-id>                               # 异常中断遗留的暂存目录
```

## 8. 排错

- 没有窗口出现: omen 屏幕上必须有人登录(gdm 会话)。`ls /tmp/.X11-unix` 应有 `X1`; `XAUTHORITY=/run/user/1000/gdm/Xauthority DISPLAY=:1 xdpyinfo | head -3` 能通才行。用远程桌面时先在桌面里 `echo $DISPLAY`, 然后 `--display-host <那个值>`。脚本在 X 不可用时会直接报错或回落到 CPU 渲染(`render.txt` 写明), 回落后没有窗口, 之后可用 `replay` 看。
- 窗口开了但 RViz 空白或报错: `cat /data/scot_debug/runs/<run-id>/debug/rviz.log`(run 结束后)或 `cat /data/scot_debug/runs/_stage/<run-id>/rviz.log`(run 进行中); Gazebo 窗口: 同目录 `gzclient.log`。
- GPU 忙: 启动时会警告有别的容器在跑(`docker ps`)。别人的 `cal-*` / `pilot-*` / `masktrack-*` 容器在跑时不要同时开, 会拖慢它们的 RTF 并污染它们的数字; `nvidia-smi` 看显存。
- `run dir exists`: run id 带时间戳到秒, 同一秒重复启动才会撞; 等一秒再来, 或 `rm -rf` 那个空目录。
- `/` 满了: 输出必须在 `/data`; `RUNS_DIR` 不在 `/data` 下脚本会拒绝启动。
- pilot 场景找不到: `./scot_debug.sh list` 看该变体有哪些 seed(只有 manifest 里的 seed, 校准 1011-1020, pilot 1001-1010 里通过有效性筛选的)。
- 想停止一个卡住的 run: `./scot_debug.sh stop <run-id>`; 不要用 `docker rm -f` 之外的办法去杀别的容器。
- 更新代码: 在笔记本编辑 `code/simulation_framework/harness/debug/`, 运行 `bash ~/SCOT_re/docker/scot_snap.sh --no-checkout -m "..."`, 再在 omen 上 `git -C ~/SCOT/simulation_framework archive <sf-sha> harness/debug | tar -x -C ~/SCOT/debug --strip-components=2`。不要 checkout omen 上的任何树。
