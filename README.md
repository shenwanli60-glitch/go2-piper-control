# Go2–PiPER Control

用 MuJoCo 官方 Viewer、自定义 GLFW 窗口或浏览器操纵 Unitree Go2。当前版本实现了四足底盘的分层全身控制，支持站立、对角小跑、侧移、转弯和机身高度调节。PiPER 机械臂尚未接入。

**仅供平地仿真。** 本项目没有真机通信接口，控制参数没有在硬件上验证。

## 用 MuJoCo 官方 Viewer 操纵 Go2

[go2_viewer.py](go2_viewer.py) 用 [mujoco.viewer.launch_passive](https://mujoco.readthedocs.io/en/3.3.7/python.html#passive-viewer) 打开官方界面。Python 控制器负责推进仿真，Viewer 负责显示、视角和交互。无需运行 app.py，也不使用网页端口。测试版本为 MuJoCo 3.3.7。

**本机运行**　已安装仓库依赖时，在图形桌面终端进入项目目录，执行 `python go2_viewer.py`。首次使用时先在独立 Python 环境执行 `python -m pip install -r requirements.txt`。

### 在官方 Viewer 里实时调参

**升级时，服务器和本机都要先执行 `git pull --ff-only`，再重新启动一次。** 本次更新更改了 SSH 数据格式。运行 `run_ssh.sh` 或 `go2_viewer.py` 后，展开右侧的 **Control**，拖动紫色滑条。之后改参数无需重启。自定义 GLFW 窗口和网页控制台没有这组滑条。

![MuJoCo 右侧 Control 面板，截图中是一次实验的调整值](docs/tuning.png)

初次尝试可先点击三维区域，点两次 ↑ 让 Go2 前进，再把 Lift 从 0.045 m 调到 0.060 m，观察摆动脚。按空格减速停车。

| 滑条 | 控制量 | 默认值 | 范围 |
| --- | --- | ---: | ---: |
| MPC steps | 预测步数 N | 10 | 5–30 |
| MPC Qxy | 水平位置误差权重 | 180 | 0–1000 |
| MPC Qtilt | 横滚、俯仰误差权重 | 340 | 0–2000 |
| MPC mu | 摩擦金字塔各水平分量约束系数，地面材质不变 | 0.45 | 0.10–1.00 |
| WBC Kp | 摆动脚位置反馈增益 | 1600 | 0–3000 |
| WBC Kd | 摆动脚速度反馈增益 | 65 | 0–150 |
| Lift (m) | 摆动轨迹名义抬脚高度 | 0.045 | 0.020–0.120 |
| Cycle (s) | 完整对角小跑周期，按 4 ms 取整 | 0.480 | 0.300–1.000 |

- **生效时机**　下一次 MPC 规划时采用新权重、预测步数、摩擦约束和反馈增益。抬脚高度和周期等待四腿均处于计划支撑的阶段再切换。暂停期间调整的参数在恢复后生效。每个步态周期划分为 12 个阶段，MPC 名义步长为 Cycle / 12，预测时域为 N × Cycle / 12，WBC 保持 500 Hz。
- **确认与恢复**　`Pending` 表示尚未全部生效，终端 `[applied]` 显示控制器已采用的值。SSH 模式下该值来自服务器回传。按 Home 或点击 Control 内的 Clear all 恢复默认参数并保留当前姿态和运动指令。按 Backspace 同时重置仿真、指令和参数。本次调节仅对当前会话有效。
- **使用限制**　滑块范围仅供仿真实验。预测步数越多，求解可能越慢。过低的反馈增益、过大的抬脚高度和过长的步态周期等组合可能导致力矩饱和、打滑或跌倒。建议一次改一个参数，出现 FAULT 时按 Backspace。
- **实现**　[tuning.py](tuning.py) 在 Viewer 模型中加入 8 个传动比为零的控制通道，仅用于读写滑条。12 个电机仍由 WBC 控制，默认隐藏在执行器组 5。基础物理模型 XML 保持原样。

### SSH 远程仿真，官方 Viewer 在本机显示

如果 X11 画面卡顿，可让服务器运行 MuJoCo 物理仿真、MPC 和 WBC，本机运行官方 Viewer。使用系统 SSH 传递按键和状态，无需浏览器、X11 转发、端口映射或服务器图形桌面。每次连接启动一份独立仿真，关闭本机窗口即结束这次会话。

1. 先在服务器的仓库目录执行 `git pull --ff-only`，确认服务器的 Python 环境已安装 `requirements.txt`。不用另开进程运行 Viewer。
2. 在本机 Ubuntu 图形桌面打开终端，使用同版本仓库。首次使用时执行下列命令，替换 SSH 目标、密钥和两个服务器绝对路径。如果已配置 SSH 主机别名，可直接使用别名并省略 `-i`。自定义 SSH 端口可加 `-p 端口号`。

```bash
git clone --depth 1 https://github.com/shenwanli60-glitch/go2-piper-control.git ~/go2-viewer
cd ~/go2-viewer
bash run_ssh.sh user@server -i ~/.ssh/id_ed25519 \
  --repo /path/to/go2-piper-control \
  --python /path/to/server/env/bin/python
```

以后在本机项目目录重复最后一条启动命令即可。脚本在本机仓库的 `.viewer-venv` 内安装 MuJoCo 3.3.7 和显示依赖，无需本机安装 OSQP 或 SciPy。需要 Python 3.10–3.12、venv 和可用的桌面 OpenGL 环境。密钥由系统 SSH 读取。

- 服务器每秒最多约 50 帧，每帧 260 字节，约 13 KB/s，未计 SSH 开销。客户端对浮动基位置、姿态和关节状态做短时插值，跳过过期帧。网络往返延迟仍会影响指令响应。
- 速度按键、暂停和复位通过 SSH 返回服务器。服务器超过 0.75 秒没有收到客户端心跳会清零运动指令。断线时关闭本次仿真。
- 本机显示的接触由本机 MuJoCo 根据收到的状态重算。鼠标旋转和缩放在本机生效，拖拽施力、修改界面中的关节值不会传回服务器。需要施加扰动时可以在仿真主机直接运行 `go2_viewer.py`。
- 调整前进速度用 ↑ / ↓，点按后保持当前指令，空格停车。完整按键见下表。

### 通过 X11 转发服务器窗口

在本机 Ubuntu 图形桌面新开终端，用 `ssh -X user@server` 登录可信服务器，用户名和主机名替换为自己的。已有私钥、主机别名或端口选项可以沿用。请在这个新会话中进入项目目录并激活原来的 Python 环境，然后执行以下命令。

```bash
echo "$DISPLAY"
git pull --ff-only
MUJOCO_GL=glfw python go2_viewer.py
```

- 远程 DISPLAY 通常类似 `localhost:10.0`。若为空，请先检查本机是否有图形显示、服务器是否允许 X11 转发，以及服务器上 `command -v xauth` 是否有输出。不要手动把 DISPLAY 设为 :0。
- Viewer 需要可用的 OpenGL 上下文。若 GLX 初始化失败，可在同一 SSH 会话尝试 `LIBGL_ALWAYS_SOFTWARE=1 MUJOCO_GL=glfw python go2_viewer.py`。若环境不支持 X11 或 GLX，可在有图形桌面的主机运行。远程画面刷新速度受网络和渲染性能影响。
- 仿真开始后点击三维区域，点按方向键增减目标速度。**松键后保持指令，按空格停车。** 例如按三次 ↑，目标前向速度为 0.30 m/s。再按两次逗号，目标偏航角速度为 0.50 rad/s。机身上方显示仿真时间和 X、Y、W、Z 指令值。
- 官方被动模式的运行循环由 Python 管理。用 Enter 暂停或继续，Backspace 同时复位仿真和控制器。关闭窗口退出。

| 官方 Viewer 按键 | 效果 |
| --- | --- |
| ↑ / ↓ | 增减前向速度，每次 0.10 m/s，可倒退 |
| ← / → | 向左 / 右调整侧向速度，每次 0.10 m/s |
| 英文逗号 / 句号 | 向左 / 右调整偏航角速度，每次 0.25 rad/s |
| Page Up / Page Down | 升高 / 降低目标机身高度，每次 5 mm |
| 空格 / Enter / Backspace | 停车 / 暂停或恢复 / 复位 |

### SSH 下看到 Go2 但窗口疑似卡住

在同一个已激活环境的 SSH 终端按 Ctrl+C 停掉旧程序，依次执行以下命令。

```bash
python desktop.py --check
MUJOCO_GL=glfw python -u go2_viewer.py --lite --diagnose
```

第一条不打开窗口，验证站立、前进和制动。第二条仍用官方 Viewer，默认收起左侧栏、保留右侧调参栏、关闭灯光投影并将 Python 向 Viewer 同步状态的频率限制为每秒最多 12 次。它不改变 MPC 或 WBC 的仿真步长。窗口可能继续按独立的刷新频率绘图，远程显示速度仍取决于 X11 连接。

初始站立时机身几乎不动，观察 Go2 上方的仿真时间。用鼠标点击三维视图，按一次 ↑，约一秒后按空格。诊断模式每两秒打印一次状态，按键另有回显。

| 现象 | 如何判断 |
| --- | --- |
| 窗口时间前进，按 ↑ 后出现 `[key] code=265` | 主循环已收到前进指令，空格对应 32 |
| 终端 `sim` 增长而窗口时间不变 | 优先检查图形刷新和 X11 链路，可先缩小窗口 |
| `sim` 增长，按方向键后 `keys` 仍不变 | 确认焦点在三维视图，检查本地窗口管理器是否拦截按键 |
| 显示 PAUSED 或 FAULT | 分别用 Enter 继续或 Backspace 复位 |
| 长时间没有新输出 | 诊断模式在连续约 15 秒无进度时尝试打印 Python 调用栈，保留终端末尾信息用于定位 |

`rate` 为仿真时间与实际时间之比，`sync` 表示每秒完成的同步次数，`max_wait` 为报告周期内最长一次场景加锁、更新与同步的总耗时。同步次数无法直接反映本机看到的画面帧率。

## 在 Ubuntu 桌面运行自定义 GLFW 窗口

[desktop.py](desktop.py) 直接使用当前 Python 环境里的 MuJoCo 和 GLFW，不需要浏览器、ROS 或单独启动 simulate。请从图形桌面的终端运行。如果已克隆仓库，在项目目录中执行 `git pull --ff-only`，跳过前两行。

```bash
git clone https://github.com/shenwanli60-glitch/go2-piper-control.git
cd go2-piper-control
python3 -c "import mujoco; print(mujoco.__version__, mujoco.__file__)"
python3 -m pip install -r requirements-desktop.txt
python3 desktop.py --check
python3 desktop.py
```

- 如果使用 Conda，请先激活装有 MuJoCo 的环境。`requirements-desktop.txt` 只列出辅助依赖，没有固定或重装 MuJoCo。若这些依赖已经满足，可以跳过安装。
- 如果无法导入 `mujoco`，请先确认选对 Python 环境。只有桌面可执行程序时，可在仓库中创建独立环境，执行下方网页版安装步骤，并把最后一行换成 `python desktop.py`。
- `--check` 在无窗口模式下依次执行站立、前进和停车。已在 MuJoCo 3.3.7、3.4.0、3.6.0、4.2.0 上运行此测试。图形窗口与键盘输入在 Linux 上使用 3.3.7 测试。
- 直接打开 `model/go2.xml` 只能加载物理模型。脚本会在内存中组装显示网格，并逐步计算关节力矩。
- 若出现 GLFW 显示错误，请从本机图形桌面启动，检查 OpenGL 驱动。若为其他项目设置过无窗口渲染，可尝试 `MUJOCO_GL=glfw python3 desktop.py`。

| 原生窗口操作 | 功能 |
| --- | --- |
| W / S、A / D、Q / E | 前后、左右、左转右转，可组合，松开减速 |
| ↑ / ↓、← / → | 升高或降低机身、减小或增大目标速度 |
| 空格、P、R | 停止运动、暂停或继续、复位 |
| 左键拖动、滚轮 | 旋转视角、缩放 |
| H、Esc | 隐藏或显示读数、退出窗口 |

## 在 Ubuntu 上运行网页控制台

使用 Python 3.12 测试。需要支持 WebGL 2 的浏览器。模型和界面资源随仓库提供，运行时无需联网。

```bash
git clone https://github.com/shenwanli60-glitch/go2-piper-control.git
cd go2-piper-control
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python app.py
```

页面会自动打开。也可以手动访问 [http://127.0.0.1:8765](http://127.0.0.1:8765)。服务只监听本机，同一时间允许一个控制页面。按 Ctrl+C 退出服务。

如果仿真运行在远程 Linux 服务器上，在服务器执行 `python app.py --no-browser`，在本机另开终端运行 `ssh -N -L 8765:127.0.0.1:8765 user@server` 并替换用户名和主机名。然后在本机浏览器打开上述地址。端口被占用时，可以用 `--port 8766` 并同步修改转发端口和访问地址。

## 网页操作

先按住 W，等机器狗开始小跑，再按住 Q 走一段左弧线。松开两个键，观察最后一次摆腿结束后四只脚重新承重。

| 操作 | 效果 |
| --- | --- |
| W / S | 沿机身前进 / 后退 |
| A / D | 向左 / 向右侧移 |
| Q / E | 向左 / 向右转向 |
| 空格、Esc 或停止移动 | 清空运动指令，减速站稳 |
| 暂停 / 继续 | 冻结 / 恢复物理仿真 |
| 复位 | 回到初始站姿并清空轨迹 |
| 拖动三维视图 / 滚轮 | 旋转视角 / 缩放 |

- 也可以按住界面方向按钮，支持多点触控和组合键。松开、窗口失焦或超过 0.35 秒未收到新指令时，平移与转向目标归零。减速和完成当前摆腿需要时间。
- 滑块控制目标平移速度、转向角速度和机身高度。平移上限 0.45 m/s，侧移上限 0.28 m/s，转向上限 1 rad/s，高度范围 0.285–0.350 m。
- 绿色轨迹表示机身实际走过的路线。切换到俯视可看橙色虚线，表示最近一次 MPC 预测的未来 0.4 秒机身水平轨迹。
- 脚下绿圈表示仿真接触法向力超过 3 N。FL、FR、RL、RR 依次为左前、右前、左后、右后。悬停在法向力读数上可查看 MPC 计划垂向力。切换到「关节力矩」可看 12 路电机指令。
- 底部求解时间来自 OSQP，实时率为仿真时间与墙钟时间之比。控制频率按仿真时间计算，实际运行速度与机器性能有关。

## 从操纵指令到关节力矩

1. [robot.py](robot.py) 对速度、偏航角速度和高度指令做变化率限制。步态发生器安排对角腿交替摆动，默认周期 0.48 s，单腿摆动 0.20 s，名义抬脚高度 4.5 cm。落足点结合机身速度、转向和速度误差计算。
2. [mpc.py](mpc.py) 默认每 40 ms 重建一次单刚体线性时变模型，预测 10 步。OSQP 联合优化 120 个足端力分量，代价包括机身状态跟踪误差和相对均分承重的力偏差。支撑腿满足 0 ≤ fz ≤ 155 N，|fx|、|fy| ≤ 0.45 fz，摆动腿计划力为零。每次只执行第一步力计划。
3. [robot.py](robot.py) 中的 `Robot.wbc` 每 2 ms 用完整浮动基动力学的 6 个无驱动方程和 12 个足端加速度任务求广义加速度，再通过逆动力学计算并限幅 12 个关节力矩。MuJoCo 计算实际接触力并推进状态。
4. [app.py](app.py) 通过本机 WebSocket 接收指令并发送状态。[ui](ui) 根据 MuJoCo 刚体位姿绘图。页面不直接改变仿真位姿。

**模型边界**　MPC 采用小姿态误差、近似惯量和给定接触时序。完整多刚体动力学用于下层 WBC 和仿真。力矩在逆动力学之后限幅，饱和时无法保证实现全部任务。控制器读取仿真真值，尚未实现状态估计、复杂地形感知或自适应接触规划。异常时请检查状态并复位。

## 验证与复现

```bash
python -m unittest -v
python stress.py 0
python stress.py
```

单元和闭环测试覆盖指令限幅、通信超时、速度跟踪、制动、机身高度、复位和偏航跨越 ±π。压力测试可指定 0–8 中的一组，省略编号则运行全部九组。每组 60 秒仿真，前六组固定速度并改变高度，后三组按固定随机种子切换指令。压力测试直接向控制器输入，部分指令超出网页滑块范围。

## 模型与许可

原创控制器、界面、工具和测试采用 [Apache-2.0](LICENSE)。Go2 模型与几何资源保留 [Unitree Robotics 的 BSD-3-Clause 许可](model/LICENSE)。

模型来自 [MuJoCo Menagerie 的 unitree_go2](https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_go2)。本项目将碰撞和惯性模型与显示网格分离，加入平地，调整仿真步长、关节阻尼、摩擦损耗和足地接触参数，并简化显示网格。运行仿真无需重新生成资源。

如需重新打包，准备上游的 unitree_go2 目录及其 assets，在项目根目录执行以下命令。脚本会覆盖 model/go2.xml 和 model/visual.b64。

```bash
python -m pip install trimesh==5.2.5 fast-simplification==0.2.0
python tools/pack_model.py /path/to/mujoco_menagerie/unitree_go2
```
