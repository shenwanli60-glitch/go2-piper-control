# Go2–PiPER Control

用 MuJoCo 原生渲染窗口或浏览器操纵 Unitree Go2。当前版本实现了四足底盘的分层全身控制，支持站立、对角小跑、侧移、转弯和机身高度调节。PiPER 机械臂尚未接入。

**仅供平地仿真。** 本项目没有真机通信接口，控制参数没有在硬件上验证。

## 在 Ubuntu 桌面运行 MuJoCo 原生窗口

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

1. [robot.py](robot.py) 对速度、偏航角速度和高度指令做变化率限制。步态发生器安排对角腿交替摆动，周期 0.48 s，单腿摆动 0.20 s，名义抬脚高度 4.5 cm。落足点结合机身速度、转向和速度误差计算。
2. [mpc.py](mpc.py) 每 40 ms 重建一次单刚体线性时变模型，预测 10 步。OSQP 联合优化 120 个足端力分量，代价包括机身状态跟踪误差和相对均分承重的力偏差。支撑腿满足 0 ≤ fz ≤ 155 N，|fx|、|fy| ≤ 0.45 fz，摆动腿计划力为零。每次只执行第一步力计划。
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
