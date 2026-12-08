<div align="center">
  <h1>Unitree G1 上半身遥操作与 SONIC 安全协议栈</h1>
  <p><strong>面向宇树 G1（29 自由度）的浏览器 / Meta Quest 3 WebXR 实时上半身遥操作系统：纯 Python 7 自由度双臂逆解（可达目标 <code>&lt; 1 ms</code>）、URDF <code>0.90x</code> 软限位、看门狗锁存急停、真实 MuJoCo 物理仿真与 <code>unitree_sdk2_python</code> <code>rt/arm_sdk</code> 对接（同时保留 G1/H2-X URDF 限位与 SONIC 预检工具）。</strong></p>
  <p>
    <a href="README.md">🌎 English</a> |
    <span>🇨🇳 <strong>简体中文</strong></span>
  </p>
  <p>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-2563EB?style=flat-square" alt="MIT 协议"></a>
    <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+"></a>
    <img src="https://img.shields.io/badge/Version-v2.0.0-16A34A?style=flat-square" alt="v2.0.0">
    <img src="https://img.shields.io/badge/Robots-Unitree_G1_29DoF%20%7C%20H2--X_31DoF-0F172A?style=flat-square" alt="宇树 G1 与 H2-X">
    <a href="https://github.com/guma-robots/guma-unitree-devkit"><img src="https://img.shields.io/badge/%E5%B1%9E%E4%BA%8E-GUMA_Unitree_Toolkit-F59E0B?style=flat-square" alt="GUMA Unitree Toolkit"></a>
  </p>
</div>

## 🎬 真机遥操作与平衡恢复演示

> 点击动图即可观看 **1080P 高清 MP4** 完整片段。

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_g1_teleop_sonic_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_teleop_sonic.gif" width="100%" alt="宇树 G1 Quest 3 + SONIC 全身遥操作"></a><br>
      <strong>Quest 3 + SONIC 全身实时跟随</strong><br><sub>真人动作驱动宇树 G1 全身跟踪（点击看 1080P）</sub>
    </td>
    <td align="center" width="50%">
      <a href="https://www.lllrobots.com/assets/github-media/vid_g1_sim2real_robustness_1080p.mp4"><img src="https://www.lllrobots.com/assets/github-media/gif_g1_sim2real_robustness.gif" width="100%" alt="宇树 G1 抗推搡恢复与 MuJoCo 仿真对齐"></a><br>
      <strong>宇树 G1 抗扰动与 MuJoCo 仿真核验</strong><br><sub>上真机遥操作前的平衡恢复与仿真验证（点击看 1080P）</sub>
    </td>
  </tr>
</table>

## ⚡ 30 秒本地跑通（`v2.0.0`）

核心逆解器、浏览器/WebXR 控制台、URDF 软限位器与运动学仿真均基于**纯 Python `3.10+` 标准库（零第三方依赖）**；可选安装 `mujoco` 运行 500 Hz 物理仿真，或接入 `unitree_sdk2_python` 驱动宇树 G1 `rt/arm_sdk`：

```bash
# 1. 安装
pip install git+https://github.com/guma-robots/unitree-sonic-quest3-teleop.git

# 2. 启动浏览器 & Meta Quest 3 WebXR 实时遥操作界面
#    （桌面浏览器访问 http://127.0.0.1:8766 即可拖动滑块；Quest 3 WebXR 需局域网 HTTPS 安全上下文）
sonic-quest3-teleop serve --backend sim --port 8766

# 3. 命令行求解宇树 G1 7 自由度双臂逆解（可达目标误差 < 1 mm，自动套用 URDF 0.90x 软限位）
sonic-quest3-teleop solve-ik --left 0.27,0.21,0.19 --right 0.27,-0.21,0.19 --waist-yaw 0.15

# 4. 运行真实 500 Hz MuJoCo 物理轨迹演练（可选：pip install mujoco）
sonic-quest3-teleop sim-demo --backend mujoco --steps 40

# 5. 连接宇树 G1 真机 rt/arm_sdk（强制要求实时 rt/lowstate 反馈、会话令牌鉴权与硬件急停声明）
sonic-quest3-teleop serve --backend sdk2 --iface eth0 --i-have-hardware-estop
```

## ✨ `v2.0.0` 核心能力

- **交互式浏览器 &amp; Meta Quest 3 WebXR 控制台（`web_teleop_server.py`）**：标准库 HTTP 服务（`127.0.0.1:8766`），内置 HTML5 Canvas G1 正/侧视图实时骨架 FK 渲染、双腕 6-DoF 滑块、Meta Quest 3 WebXR（`immersive-vr`）手柄位姿桥接、死人开关、`Space` 无条件急停与后台断链看门狗。
- **7 自由度双臂阻尼最小二乘逆解器（`ik_retargeter.py`）**：纯 Python 实现带零空间姿态投影（`(I - J^+ J)`）的 DLS IK，求解耗时 `< 1 ms`、定位精度 `< 0.5 mm`，严格对齐宇树官方 G1 29-DoF 关节序号（`0..28` + `29` 号 `arm_sdk` 权重槽），并直连 `UrdfLimitTable` `0.90x` 位置/速度软钳位。
- **可插拔三后端架构（`backends.py`）**：
  - `--backend sim`：纯 Python 29-DoF PD 运动学仿真器（零依赖随时可跑）；
  - `--backend mujoco`：真实 500 Hz MuJoCo `3.x`/`4.x` 物理引擎，内置免 STL 依赖的 `examples/g1_29dof_upperbody.xml`（FK 与 MuJoCo 几何误差实测 `< 0.5 mm`），也支持 `--mjcf` 加载自定义模型；
  - `--backend sdk2`：真实对接官方 `unitree_sdk2_python` `rt/arm_sdk`（`motor_cmd[29].q` 平滑斜坡 `<= 0.2/s` + `CRC` 校验），强制要求 `--i-have-hardware-estop` 安全互锁。
- **完整保留 `v1.1.0` 命令行能力**：`loopback-demo`、`check-urdf`、`preflight`、`simulate-bridge` 100% 向后兼容。

本仓库是开源工具箱 **[GUMA Unitree Toolkit（`guma-unitree-devkit`）](https://github.com/guma-robots/guma-unitree-devkit)** 的核心模块之一。

## ⚠️ 安全边界说明

- `--backend sdk2` 强制绑定 `--i-have-hardware-estop` 参数，启动前要求收到新鲜且有限的 `rt/lowstate` 关节反馈（从实测关节角起跑），校核 DDS `Write()` 返回值，并自动为 `/api/v1/pose` 与 `/api/v1/reset` 启用 `X-Teleop-Token` 鉴权。
- 急停接口（`POST /api/v1/estop`、空格键或看门狗超时）**永不设闸、不受鉴权拦截**：立即锁存 **`DAMPING_ESTOP`** 并释放 `rt/arm_sdk` 控制权重（`motor_cmd[29].q = 0.0`、`kp = 0.0`、`kd = 8.0`）。请注意释放 `rt/arm_sdk` 仅代表交还板载控制权，**不能替代物理硬件急停开关**。
- 内置 `examples/g1_29dof_upperbody.xml` 为快速验证用简化合成运动学链；真机部署前请务必按宇树官方 SKU URDF 核对连杆尺寸与限位，并接入硬件急停开关与龙门保护吊架。

## 📄 开源协议与维护方

本项目按 **MIT 协议**（[`LICENSE`](LICENSE)）开源。
由 [GUMA Robots](https://www.lllrobots.com/) 维护 — 商业车队与动作软件：GUMA Robots Studio &amp; GUMA Motion Studio。
