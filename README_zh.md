> ⭐ **本仓库为全栈总仓 [GUMA Unitree Toolkit（`guma-unitree-devkit`）](https://github.com/guma-robots/guma-unitree-devkit) 的核心支柱模块** — Star 主仓一键获取面向宇树 G1 / H2-X / As2-W / B2-Ex 的全套开源工具链！

<div align="center">
  <h1>Unitree SONIC &amp; Quest 3 全身遥操作桥接工具</h1>
  <p><strong>面向宇树 G1（29 自由度）与 H2-X（31 自由度）人形机器人的本地 <code>127.0.0.1</code> UDP 遥操作桥接（30–120 Hz）、URDF 逐关节 <code>0.90x</code> 软限位与断链急停看门狗。</strong></p>
  <p>
    <a href="README.md">🌎 English</a> |
    <span>🇨🇳 <strong>简体中文</strong></span>
  </p>
  <p>
    <a href="LICENSE"><img src="https://img.shields.io/badge/License-MIT-2563EB?style=flat-square" alt="MIT 协议"></a>
    <a href="https://www.python.org/"><img src="https://img.shields.io/badge/Python-3.10+-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.10+"></a>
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

## ⚡ 三步本地跑通（纯 Python 3.10+ 标准库）

```bash
# 1. 安装（无需第三方运行时依赖）
pip install --no-deps git+https://github.com/guma-robots/unitree-sonic-quest3-teleop.git

# 2. 运行 50 Hz 127.0.0.1 本地 UDP 回环演示（实时发包 -> URDF 0.90x 软限位 -> 注入断链触发 DAMPING_ESTOP）
sonic-quest3-teleop loopback-demo --hz 50 --frames 12 --watchdog-ms 60 --dropout-ms 140

# 3. 校验标准 URDF XML 逐关节 0.90x 位置/速度软限位
sonic-quest3-teleop check-urdf examples/g1_29dof_synthetic.urdf --safety-scale 0.90
```

## ✨ 核心能力（`v1.1.0`）

- **本地 UDP 回环遥操作桥（`transport_bridge.py`）**：`127.0.0.1` 真实 Socket 收发（`30–120 Hz`）、抖动统计、报文上限与异常自动锁存急停。
- **线程安全运行时看门狗（`watchdog.py`）**：断链超时、单调序列号防重放、时钟偏移窗口、滑动窗口防洪限流、锁存 **`DAMPING_ESTOP`** 与复位后死人开关释放重武装门控。
- **标准 URDF XML 逐关节限位器（`urdf_limits.py`）**：解析标准 URDF `<limit>` 并按精确有理数执行 `0.90x` 位置/速度软钳位，内置宇树 G1（29-DoF）与 H2-X（31-DoF）示例 URDF。

## 🚀 商业软件与整机支持

需要商业级多机部署、**[GUMA Robots Studio](https://www.lllrobots.com/studio.html?utm_source=github&utm_medium=readme_zh&utm_campaign=unitree-sonic-quest3-teleop)** / **[GUMA Motion Studio](https://www.lllrobots.com/motion-studio.html?utm_source=github&utm_medium=readme_zh&utm_campaign=unitree-sonic-quest3-teleop)** 或宇树 G1 EDU / H2-X 整机采购报价？

- **免登录 3D 云沙箱**：<https://www.lllrobots.com/studio-demo/?lang=zh&utm_source=github&utm_medium=readme_zh&utm_campaign=unitree-sonic-quest3-teleop>
- **获取 1 个工作日内正式书面报价**：<https://www.lllrobots.com/contact.html?source=g1-edu&utm_source=github&utm_medium=readme_zh&utm_campaign=unitree-sonic-quest3-teleop#rfq-form>
- **热线**：`+86 400-160-6010` · **海外 WhatsApp**：[+86 199 0379 9558](https://wa.me/8619903799558?text=Hi%20GUMA%20Robots%2C%20I%20found%20unitree-sonic-quest3-teleop%20on%20GitHub%20and%20would%20like%20a%20Unitree%20G1%20EDU%20quote.)

## ⚠️ 安全边界说明

- `loopback-demo` 严格仅在 `127.0.0.1` 本地回环运行，不向外部局域网或真机电机发包；内置 URDF 为保守合成示例参数。
- 物理真机部署前请务必核对宇树官方 SKU 手册、完成 `unitree_mujoco` 仿真演练、接入硬件急停开关并挂好龙门保护吊架。本仓库按 **MIT 协议**（[`LICENSE`](LICENSE)）开源。
