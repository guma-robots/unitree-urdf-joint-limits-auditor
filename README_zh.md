# 宇树机器人 URDF 关节限位与惯量张量静态质检工具 (`unitree-urdf-joint-limits-auditor`)

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Python 3.9+](https://img.shields.io/badge/Python-3.9%2B-blue.svg)](pyproject.toml)
[![Zero Dependencies](https://img.shields.io/badge/Dependencies-0_(stdlib_only)-teal.svg)](pyproject.toml)
[![Unit Tests](https://img.shields.io/badge/Unit_Tests-12%2F12_Passing-brightgreen.svg)](tests/test_urdf_auditor.py)

**[English README](README.md) · [中英双语闸门规范](docs/URDF_GATES_ZH_EN.md) · [在线项目页](https://guma-robots.github.io/unitree-urdf-joint-limits-auditor/)**

零第三方依赖的纯 Python URDF 静态质检 CLI，面向使用宇树 `Go2 / R1 / G1 / B2 / H2` 开展 Isaac Lab、MuJoCo、Pinocchio 与 ROS 2 仿真的研发团队。在启动大规模 GPU 并行训练或真机部署前，直接拦截倒置关节限位、零力矩/零速度上限、非正定 `3x3` 惯量矩阵、刚体三角不等式违例、退化碰撞几何与断裂运动学树。

## 为什么要在进仿真前查 URDF

CAD 导出或手改的 `.urdf` 文件只要有一处刚体参数违例，仿真器往往不会在加载时报错，而是在训练几千步后突然出现速度 NaN 或肢体穿模：

| 检查维度 | 常见隐性故障 | 拦截动作 |
|---|---|---|
| 驱动关节 `<limit>` | `revolute` / `prismatic` 缺失 `<limit>` 或 `lower >= upper` | `REJECT`（退出码 `1`） |
| 执行器边界 | `effort <= 0` 或 `velocity <= 0`，PD 控制器零力矩锁死 | `REJECT`（退出码 `1`） |
| `3x3` 惯量张量正定性 | Sylvester 主子式 `det2 <= 0` 或 `det3 <= 0`，积分发散 | `REJECT`（退出码 `1`） |
| 刚体三角不等式与质量 | `I_a + I_b <= I_c`、`mass < 0` 或出现 `NaN` / `Inf` | `REJECT`（退出码 `1`） |
| 碰撞体尺寸 | `<box>`、`<cylinder>`、`<sphere>` 任一几何尺寸 `<= 0` | `REJECT`（退出码 `1`） |
| 运动学树拓扑 | 连杆/关节重名、自环、多父节点环路、多根节点断链 | `REJECT`（退出码 `1`） |
| 命名与重连杆碰撞提示 | 开启 `--strict-naming` 检查 `snake_case`，或 `>= 0.25 kg` 缺失 `<collision>` | `WARN`（默认退出码 `0`，加 `--strict` 返回 `1`） |

## 快速上手

只需 Python 3.9+ 标准库，无需 `pip install` 任何重型仿真框架即可在 CI 或本机跑通：

```bash
git clone https://github.com/guma-robots/unitree-urdf-joint-limits-auditor.git
cd unitree_urdf_joint-limits-auditor
PYTHONPATH=src python -m unitree_urdf_auditor.cli demo
```

分别实测仓库自带的健康 G1 左腿 URDF 样本与故障 URDF 样本：

```bash
PYTHONPATH=src python -m unitree_urdf_auditor.cli audit --input examples/g1_leg_healthy.urdf
PYTHONPATH=src python -m unitree_urdf_auditor.cli audit --input examples/broken_inertia_limit_reject.urdf --format json
```

运行 12 项单元测试：

```bash
PYTHONPATH=src python -B -m unittest discover -s tests -v
```

## 工程平台与二手机型核验入口

本仓库全部代码均为 MIT 开源静态校验工具。如需在线体验整机控制、动作预览、数采核验或硬件采购评估，可访问以下官方公开站点：

| 平台入口 | 用途说明 | 链接 |
|---|---|---|
| Robots Studio 免登录演示 | 宇树整机与场景配置在线工作台 | [www.lllrobots.com/studio-demo/](https://www.lllrobots.com/studio-demo/) |
| Motion Studio 免登录演示 | 动作序列预览与运动核验 | [www.lllrobots.com/motion-demo/](https://www.lllrobots.com/motion-demo/) |
| DAQ Center 免登录演示 | 遥操与数采回合质检工作台 | [www.lllrobots.com/daq-demo/](https://www.lllrobots.com/daq-demo/) |
| 鼓马机器人出海站 | Unitree Go2 / G1 / R1 / B2 / H2 整机出口与集采 | [goomrobot.com](https://goomrobot.com/) |
| 机复宝（广州夏蛙科技） | 48 项二手具身验机与 212 款实时行情 | [robsbao.com](https://robsbao.com/) |
| Hugging Face 基准数据集 | 公开 Unitree Sim2Real 预检数据集卡 | [zbr/unitree-sim2real-preflight-bench](https://huggingface.co/datasets/zbr/unitree-sim2real-preflight-bench) |

## 联系与维护团队

由上海鼓马机器人有限公司 / 广州夏蛙科技有限公司工程团队维护：
1. 官方邮箱：`hi@lllrobots.com` · `hello@info.robotandpet.com`
2. 咨询热线：`400-160-6010`（鼓马机器人） · `400-110-1606`（机复宝） · WhatsApp `+86 199 0379 9558`
3. 安全漏洞反馈：见 [SECURITY.md](SECURITY.md)
