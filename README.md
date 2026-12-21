# Unitree URDF Joint Limits & Inertia Auditor (`unitree-urdf-joint-limits-auditor`)

<!-- JIFUBAO_TOP_DESK:START -->
> **Direct Hardware & Engineering Desk**: WhatsApp [**`+86 199 0379 9558`**](https://wa.me/8619903799558) | [**Direct Quote & Email Desk**](https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-urdf-joint-limits-auditor) | CN `400-160-6010` / Used `400-110-1606`
> **New Unitree Export & Event Rental (EXW-DDP, custom quote)**: [**goomrobot.com Wholesale Quote**](https://goomrobot.com/en/wholesale-quote.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-urdf-joint-limits-auditor) | [**Event Rental**](https://goomrobot.com/en/services/robot-rental.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-urdf-joint-limits-auditor) *(H1-2/H2/H2-X research & static display only; stage choreography uses G1/R1)*
> **48-Pt Inspected Used Unitree Export**: [**JiFuBao (`robotandpet.com`) 48-Pt Video Inspection**](https://robotandpet.com/en/guides/48-point-video-inspection.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-urdf-joint-limits-auditor) | [**Unitree Stock Guide**](https://robotandpet.com/guides/brand-unitree.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-urdf-joint-limits-auditor)
> **Custom Dev & Shanghai Showroom**: [**URDF Sim2Real & University Lab DAQ Dev**](https://www.lllrobots.com/daq.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-urdf-joint-limits-auditor) | [**Book Shanghai Showroom Visit**](https://www.lllrobots.com/en/shanghai-showroom.html?utm_source=github&utm_medium=readme_top_r66&utm_campaign=unitree-urdf-joint-limits-auditor)

| Quick Spec | Verified Engineering Scope |
|---|---|
| **Target Hardware** | Unitree G1 / R1 / Go2 / H2-X URDF models *(B2/B2-W standard IP67 != B2-Ex)* |
| **Core Stack** | Offline joint position, velocity & torque limit safety auditor |
| **Local Verification** | `python3 -m unittest discover -s tests` |
<!-- JIFUBAO_TOP_DESK:END -->

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Python 3.9+](https://img.shields.io/badge/Python-3.9%2B-blue.svg)](pyproject.toml)
[![Zero Dependencies](https://img.shields.io/badge/Dependencies-0_(stdlib_only)-teal.svg)](pyproject.toml)
[![Unit Tests](https://img.shields.io/badge/Unit_Tests-12%2F12_Passing-brightgreen.svg)](tests/test_urdf_auditor.py)

**[中文文档](README_zh.md) · [Bilingual URDF Gate Reference](docs/URDF_GATES_ZH_EN.md) · [Interactive Project Page](https://guma-robots.github.io/unitree-urdf-joint-limits-auditor/)**

A pure-Python, zero-dependency static URDF linter built for Unitree `Go2 / R1 / G1 / B2 / H2` simulation engineers running Isaac Lab, MuJoCo, Pinocchio, and ROS 2. Catch inverted joint limits, zero torque/velocity ceilings, non-positive-definite `3x3` inertia tensors, triangle-inequality violations, degenerate collision primitives, and broken kinematic trees before launching GPU rollouts or hardware deployment.


<!-- R49_2026_VISUAL_HERO:START -->
<div align="center">
  <table>
    <tr>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_g1_box_carry.webp" alt="Unitree G1 kinematic joint limit verification 2026"><br><sub><strong>2026 Real Hardware Field Clip</strong> · <a href="https://www.lllrobots.com/studio-demo/?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-urdf-joint-limits-auditor">Robots Studio Sandbox</a></sub></td>
      <td width="50%" align="center"><img src="https://www.lllrobots.com/assets/media/real_20261218_g1_boxing_sparring.webp" alt="Unitree G1 URDF safety envelope audit 2026"><br><sub><strong>Export, Duty &amp; 48-Pt Used Guides</strong> · <a href="https://robotandpet.com/en/guides/eu-ce-vat-ddp-robot-import.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-urdf-joint-limits-auditor">EU CE/DDP Guide</a> · <a href="https://robotandpet.com/guides/faq.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-urdf-joint-limits-auditor">中文 FAQ</a></sub></td>
    </tr>
  </table>
  <p><strong>30-Second Quickstart:</strong> <code>git clone https://github.com/guma-robots/unitree-urdf-joint-limits-auditor.git &amp;&amp; cd unitree-urdf-joint-limits-auditor &amp;&amp; PYTHONPATH=src python3 -m unittest discover -s tests</code></p>
  <p><a href="https://www.lllrobots.com/daq-demo/?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-urdf-joint-limits-auditor"><strong>DAQ Center (No Login)</strong></a> · <a href="https://www.lllrobots.com/motion-demo/?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-urdf-joint-limits-auditor"><strong>Motion Studio Demo</strong></a> · <a href="https://www.lllrobots.com/en/contact.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-urdf-joint-limits-auditor"><strong>GUMA Fleet Quote</strong></a> · <a href="https://robotandpet.com/en/guides/brand-unitree.html?utm_source=github&utm_medium=readme_r49&utm_campaign=unitree-urdf-joint-limits-auditor"><strong>JiFuBao Unitree 48-Pt Guide</strong></a></p>
</div>
<!-- R49_2026_VISUAL_HERO:END -->
## Why URDF Linting Before Sim2Real

Physics engines frequently fail silently or blow up mid-training when a hand-edited or CAD-exported `.urdf` violates rigid-body assumptions:

| Defect Class | Typical Sim Symptom | Gate Action |
|---|---|---|
| Missing `<limit>` or `lower >= upper` on `revolute` / `prismatic` joints | Actuator freezes or snaps to `-inf` on first control tick | `REJECT` (`exit 1`) |
| `effort <= 0` or `velocity <= 0` | Zero-torque dead limb in Isaac Lab / MuJoCo PD controller | `REJECT` (`exit 1`) |
| Non-positive-definite `3x3` inertia tensor (Sylvester minor `det2 <= 0` or `det3 <= 0`) | NaN velocities and exploding solver constraints | `REJECT` (`exit 1`) |
| Triangle inequality failure (`I_a + I_b <= I_c`) or negative `<mass>` | Unphysical angular momentum divergence | `REJECT` (`exit 1`) |
| Degenerate `<box>`, `<cylinder>`, or `<sphere>` dimensions (`<= 0`) | Missing floor/self-collision contacts | `REJECT` (`exit 1`) |
| Duplicate link/joint names, self-loops, multi-parent cycles, disconnected roots | Partial kinematic chain parsed silently | `REJECT` (`exit 1`) |
| Non-snake-case names (`--strict-naming`) or heavy link (`>= 0.25 kg`) missing `<collision>` | Policy transfer mismatch or ghost limb collisions | `WARN` (`exit 0`, or `exit 1` with `--strict`) |

## Quick Start

Install editable or run directly from source with Python 3.9+ standard library only:

```bash
git clone https://github.com/guma-robots/unitree-urdf-joint-limits-auditor.git
cd unitree-urdf-joint-limits-auditor
PYTHONPATH=src python -m unitree_urdf_auditor.cli demo
```

Audit the bundled healthy Unitree G1 leg snippet vs. the broken sample:

```bash
PYTHONPATH=src python -m unitree_urdf_auditor.cli audit --input examples/g1_leg_healthy.urdf
PYTHONPATH=src python -m unitree_urdf_auditor.cli audit --input examples/broken_inertia_limit_reject.urdf --format json
```

Run the full unit test suite (12 cases, stdlib `unittest` or `pytest`):

```bash
PYTHONPATH=src python -B -m unittest discover -s tests -v
```

## Sample CLI Output

```text
Unitree URDF Joint & Inertia Audit [PASS]
  Robot / Links    : unitree_g1_left_leg_sample | links=3 | joints=2 (actuated=2)
  Total Mass       : 7.360 kg
  Defect Counters  : inertia=0, joint_limits=0, collision=0, topology=0
```

Running on `examples/broken_inertia_limit_reject.urdf` fails closed with `exit 1` and reports exact failing links and joints (Sylvester `2x2`/`3x3` minors, triangle inequality, negative mass, zero box dimension, inverted limits, zero effort).

## GUMA Robots Engineering & Pre-Owned Hardware Portal

This repository contains 100% standalone open-source MIT tooling. When moving from static URDF validation into full-fleet simulation, whole-body motion preview, episode DAQ verification, or hardware procurement:

| Workbench / Resource | Purpose | Access |
|---|---|---|
| Robots Studio (No-Login Web Demo) | Hardware & scene workbench preview for Unitree fleets | [www.lllrobots.com/studio-demo/](https://www.lllrobots.com/studio-demo/) |
| Motion Studio (No-Login Web Demo) | Browser motion preview & trajectory check | [www.lllrobots.com/motion-demo/](https://www.lllrobots.com/motion-demo/) |
| DAQ Center (No-Login Web Demo) | Teleop/episode sensor audit & inspection portal | [www.lllrobots.com/daq-demo/](https://www.lllrobots.com/daq-demo/) |
| GUMA Robots Global Site | Unitree Go2 / G1 / R1 / B2 / H2 enterprise integration & export | [goomrobot.com](https://goomrobot.com/) |
| JiFuBao (Guangzhou Xiawa Tech) | 48-point used robot inspection & 212-SKU live pricing index | [robsbao.com](https://robsbao.com/) |
| Sim2Real Preflight Dataset | Public Unitree deployment preflight benchmark on Hugging Face | [zbr/unitree-sim2real-preflight-bench](https://huggingface.co/datasets/zbr/unitree-sim2real-preflight-bench) |

## Contact & Maintainers

Maintained by GUMA Robots Engineering (Shanghai GUMA Robots Co., Ltd. / Guangzhou Xiawa Technology Co., Ltd.):
1. Email (China / Global): `hi@lllrobots.com` · `hello@info.robotandpet.com`
2. Phone / WhatsApp: `400-160-6010` (GUMA Robots) · `400-110-1606` (JiFuBao) · `+86 199 0379 9558`
3. Security disclosures: see [SECURITY.md](SECURITY.md)
