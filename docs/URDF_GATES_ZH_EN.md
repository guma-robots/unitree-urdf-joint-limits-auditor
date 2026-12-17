# Unitree URDF Gate Reference (ZH / EN)

Static verification rules enforced by `unitree-urdf-joint-limits-auditor` (`v1.0.0`).

## 1. Rigid-Body Mass & Sylvester Inertia Gate / 刚体质量与惯量正定闸门

1. `<inertial>/<mass value="m"/>` must parse as a finite real number (`not NaN/Inf`) with `m >= 0.0`.
2. Symmetric `3x3` inertia matrix `[[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]` must satisfy Sylvester's criterion:
   - Diagonal moments strictly positive: `ixx > 0`, `iyy > 0`, `izz > 0`
   - Second principal minor positive: `ixx * iyy - ixy^2 > 0`
   - Full `3x3` determinant positive: `det3 > 0`
3. Principal triangle inequality must hold: `ixx + iyy > izz`, `ixx + izz > iyy`, and `iyy + izz > ixx`.

## 2. Joint Limit & Actuator Bounds / 关节限位与力矩速度闸门

1. Every `revolute` and `prismatic` joint must explicitly declare `<limit lower=... upper=... effort=... velocity=.../>`.
2. Range must be strictly non-degenerate: `lower < upper`.
3. Torque/force and speed limits must both be strictly positive: `effort > 0` and `velocity > 0`.

## 3. Collision Geometry & Kinematic Tree Topology / 碰撞几何与拓扑树检查

1. `<box size="x y z"/>` requires 3 finite values `> 0`; `<cylinder>` requires `radius > 0` and `length > 0`; `<sphere>` requires `radius > 0`.
2. Collision `<origin xyz/rpy>` attributes, when present, must contain 3 finite floats.
3. No duplicate `<link>` or `<joint>` names, no undefined parent/child links, no self-loops, no multi-parent closed loops, and at most one root link.
4. Any heavy actuated child link (`mass >= 0.25 kg`) lacking `<collision>` triggers `WARN`. Passing `--strict-naming` checks lowercase `snake_case` naming across links and joints.
