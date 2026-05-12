# 推理与仿真电机控制流（统一序约定）

## 0. 统一约定

- **Policy 序**：策略网络输入/输出顺序。
- **MuJoCo 序**：`qpos[7:] / qvel[6:]` 的关节索引顺序。
- **usd2urdf**：`usd2urdf[i] = policy 关节 i 对应的 MuJoCo 下标`（Policy -> MuJoCo）。
- **本仓统一约定**：
  - `joint_default_angle` 使用 **MuJoCo 序**。
  - `joint_limits` 保持 **Policy 序**（和 `output_buffer[i]` 对齐）。

---

## 1. Python 基准（`sim2sim_atom01_onnx.py`）

- 初始化：`data.qpos[-N:] = default_pos`（直接按索引，MuJoCo 序）。
- 观测：
  - `q = qpos[-N:]`, `dq = qvel[-N:]`（MuJoCo 序）。
  - `q_ = q - default_pos`（MuJoCo 序）。
  - `q_obs[i] = q_[usd2urdf[i]]`, `dq_obs[i] = dq[usd2urdf[i]]`（映射到 Policy 序）。
- 动作：
  - `target_pos[usd2urdf[i]] = action[i] * action_scale`
  - `target_pos += default_pos`
  - `target_pos` 始终是 MuJoCo 序。

---

## 2. Inference（C++）现状

- `joint_obs_` / `joint_torques_`：MuJoCo 序。
- 观测构建：
  - `q_offset = joint_obs_[usd2urdf_[i]] - joint_default_angle_[usd2urdf_[i]]`
  - 与 Python 的 `(q-default)[usd2urdf[i]]` 一致。
- 动作构建：
  - `act_[usd2urdf_[i]] = output_buffer[i] * action_scale_ + joint_default_angle_[usd2urdf_[i]]`
  - `act_` 为 MuJoCo 序。
- 发布 `/joint_command`：
  - `cmd.position = motor_target`（来自 `act_` 平滑后，MuJoCo 序）。

---

## 3. Sim（`sim_module.cc`）现状

- 初始化：
  - `d_->qpos[7+i] = joint_default_angle[i]`
  - `target_q_(i) = joint_default_angle[i]`
  - 与 Python 初始化同路径（直接索引，MuJoCo 序）。
- 收命令：
  - `target_q_(i) = cmd.position[i]`（MuJoCo 序）。
- 发状态：
  - `position[i] = d_->qpos[7+i]`, `velocity[i] = d_->qvel[6+i]`（MuJoCo 序）。

---

## 4. close-chain 约定（已统一）

- `close_chain_motor_id_`：Policy 序索引。
- `q_in / vel_in / tau_in / target`：统一视为 MuJoCo 序缓冲区。
- 闭链处理时先 `policy_idx -> mj_idx`，再读写 `target[mj_idx]`。

---

## 5. 快速一致性检查

- [x] Python 与 Sim 初始化都直接按索引写默认姿态。
- [x] Inference 观测与动作都在 MuJoCo 缓冲区中使用 `usd2urdf` 映射。
- [x] `/joint_states` 与 `/joint_command` 数据体均按 MuJoCo 序传递。
- [x] close-chain 的 `target` 索引语义已改为 MuJoCo 序。
