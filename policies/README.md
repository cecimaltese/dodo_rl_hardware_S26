# Reference policies

Trained policies the deploy stack is tested against. Each run keeps the rsl_rl layout:
`params/env.yaml` is the fully resolved training config and `exported/policy.onnx` the
network. `test_sim2sim_consistency.py` and `test_e2e_zmq.py` find runs here without the
`dodo_rl` training repo (a sibling `dodo_rl` checkout is still searched if present).

| Run | Policy | Contract |
|---|---|---|
| `dodo_stand/2026-06-30_18-44-06` | Stand and balance (Isaac Lab, rsl_rl PPO). Trained on the CAD model (4.72 kg): there it stands 30 s+ in MuJoCo and 10 s through the ZMQ stack; on dodo_assets' measured model (2026-12-04) it falls within 1 s. Never run on the robot. | obs 30: `base_ang_vel`, `projected_gravity`, joint pos − default, joint vel, last action. Action 8: target = default + 0.5 · a. PD kp 32 / kd 3, 50 Hz. |
| `dodo_stand/2026-12-07_12-30-22` | The same task retrained on the measured model (4.02 kg, dodo_assets `33ffe0b`), ported to mjlab (`unitree_rl_mjlab` `Dodo-Stand`; every training number the 06-30 run's, HANDOFF 2026-12-07). Stands 30 s in SimEnv and in the training sim (0 of 50 fall), ~4° tilt, no drift, but far from its default pose: both hip rolls pressed against their stops at the full 27 Nm, legs staggered, left foot toes-up. Falls with the body COM ±2 cm off or after a 0.3 m/s push forward/backward. Can't take over from a PD-held default pose (that pose tips over on the measured model). Never run on the robot; motor_service can't apply its gains. | The S26 one, carried in `exported/policy.onnx` (`rl_env.PolicyContract`, `test_sim2sim_consistency.py::test_mjlab_stand_contract_is_s26`): same obs, action, joint order, default pose, PD 32 / 3, 27 / 9 Nm as above; 5 ms physics, 50 Hz. Runs in every S26 path (`run_policy.py --backend sim`, `OBS_STAND`). |
| `dodo_velocity/2026-11-25_14-19-39` | Velocity tracking with the G1's gait clock (mjlab, `unitree_rl_mjlab` `Dodo-Flat`, 2048 envs, checkpoint 3999). Through `tools/sim2sim.py`: stands, walks 0.29 / 0.45 m/s at 0.3 / 0.5 commanded, 0.14 m/s sideways, −0.17 backward, turns at ~1/3 of the command; nothing trips. No gait switch (`phase_gate` `command`): a zero command always stands, it can't be told to step in place. Trained on the CAD model: on dodo_assets' measured model (2026-12-04) it falls 2–3 times in 12 s whatever the command (training sim). Never run on the robot. | Carried in `exported/policy.onnx` (`rl_env.PolicyContract`): obs 35 = gyro, gravity, command, clock (2), joint pos − `home`, joint vel, last action; action 8 in dodo_assets' order: target = `home` + scale · a (0.099 / 0.054 / 0.061 rad). fleet_config's PD, drive torque limits, 50 Hz. `params/model_summary.json`: the training model, for `test_mjlab_policy.py`. |
| `dodo_velocity/2026-12-07_12-15-47` | The same task retrained on the measured model (4.02 kg, dodo_assets `33ffe0b`; HANDOFF 2026-12-07), the first run with the gait switch (`phase_gate` `gait_switch`), more DR and milder observation noise (unitree_rl_mjlab 2026-11-26); 2048 envs, checkpoint 3999. Training sim: stands (leaning ~7° forward), steps in place (switch, or yaw ≥ 0.15 → 3.3 steps/s, turning at ~1/3 of it), walks 0.33 / 0.52 m/s at 0.3 / 0.5, 0.16 sideways, −0.21 backward, turns at ~1/3 of the command; no falls with DR. `tools/sim2sim.py --pose stand` (ramp to and hold `stand`, then the policy blended in over 0.5 s: the robot's start, `run_policy.py --pose stand`, 2026-12-08): the same, joints ≤ 3.6 rad/s. Its default pose `home` tips over under PD on the measured model; straight from `stand` without the blend its first targets move a joint at 9.4 rad/s (e-stop 5.4). Never run on the robot. | As the 11-25 run (obs 35, `home`, the same action scale, PD and torque limits), plus `phase_gate` `gait_switch`: the step-in-place switch. |

Source: `cecimaltese/dodo_rl` @ `52b01db`,
`scripts/rsl_rl/logs/rsl_rl/dodo_stand/2026-06-30_18-44-06/`. Checkpoints, logs and the
`.pt` export are left out.

`dodo_stand/2026-12-07_12-30-22` source: `/home/dodo/git/unitree_rl_mjlab` (task
`Dodo-Stand`, not committed upstream), `logs/rsl_rl/dodo_stand/2026-12-07_12-30-22/model_1499.pt`,
exported with `scripts/export_dodo.py --task Dodo-Stand`. Its `params/env.yaml` is mjlab's
(the Isaac Lab env.yaml checks keep to the 06-30 run).

`dodo_velocity` source: `/home/dodo/git/unitree_rl_mjlab` (Dodo task not committed upstream),
`logs/rsl_rl/dodo_velocity/<run>/model_3999.pt`, exported with `scripts/export_dodo.py`.
Run one with `tools/sim2sim.py --policy policies/dodo_velocity/<run>/exported/policy.onnx`
(the 2026-12-07 run: add `--pose stand`, its start on the robot: README *Bring-up* step 8
and *Rehearse an mjlab policy in sim*).

```bash
python3 run_policy.py --backend sim --task stand \
    --policy policies/dodo_stand/2026-12-07_12-30-22/exported/policy.onnx   # stands on the measured model
python3 run_policy.py --backend sim --task stand \
    --policy policies/dodo_stand/2026-06-30_18-44-06/exported/policy.onnx   # falls there (CAD-trained)
```
