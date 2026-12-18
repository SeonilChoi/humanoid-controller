"""Record an Olaf parity fixture for test_olaf_parity from the training env (humanoid-sim ArtiH1OlafEnv).

Runs on the Isaac machine, in the humanoid-sim Python environment (Isaac Lab + humanoid_sim installed), headless:

    cd ~/humanoid-sim
    python <humanoid-controller>/robot/robots/arti_h1/tests/gen_olaf_parity_fixture.py \
        --task HumanoidSim-Olaf-Walk-Play-v0 --out <humanoid-controller>/robot/robots/arti_h1/tests/fixtures/olaf_parity_walk.txt --headless
    python <humanoid-controller>/robot/robots/arti_h1/tests/gen_olaf_parity_fixture.py \
        --task HumanoidSim-Olaf-Stand-Play-v0 --out <humanoid-controller>/robot/robots/arti_h1/tests/fixtures/olaf_parity_stand.txt --headless

Every reference number is read from the env while it runs (one env, observation noise off): the env's own
_get_observations, _pre_physics_step (_step_path on the estimator path frame, the standing g follow, the clock),
_apply_action (first-order hold, slew limit, low-pass) and _walk_blend. Nothing here recomputes them. The hooks only
record the inputs those methods used and what they produced. Commit the fixture files; ctest then runs
test_olaf_parity on each of them.

Record layout (one line each, see test_olaf_parity.cpp):
  blend_setup knn lo0 hi0 lo1 hi1 lo2 hi2 nkeys keys(3 * nkeys)
  blend       g(3) projected(3)
  lowpass     hz actuator_rate alpha
  slew        rate_limit actuator_rate slew_per_tick
  obs         walking phase path(3) pos(3) R(9, row-major) vel(3) gyro(3) joint_pos(12) default(12) joint_vel(12)
              a(12) a_prev(12) temp(12) thermal_clip(2) g(4) n obs(n)
  advance     walking dt walk_period phase path(3) g(4) g_target(4) stand_rate(4) feet(2 x 3) feet_yaw(2) pos(3)
              root_yaw stand_path_tau path_max_distance path_max_yaw | phase' path'(3) g'(4)
  servo       n slew alpha q_des_prev(12) q_des(12) q_filt(12) q_filt after each tick (n x 12)
Joint arrays are in policy order (ARTI_H1_POLICY_JOINT_NAMES, the controller's order).
"""

import argparse
import datetime
import math
import os
import subprocess

from isaaclab.app import AppLauncher

ap = argparse.ArgumentParser()
ap.add_argument("--task", default="HumanoidSim-Olaf-Walk-Play-v0")
ap.add_argument("--out", required=True)
ap.add_argument("--steps", type=int, default=150, help="control steps to record")
ap.add_argument("--action_noise", type=float, default=0.05, help="std of the random actions (fixed seed)")
ap.add_argument("--blend_samples", type=int, default=200)
ap.add_argument("--seed", type=int, default=7)
AppLauncher.add_app_launcher_args(ap)
a, _ = ap.parse_known_args()
app = AppLauncher(a)

import gymnasium as gym  # noqa: E402
import torch  # noqa: E402

from isaaclab_tasks.utils import resolve_task_config  # noqa: E402

import humanoid_sim.tasks  # noqa: F401, E402

cfg = resolve_task_config(a.task, None, overrides=["physics=isaacsim_physx"])[0]
cfg.scene.num_envs = 1
cfg.episode_length_s = 1e4
# observation noise off, so the actor observation is a function of the recorded inputs only
for name in ("noise_root_pos", "noise_root_rot", "noise_lin_vel", "noise_joint_pos", "noise_joint_vel"):
    setattr(cfg, name, 0.0)
assert cfg.actor_state_estimator, "the controller observes the estimator state (actor_state_estimator)"
assert cfg.action_first_order_hold, "the controller's servo ramps between the last two targets (action_first_order_hold)"

torch.manual_seed(a.seed)
env = gym.make(a.task, cfg=cfg)
u = env.unwrapped
P = u._joints_to_policy
lines = []


def f(x):
    return repr(float(x))


def vals(t):
    if isinstance(t, torch.Tensor):
        return [f(v) for v in t.detach().double().flatten().cpu().tolist()]
    return [f(v) for v in t]


def pad4(t):
    v = t.detach().double().flatten().cpu().tolist()
    return v + [0.0] * (4 - len(v))


def emit(tag, *parts):
    out = [tag]
    for p in parts:
        out += vals(p) if isinstance(p, (torch.Tensor, list, tuple)) else [f(p)]
    lines.append(" ".join(out))


# ---------------------------------------------------------------------------------------------------- hooks
state = {"in_obs": False, "joint": None, "temp": None, "servo": None}

orig_pre = u._pre_physics_step
orig_apply = u._apply_action
orig_obs = u._get_observations
orig_stale = u._stale_joint_feedback
orig_temp = u._temp_obs


def pre_hook(actions):
    walking = bool(u.walk)
    phase0 = float(u.phase[0]) if hasattr(u, "phase") else 0.0
    path0 = u.est_path[0].clone()
    g0, gt0 = pad4(u.g[0]), pad4(u.g_target[0])
    # inputs of the estimator path step (the controller's olaf_advance), as they are before the step
    feet, feet_yaw = u.est_feet[0, :, :3].clone(), u.est_feet_yaw[0].clone()
    pos, root_yaw = u.est_pos[0].clone(), float(u.est_root_yaw[0])
    stand_rate = u.stand_rate.flatten()
    orig_pre(actions)
    phase1 = float(u.phase[0]) if hasattr(u, "phase") else 0.0
    emit("advance", 1.0 if walking else 0.0, u.step_dt, u.walk_period, phase0, path0, g0, gt0, stand_rate,
         feet, feet_yaw, pos, root_yaw, cfg.stand_path_tau_s, cfg.path_max_distance, cfg.path_max_yaw,
         phase1, u.est_path[0], pad4(u.g[0]))
    state["servo"] = {"prev": P(u.q_des_prev)[0].clone(), "des": P(u.q_des)[0].clone(),
                      "filt": P(u.q_filt)[0].clone(), "ticks": []}


def apply_hook():
    orig_apply()
    if state["servo"] is not None:
        state["servo"]["ticks"].append(P(u.q_filt)[0].clone())


def stale_hook():
    pos, vel = orig_stale()
    if state["in_obs"] and state["joint"] is None:
        state["joint"] = (P(pos)[0].clone(), P(vel)[0].clone())
    return pos, vel


def temp_hook(temp):
    if state["in_obs"] and state["temp"] is None:
        state["temp"] = P(temp)[0].clone()   # the actor's temperature (quantised as the env observes it)
    return orig_temp(temp)


def obs_hook():
    state["in_obs"], state["joint"], state["temp"] = True, None, None
    out = orig_obs()
    state["in_obs"] = False
    s = state["servo"]
    if s is not None and len(s["ticks"]) == cfg.decimation:
        emit("servo", cfg.decimation, u.slew, u.lp_alpha, s["prev"], s["des"], s["filt"], *s["ticks"])
    state["servo"] = None
    obs = out["policy"][0]
    jp, jv = state["joint"]
    walking = bool(u.walk)
    emit("obs", 1.0 if walking else 0.0, float(u.phase[0]) if hasattr(u, "phase") else 0.0, u.est_path[0],
         u.est_pos[0], u.est_R[0], u.est_vel[0], obs[12:15], jp, P(u.default_q)[0], jv,
         P(torch.clamp(u.actions, -1.0, 1.0))[0], P(torch.clamp(u.previous_actions, -1.0, 1.0))[0], state["temp"],
         list(cfg.thermal_clip), pad4(u.g[0]), obs.numel(), obs)
    return out


u._pre_physics_step = pre_hook
u._apply_action = apply_hook
u._get_observations = obs_hook
u._stale_joint_feedback = stale_hook
u._temp_obs = temp_hook

# ---------------------------------------------------------------------------------------------------- run
env.reset()
lines.clear()   # the reset observation has no step before it
rate = 1.0 / float(cfg.sim.dt)
emit("lowpass", cfg.action_lowpass_hz, rate, u.lp_alpha)
emit("slew", cfg.action_rate_limit, rate, u.slew)
for _ in range(a.steps):
    act = a.action_noise * torch.randn(1, u.cfg.action_space, device=u.device)
    with torch.inference_mode():
        env.step(act)

# walk command projection (_walk_blend + the KNN blend of the clip keys, as in _sample_commands)
lo, hi = u.walk_lo, u.walk_hi
emit("blend_setup", cfg.reference_knn, torch.stack((lo, hi), -1).flatten(), u.walk_keys.shape[0], u.walk_keys)
g = lo + torch.rand(a.blend_samples, 3, device=u.device) * (hi - lo)
idx, w = u._walk_blend(g)
proj = (w[..., None] * u.walk_keys[idx]).sum(1)
for i in range(a.blend_samples):
    emit("blend", g[i], proj[i])

try:
    sim_rev = subprocess.check_output(["git", "rev-parse", "--short=12", "HEAD"], text=True).strip()
except Exception:  # noqa: BLE001
    sim_rev = "unknown"
os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
with open(a.out, "w") as fh:
    fh.write(f"# Olaf parity fixture from {a.task}, humanoid-sim {sim_rev}, {datetime.datetime.now().isoformat(timespec='seconds')}\n")
    fh.write(f"# steps {a.steps}, action_noise {a.action_noise}, seed {a.seed}; generated by gen_olaf_parity_fixture.py\n")
    fh.write("\n".join(lines) + "\n")
print(f"[parity] wrote {len(lines)} records to {a.out}")
env.close()
app.app.close()
