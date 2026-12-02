"""Regenerate the classroom checkpoint from simulated expert demonstrations."""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
JOINT = "left_elbow_pitch"


def demonstrations(model, rng):
    """One bounded P/D expert command every 20 ms, using pre-action observations."""
    data = mujoco.MjData(model)
    joint = model.joint(JOINT)
    actuator = model.actuator(JOINT).id
    positions, increments = [], []
    for _ in range(96):
        q0, goal = rng.uniform(-1.35, 0.05, 2)
        mujoco.mj_resetData(model, data)
        data.qpos[joint.qposadr[0]] = q0
        data.ctrl[actuator] = q0
        mujoco.mj_forward(model, data)
        for _ in range(150):
            q, dq = data.qpos[joint.qposadr[0]], data.qvel[joint.dofadr[0]]
            delta = 0.02 * np.tanh(14 * (goal - q) - 0.25 * dq)
            positions.append((q, dq, goal))
            increments.append(delta)
            data.ctrl[actuator] = np.clip(q + delta, *joint.range)
            mujoco.mj_step(model, data, nstep=10)
    return np.array(positions), np.array(increments)


def fit(obs, delta, rng):
    """Random tanh features; fit the output layer to expert actions with ridge regression."""
    mean, scale = obs.mean(axis=0), obs.std(axis=0)
    x = (obs - mean) / scale
    weights = rng.normal(0, 1.5, (32, x.shape[1]))
    biases = rng.uniform(-0.75, 0.75, len(weights))
    hidden = np.tanh(np.einsum("ni,hi->nh", x, weights) + biases)
    features = np.column_stack((hidden, np.ones(len(x))))
    penalty = np.eye(features.shape[1]) * 1e-5
    penalty[-1, -1] = 0
    gram = np.einsum("ni,nj->ij", features, features)
    projected = np.einsum("ni,n->i", features, delta)
    output = np.linalg.solve(gram + penalty, projected)
    return {
        "joint_name": JOINT, "period_ms": 20, "position_limits_rad": [-1.5, 0.2],
        "delta_limit_rad": 0.02, "observation_order": ["q", "dq", "q_goal"],
        "mean": mean.tolist(), "scale": scale.tolist(),
        "hidden_weight": weights.tolist(), "hidden_bias": biases.tolist(),
        "output_weight": output[:-1].tolist(), "output_bias": float(output[-1]),
        "provenance": "Behavior cloning, 96 expert episodes at 50 Hz, 150 decisions per episode, seed 2026. See fit_policy.py."
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    rng = np.random.default_rng(2026)
    model = mujoco.MjModel.from_xml_path(str(HERE / "elbow.xml"))
    obs, delta = demonstrations(model, rng)
    policy = fit(obs, delta, rng)
    args.out.write_text(json.dumps(policy, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
