"""Run an open-loop probe or compare a frozen policy at two decision periods."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import statistics

import mujoco

from policy import Policy

HERE = Path(__file__).resolve().parent
DURATION_MS = 4000
SAMPLE_MS = 20
HOLD_MS = 300
TOLERANCE_RAD = 0.05
GOAL_RAD = -0.60
STARTS = (-0.90, -0.45, -0.20)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def episode(model, data, policy, mode, start):
    joint = model.joint(policy.joint_name)
    q_index, dq_index = joint.qposadr[0], joint.dofadr[0]
    actuator = model.actuator(policy.joint_name).id
    mujoco.mj_resetData(model, data)
    data.qpos[q_index] = start
    data.qvel[dq_index] = 0
    data.ctrl[actuator] = start
    mujoco.mj_forward(model, data)

    physics_ms = round(model.opt.timestep * 1000)
    period_ms = 100 if mode == "incident" else policy.period_ms
    trace, command_times, errors = [], [], []
    for t_ms in range(0, DURATION_MS + physics_ms, physics_ms):
        stamp_ms = round(float(data.time) * 1000)
        q, dq = float(data.qpos[q_index]), float(data.qvel[dq_index])
        errors.append(abs(q - GOAL_RAD))
        issue = t_ms == 0 if mode == "probe" else t_ms < DURATION_MS and t_ms % period_ms == 0
        if issue:
            data.ctrl[actuator] = GOAL_RAD if mode == "probe" else policy.target(q, dq, GOAL_RAD)
            command_times.append(stamp_ms)
        if t_ms % SAMPLE_MS == 0:
            trace.append({
                "mode": mode, "start_rad": start, "obs_sim_ms": stamp_ms,
                "command_sim_ms": stamp_ms if issue else "",
                "q_rad": round(q, 9), "dq_rad_s": round(dq, 9),
                "goal_rad": GOAL_RAD, "q_ref_rad": round(float(data.ctrl[actuator]), 9),
            })
        if t_ms < DURATION_MS:
            mujoco.mj_step(model, data)

    hold_start = (DURATION_MS - HOLD_MS) // physics_ms
    outside = [i for i, err in enumerate(errors) if err > TOLERANCE_RAD]
    first_entry = next((i * physics_ms for i, err in enumerate(errors)
                        if err <= TOLERANCE_RAD), None)
    last_outside = outside[-1] if outside else -1
    settled = (last_outside + 1) * physics_ms if last_outside < len(errors) - 1 else None
    periods = [b - a for a, b in zip(command_times, command_times[1:])]
    hold_max = max(errors[hold_start:])
    summary = {
        "mode": mode, "start_rad": start, "commands": len(command_times),
        "measured_period_ms": statistics.median(periods) if periods else None,
        "first_entry_ms": first_entry, "settled_from_ms": settled,
        "final_error_rad": round(errors[-1], 9), "hold_max_error_rad": round(hold_max, 9),
        "success": int(hold_max <= TOLERANCE_RAD)
    }
    return trace, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="directory for traces and summary")
    parser.add_argument("--mode", choices=["all", "probe", "nominal", "incident"], default="all")
    parser.add_argument("--start", type=float, help="override the default start(s), radians")
    args = parser.parse_args()
    model_path, policy_path = HERE / "elbow.xml", HERE / "policy.json"
    model = mujoco.MjModel.from_xml_path(str(model_path))
    policy = Policy.load(policy_path)
    if args.start is not None and not policy.position_limits_rad[0] <= args.start <= policy.position_limits_rad[1]:
        parser.error("--start must be inside the model joint limits")
    if abs(model.opt.timestep - 0.002) > 1e-12:
        raise ValueError("This experiment is defined for a 2 ms physics step")
    data = mujoco.MjData(model)
    traces, summaries = [], []
    modes = ["probe", "nominal", "incident"] if args.mode == "all" else [args.mode]
    for mode in modes:
        starts = (-0.45,) if mode == "probe" else STARTS
        if args.start is not None:
            starts = (args.start,)
        for start in starts:
            trace, summary = episode(model, data, policy, mode, start)
            traces.extend(trace)
            summaries.append(summary)
            print(f"{mode:8} {start:5.2f} rad | {summary['commands']:3} commands | "
                  f"hold error {summary['hold_max_error_rad']:.5f} rad | success {summary['success']}")

    args.out.mkdir(exist_ok=True, parents=True)
    write_csv(args.out / "trace.csv", traces)
    write_csv(args.out / "summary.csv", summaries)
    manifest = {
        "backend": "native MuJoCo", "mujoco_version": mujoco.__version__,
        "mjcf_sha256": sha256(model_path), "policy_sha256": sha256(policy_path),
        "joint": policy.joint_name, "goal_rad": GOAL_RAD, "initial_velocity_rad_s": 0.0,
        "duration_ms": DURATION_MS, "recording_period_ms": SAMPLE_MS,
        "physics_step_ms": model.opt.timestep * 1000, "hold_ms": HOLD_MS, "tolerance_rad": TOLERANCE_RAD
    }
    (args.out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
