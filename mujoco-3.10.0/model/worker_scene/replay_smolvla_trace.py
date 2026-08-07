#!/usr/bin/env python3
"""Replay a saved SmolVLA action trace in the MuJoCo viewer."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import mujoco
import mujoco.viewer

HERE = Path(__file__).resolve().parent
DEFAULT_XML = HERE / "smolvla_scene.xml"
DEFAULT_TRACE = HERE / "smolvla_trace" / "trace.json"
JOINT_NAMES = tuple(f"joint_{i}" for i in range(1, 7))
READY_POSE = {
    "joint_1": 0.0,
    "joint_2": 1.15,
    "joint_3": 0.60,
    "joint_4": 0.0,
    "joint_5": 0.90,
    "joint_6": 0.0,
}


def _joint_id(model: mujoco.MjModel, joint_name: str) -> int:
    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    if joint_id < 0:
        raise RuntimeError(f"Missing joint: {joint_name}")
    return joint_id


def _actuator_ids(model: mujoco.MjModel) -> dict[str, int]:
    ids = {}
    for joint_name in JOINT_NAMES:
        actuator_name = f"act_{joint_name}"
        actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_name)
        if actuator_id < 0:
            raise RuntimeError(f"Missing actuator: {actuator_name}")
        ids[joint_name] = actuator_id
    return ids


def _set_joint_qpos(model: mujoco.MjModel, data: mujoco.MjData, joint_name: str, value: float) -> None:
    joint_id = _joint_id(model, joint_name)
    data.qpos[model.jnt_qposadr[joint_id]] = value


def _reset_ready(model: mujoco.MjModel, data: mujoco.MjData, actuator_ids: dict[str, int]) -> None:
    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "ready")
    if key_id >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key_id)
    else:
        mujoco.mj_resetData(model, data)
        for joint_name, value in READY_POSE.items():
            _set_joint_qpos(model, data, joint_name, value)
            data.ctrl[actuator_ids[joint_name]] = value
    mujoco.mj_forward(model, data)


def _configure_camera(model: mujoco.MjModel, viewer, camera_name: str) -> None:
    if camera_name == "free":
        return
    camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name)
    if camera_id < 0:
        raise RuntimeError(f"Missing camera: {camera_name}")
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
    viewer.cam.fixedcamid = camera_id


def _load_trace(path: Path) -> dict:
    if not path.exists():
        raise FileNotFoundError(f"Missing trace JSON: {path}")
    with path.open("r", encoding="utf-8") as f:
        trace = json.load(f)
    if "steps" not in trace:
        raise RuntimeError(f"Trace has no steps: {path}")
    return trace


def _apply_action(data: mujoco.MjData, actuator_ids: dict[str, int], action: dict[str, float]) -> None:
    for joint_name in JOINT_NAMES:
        data.ctrl[actuator_ids[joint_name]] = float(action[joint_name])


def _parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Replay smolvla_trace/trace.json in a MuJoCo viewer.")
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--trace", type=Path, default=DEFAULT_TRACE)
    parser.add_argument("--camera", default="camera2", help="Fixed MuJoCo camera name, or 'free'.")
    parser.add_argument("--loop", action="store_true", help="Loop the saved action trace.")
    parser.add_argument("--reset-each-loop", action="store_true", help="Reset to ready pose before each loop.")
    parser.add_argument("--frame-delay", type=float, default=0.015, help="Wall-clock delay after each mj_step.")
    parser.add_argument("--step-hold", type=float, default=0.35, help="Extra pause after each saved trace step.")
    parser.add_argument(
        "--sim-steps-per-action",
        type=int,
        default=None,
        help="Override MuJoCo sim steps per saved action. Defaults to trace metadata.",
    )
    return parser.parse_args()


def main() -> None:
    args = _parse_args()
    xml = args.xml.expanduser().resolve()
    trace_path = args.trace.expanduser().resolve()
    trace = _load_trace(trace_path)

    if not xml.exists():
        raise FileNotFoundError(f"Missing MuJoCo XML: {xml}")

    model = mujoco.MjModel.from_xml_path(str(xml))
    data = mujoco.MjData(model)
    actuator_ids = _actuator_ids(model)
    sim_steps_per_action = args.sim_steps_per_action
    if sim_steps_per_action is None:
        sim_steps_per_action = int(trace.get("meta", {}).get("sim_steps_per_action", 20))

    replay_steps = [step for step in trace["steps"] if step.get("action")]
    if not replay_steps:
        raise RuntimeError(f"Trace has no actionable steps: {trace_path}")

    _reset_ready(model, data, actuator_ids)
    print(f"Loaded trace: {trace_path}")
    print(f"Replay steps: {len(replay_steps)}, sim_steps_per_action={sim_steps_per_action}")
    print("Viewer: mouse to orbit/pan/zoom. Close the MuJoCo window to exit.")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        _configure_camera(model, viewer, args.camera)
        while viewer.is_running():
            if args.reset_each_loop:
                _reset_ready(model, data, actuator_ids)
                viewer.sync()

            for step in replay_steps:
                if not viewer.is_running():
                    break
                step_index = step["step"]
                queue_before = step.get("queue_len_before")
                queue_after = step.get("queue_len_after")
                action = step["action"]
                print(
                    f"step {step_index}: queue {queue_before}->{queue_after} "
                    f"j1={action['joint_1']:.3f} j2={action['joint_2']:.3f} "
                    f"j3={action['joint_3']:.3f}"
                )
                _apply_action(data, actuator_ids, action)
                for _ in range(sim_steps_per_action):
                    if not viewer.is_running():
                        break
                    mujoco.mj_step(model, data)
                    viewer.sync()
                    if args.frame_delay > 0:
                        time.sleep(args.frame_delay)
                if args.step_hold > 0:
                    time.sleep(args.step_hold)

            if not args.loop:
                break

        while viewer.is_running() and not args.loop:
            viewer.sync()
            time.sleep(0.03)


if __name__ == "__main__":
    main()
