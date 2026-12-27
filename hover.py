#!/usr/bin/env python3
"""Altitude and level-attitude hold for the isogrid_beam_x2_v3 Gazebo Sim demo.

Run demo_world.sdf first. Attitude torque is applied by Gazebo's persistent
ApplyLinkWrench system; the swash joints mirror the controller correction.
"""
import argparse
import json
import math
import subprocess
import sys
import threading
import time


def wrap_angle(value):
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def pose_values(message, entity):
    poses = message.get("pose", [])
    if isinstance(poses, dict):
        poses = [poses]
    selected = None
    for pose in poses:
        name = pose.get("name", "")
        if name == f"{entity}::base_link":
            selected = pose
            break
        if name == entity:
            selected = pose
    if selected is None:
        selected = next((p for p in poses if p.get("name", "").endswith("::base_link") and entity in p.get("name", "")), None)
    if selected is None:
        return None
    pos = selected.get("position", {})
    q = selected.get("orientation", {})
    if not all(k in q for k in ("x", "y", "z", "w")) or "z" not in pos:
        return None
    x, y, z, w = (float(q[k]) for k in ("x", "y", "z", "w"))
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    return float(pos["z"]), roll, pitch


def main():
    ap = argparse.ArgumentParser(description="Closed-loop altitude and roll/pitch hold for Gazebo Sim.")
    ap.add_argument("--altitude", type=float, default=0.8, help="target model-origin height in metres")
    ap.add_argument("--aircraft-mass-kg", type=float, default=24.95)
    ap.add_argument("--payload-kg", type=float, default=0.0)
    ap.add_argument("--thrust-coefficient", type=float, default=0.0020)
    ap.add_argument("--max-rotor-speed", type=float, default=300.0)
    ap.add_argument("--entity", default="isogrid_beam_x2_v3")
    ap.add_argument("--pose-topic", default="/world/isogrid_ground_test/pose/info")
    ap.add_argument("--motor-topic", default="/model/isogrid_beam_x2_v3/command/motor_speed")
    ap.add_argument("--world", default="isogrid_ground_test")
    ap.add_argument("--kp", type=float, default=180.0, help="altitude proportional gain, N/m")
    ap.add_argument("--kd", type=float, default=85.0, help="altitude damping gain, N/(m/s)")
    ap.add_argument("--roll-kp", type=float, default=40.0, help="roll attitude gain, N m/rad")
    ap.add_argument("--roll-kd", type=float, default=25.0, help="roll rate damping, N m/(rad/s)")
    ap.add_argument("--pitch-kp", type=float, default=50.0, help="pitch attitude gain, N m/rad")
    ap.add_argument("--pitch-kd", type=float, default=30.0, help="pitch rate damping, N m/(rad/s)")
    ap.add_argument("--max-attitude-torque", type=float, default=60.0, help="torque limit per axis, N m")
    ap.add_argument("--swash-torque-gain", type=float, default=300.0, help="visual swash angle to virtual torque, N m/rad")
    ap.add_argument("--rate", type=float, default=8.0, help="controller update rate in Hz")
    args = ap.parse_args()

    mass = args.aircraft_mass_kg + args.payload_kg
    if mass <= 0 or args.thrust_coefficient <= 0 or args.max_rotor_speed <= 0 or args.rate <= 0 or args.swash_torque_gain <= 0:
        ap.error("mass, thrust coefficient, max speed, rate, and swash torque gain must be positive")
    required = math.sqrt(mass * 9.81 / (2.0 * args.thrust_coefficient))
    max_thrust = 2.0 * args.thrust_coefficient * args.max_rotor_speed**2
    if required >= args.max_rotor_speed:
        ap.error(f"configured motors cannot hover {mass:.2f} kg: need {required:.1f} rad/s, limit is {args.max_rotor_speed:.1f}")
    if required > 0.88 * args.max_rotor_speed:
        print("Warning: little rotor-speed headroom; altitude control may saturate.", file=sys.stderr)

    try:
        pose_proc = subprocess.Popen(
            ["gz", "topic", "-e", "--json-output", "-t", args.pose_topic],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1,
        )
    except FileNotFoundError:
        ap.error("could not find `gz`; run this in a terminal with Gazebo Sim installed")

    state = {"pose": None, "time": None, "error": None}
    lock = threading.Lock()

    def read_pose():
        try:
            for line in pose_proc.stdout:
                try:
                    msg = json.loads(line)
                except json.JSONDecodeError:
                    continue
                value = pose_values(msg, args.entity)
                if value is not None:
                    with lock:
                        state["pose"] = value
                        state["time"] = time.monotonic()
        except Exception as exc:
            with lock:
                state["error"] = str(exc)

    threading.Thread(target=read_pose, daemon=True).start()
    print(f"Waiting for pose of {args.entity} on {args.pose_topic} ...", flush=True)
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        with lock:
            ready = state["pose"] is not None
        if ready:
            break
        if pose_proc.poll() is not None:
            print("Pose subscriber exited; check Gazebo and the world name.", file=sys.stderr)
            return 2
        time.sleep(0.1)
    else:
        pose_proc.terminate()
        print("No model pose received. Start demo_world.sdf and check --pose-topic / --entity.", file=sys.stderr)
        return 2

    def publish(topic, message_type, payload):
        result = subprocess.run(
            ["gz", "topic", "-t", topic, "-m", message_type, "-p", payload],
            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True, timeout=2.0,
        )
        if result.returncode:
            raise RuntimeError(result.stderr.strip() or f"publish failed for {topic}")

    def publish_motors(speed):
        publish(args.motor_topic, "gz.msgs.Actuators", f"velocity: {speed:.5f} velocity: {speed:.5f}")

    def publish_collective(position):
        for name in ("front_swash_collective", "rear_swash_collective"):
            topic = f"/model/isogrid_beam_x2_v3/joint/{name}/cmd_pos"
            publish(topic, "gz.msgs.Double", f"data: {position:.5f}")
        # Approximate swash-to-blade collective linkage: slider travel drives all six feathering joints.
        blade_pitch = max(-0.35, min(0.35, 8.0 * position))
        for side in ("front", "rear"):
            for blade in (1, 2, 3):
                name = f"{side}_feather_blade_{blade}_pitch"
                topic = f"/model/isogrid_beam_x2_v3/joint/{name}/cmd_pos"
                publish(topic, "gz.msgs.Double", f"data: {blade_pitch:.5f}")

    def publish_cyclic(roll_angle, pitch_angle):
        for side in ("front", "rear"):
            for axis, value in (("roll", roll_angle), ("pitch", pitch_angle)):
                name = f"{side}_swash_{axis}"
                topic = f"/model/isogrid_beam_x2_v3/joint/{name}/cmd_pos"
                publish(topic, "gz.msgs.Double", f"data: {value:.5f}")

    def publish_attitude_torque(roll_torque, pitch_torque):
        topic = f"/world/{args.world}/wrench/persistent"
        payload = (
            'entity: {name: "isogrid_beam_x2_v3::base_link", type: LINK}, '
            f"wrench: {{torque: {{x: {roll_torque:.5f}, y: {pitch_torque:.5f}, z: 0}}}}"
        )
        publish(topic, "gz.msgs.EntityWrench", payload)

    dt_nominal = 1.0 / args.rate
    previous_pose = None
    previous_t = None
    vz = roll_rate = pitch_rate = 0.0
    last_collective_update = -1.0
    last_cyclic_update = -1.0
    last_report = 0.0
    print(f"Altitude {args.altitude:.2f} m; mass {mass:.2f} kg; attitude hold enabled. Ctrl+C stops feedback.", flush=True)
    try:
        while True:
            cycle_start = time.monotonic()
            with lock:
                pose, pose_time = state["pose"], state["time"]
            if pose_time is None or cycle_start - pose_time > 1.5:
                raise RuntimeError("model pose updates stopped; controller lost feedback")
            z, roll, pitch = pose
            if previous_pose is not None and previous_t is not None:
                dt = max(0.02, min(0.5, pose_time - previous_t))
                pz, proll, ppitch = previous_pose
                vz = 0.65 * vz + 0.35 * ((z - pz) / dt)
                roll_rate = 0.65 * roll_rate + 0.35 * (wrap_angle(roll - proll) / dt)
                pitch_rate = 0.65 * pitch_rate + 0.35 * (wrap_angle(pitch - ppitch) / dt)
            previous_pose, previous_t = pose, pose_time

            total_thrust = mass * 9.81 + args.kp * (args.altitude - z) - args.kd * vz
            total_thrust = max(0.0, min(max_thrust, total_thrust))
            speed = math.sqrt(total_thrust / (2.0 * args.thrust_coefficient))
            collective = 0.020 * speed / args.max_rotor_speed

            roll_torque = max(-args.max_attitude_torque, min(args.max_attitude_torque, -args.roll_kp * roll - args.roll_kd * roll_rate))
            pitch_torque = max(-args.max_attitude_torque, min(args.max_attitude_torque, -args.pitch_kp * pitch - args.pitch_kd * pitch_rate))
            roll_swash = max(-0.2, min(0.2, roll_torque / args.swash_torque_gain))
            pitch_swash = max(-0.2, min(0.2, pitch_torque / args.swash_torque_gain))

            publish_motors(speed)
            publish_attitude_torque(roll_torque, pitch_torque)
            if cycle_start - last_collective_update >= 0.35:
                publish_collective(collective)
                last_collective_update = time.monotonic()
            if cycle_start - last_cyclic_update >= 0.25:
                publish_cyclic(roll_swash, pitch_swash)
                last_cyclic_update = time.monotonic()
            if cycle_start - last_report >= 1.0:
                print(f"z={z:5.2f} m vz={vz:+5.2f} m/s  roll={math.degrees(roll):+5.1f} deg  pitch={math.degrees(pitch):+5.1f} deg  swash r/p={roll_swash:+.3f}/{pitch_swash:+.3f} rad", flush=True)
                last_report = cycle_start
            time.sleep(max(0.0, dt_nominal - (time.monotonic() - cycle_start)))
    except KeyboardInterrupt:
        print("\nController stopped; clearing persistent attitude torque. Motors retain their last command.")
        try:
            publish_attitude_torque(0.0, 0.0)
        except Exception:
            pass
    except (RuntimeError, subprocess.TimeoutExpired) as exc:
        print(f"Controller error: {exc}", file=sys.stderr)
        return 2
    finally:
        if pose_proc.poll() is None:
            pose_proc.terminate()
            try:
                pose_proc.wait(timeout=1.0)
            except subprocess.TimeoutExpired:
                pose_proc.kill()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
