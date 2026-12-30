#!/usr/bin/env python3

import argparse
import math
import os
import select
import shlex
import subprocess
import sys
import termios
import threading
import time
import tty
import matplotlib.pyplot as plt 
import numpy as np
from pathlib import Path

def rotate_body_vector(vector, q):
    x, y, z, w = q
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


def build_bridge(source, binary):
    if binary.exists() and binary.stat().st_mtime >= source.stat().st_mtime:
        return
    try:
        flags = subprocess.run(
            ["pkg-config", "--cflags", "--libs", "gz-transport13", "gz-msgs10"],
            capture_output=True, text=True, check=True,
        )
        cmd = ["c++", "-std=c++17", "-O2", str(source), "-o", str(binary)] + shlex.split(flags.stdout)
        result = subprocess.run(cmd, capture_output=True, text=True)
        if result.returncode:
            raise RuntimeError(result.stderr.strip() or "C++ bridge build failed")
    except (FileNotFoundError, subprocess.CalledProcessError) as exc:
        raise RuntimeError("build requires c++, pkg-config, gz-transport13, and gz-msgs10 development files") from exc


class Keyboard:
    """Reads single key presses from the terminal without blocking."""

    def __enter__(self):
        self.old = None
        if sys.stdin.isatty():
            self.fd = sys.stdin.fileno()
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)  # no Enter needed, Ctrl+C still works
        else:
            print("stdin is not a terminal: keyboard control disabled.", file=sys.stderr)
        return self

    def keys(self):
        if self.old is None or not select.select([self.fd], [], [], 0)[0]:
            return ""
        return os.read(self.fd, 64).decode(errors="ignore").lower()

    def __exit__(self, *exc):
        if self.old is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)


def main():

    rotor_disk_area = 0.94 # m^2 
    air_density = {"ohio":1.3,"houston":1.267}

    wet_weight_tune = {"alt-ki":10.0,"alt-kp":300.0,"alt-kd":475.0,"yaw-kd":25.0,"yaw-kp":20.0} # With payload and full fuel (55lbs + 200lbs (24.85kg + 99.71kg))
    dry_weight_tune = {"ki":25.0,"kp":450,"kd":800} # Without payload (55lb (24.85kg))

    """
    NOTE: When changing payload weight / you must adjust thrust coeffeicent correctly and tune the PID gains correctly.
    Also if you change the weight of the aircraft or payload you must adjust the weight inside of demo_world.sdf, aircraft model name(isogrid_beam_x2_v3) and uses base link
    Payload weight is under the link payload_visual
    """
    ap = argparse.ArgumentParser(description="Closed-loop collective-pitch hover and attitude hold.")
    ap.add_argument("--altitude", type=float, default=3.05, help="target model-origin height in metres (10 ft)")
    # Empty weight (without payload)
    ap.add_argument("--aircraft-mass-kg", type=float, default=24.95)
    ap.add_argument("--payload-kg", type=float, default=99.71)
    # How effective we generate thrust
    ap.add_argument("--thrust-coefficient", type=float, default=0.0234)
    ap.add_argument("--max-rotor-speed", type=float, default=300.0)
    ap.add_argument("--rotor-speed", type=float, default=280.0)
    ap.add_argument("--nominal-blade-pitch", type=float, default=0.12)
    ap.add_argument("--swash-pitch-gain", type=float, default=8.0)
    ap.add_argument("--pose-topic", default="/model/isogrid_beam_x2_v3/pose")
    ap.add_argument("--imu-topic", default="/model/isogrid_beam_x2_v3/imu")
    ap.add_argument("--ki",type=float, default=10.0,help="altitude error tuning")
    ap.add_argument("--motor-topic", default="/model/isogrid_beam_x2_v3/command/motor_speed")
    ap.add_argument("--world", default="isogrid_ground_test")
    ap.add_argument("--kp", type=float, default=300.0, help="altitude proportional gain, N/m")
    ap.add_argument("--kd", type=float, default=475.0, help="vertical damping gain, N/(m/s)")
    # TODO: Add I term for roll and pitch to have a complete PID Controller, and add yaw from gz on the imu in gazebo
    ap.add_argument("--roll-kp", type=float, default=150.0)
    ap.add_argument("--roll-kd", type=float, default=300.0)
    ap.add_argument("--rolldeg", type=float, default=0.0, help="starting roll target")
    ap.add_argument("--pitch-kp", type=float, default=100.0)
    ap.add_argument("--pitch-kd", type=float, default=400.0)
    ap.add_argument("--pitchdeg", type=float, default=0.0, help="starting pitch target")
    ap.add_argument("--yaw-kp", type=float, default=20.0)
    ap.add_argument("--yaw-kd", type=float, default=25.0)
    ap.add_argument("--yawdeg", type=float, default=50.0, help="starting yaw target")
    ap.add_argument("--tilt-step", type=float, default=1.0, help="roll/pitch degrees per key press")
    ap.add_argument("--yaw-step", type=float, default=5.0, help="yaw degrees per key press")
    ap.add_argument("--max-tilt", type=float, default=10.0, help="roll/pitch target limit in degrees")
    ap.add_argument("--max-attitude-torque", type=float, default=250.0)
    # Swash tilt to torque 
    ap.add_argument("--swash-torque-gain", type=float, default=300.0)
    ap.add_argument("--rate", type=float, default=200.0, help="controller update rate in Hz")
    ap.add_argument("--rho",type=float, default=air_density["houston"], help="Air Density kg/m^3")
    args = ap.parse_args()

    mass = args.aircraft_mass_kg + args.payload_kg
    if mass <= 0 or args.thrust_coefficient <= 0 or args.max_rotor_speed <= 0 or args.rate <= 0 or args.swash_torque_gain <= 0 or args.nominal_blade_pitch <= 0 or args.swash_pitch_gain <= 0:
        ap.error("mass, thrust, speed, pitch, rate, and swash gains must be positive")
    rotor_speed = min(args.rotor_speed, args.max_rotor_speed)
    max_blade_pitch = 0.020 * args.swash_pitch_gain
    max_thrust = 2.0 * args.thrust_coefficient * rotor_speed**2 * max_blade_pitch / args.nominal_blade_pitch
    if mass * 9.81 > max_thrust:
        ap.error(f"configured rotor / swash cannot hover {mass:.2f} kg: max pitch-based thrust is {max_thrust:.1f} N")
    if mass * 9.81 > 0.88 * max_thrust:
        print("Warning: little collective-pitch headroom; altitude control may saturate.", file=sys.stderr)

    x_f = -0.470339 
    y_f = 0.0 
    z_f = 0.575

    # Rear Hub
    x_r = 0.470339 
    y_r = 0.0
    z_r = 0.670 

    wheel_base = x_r - x_f
    max_rotor_thrust = 0.5 * max_thrust

    folder = Path(__file__).resolve().parent
    source, binary = folder / "hover_bridge.cpp", folder / "hover_bridge"
    try:
        build_bridge(source, binary)
        bridge = subprocess.Popen(
            [str(binary), args.pose_topic, args.imu_topic, args.motor_topic, args.world],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=None,
            text=True, bufsize=1,
        )
    except (RuntimeError, FileNotFoundError) as exc:
        print(f"Controller startup error: {exc}", file=sys.stderr)
        return 2

    state = {"sample": None, "time": None}
    lock = threading.Lock()

    def read_bridge():
        for line in bridge.stdout:
            try:
                values = [float(v) for v in line.split()]
            except ValueError:
                continue
            if len(values) == 11:
                with lock:
                    state["sample"] = values
                    state["time"] = time.monotonic()

    threading.Thread(target=read_bridge, daemon=True).start()
    print(f"Waiting for pose and IMU ({args.imu_topic}) ...", flush=True)
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        with lock:
            ready = state["sample"] is not None
        if ready:
            break
        if bridge.poll() is not None:
            print("Gazebo Transport bridge exited. Check the world and topic types.", file=sys.stderr)
            return 2
        time.sleep(0.05)
    else:
        bridge.terminate()
        print("Pose or IMU messages did not arrive. Check the live topic types with `gz topic -i`.", file=sys.stderr)
        return 2

    dt_nominal = 1.0 / args.rate
    previous_z = None
    previous_time = None
    vz = roll_rate = pitch_rate = yaw_rate = 0.0
    def limit_tilt(deg):
        return max(-args.max_tilt, min(args.max_tilt, deg))
    target_roll = limit_tilt(args.rolldeg)    # targets are stored in degrees
    target_pitch = limit_tilt(args.pitchdeg)
    target_yaw = args.yawdeg
    rotor_speed_actual = 0.0
    orientation = (0.0, 0.0, 0.0, 1.0)
    last_report = 0.0
    integral = 0.0
    altitude_error = 0.0
    max_integral = 0.0
    target_thrust = 0.0 
    print(f"Altitude {args.altitude:.2f} m; mass {mass:.2f} kg; pitch-based lift at {rotor_speed:.1f} rad/s.", flush=True)
    print("Keys: W/S nose down/up, A/D roll left/right, Q/E yaw left/right, SPACE level, R reset", flush=True)
    keyboard = Keyboard()
    try:
        keyboard.__enter__()
        last_pose_time = None
        while True:
            cycle_start = time.monotonic()
            with lock:
                sample, sample_time = state["sample"], state["time"]
            if sample_time is None or cycle_start - sample_time > 1.0:
                raise RuntimeError("pose / IMU updates stopped; controller lost feedback")
            z, roll, pitch, yaw, gyro_x, gyro_y, gyro_z, qx, qy, qz, qw = sample
            orientation = (qx, qy, qz, qw)
            dt = dt_nominal if previous_time is None else max(0.005, min(0.5, cycle_start - previous_time))

            # Keyboard commands
            pressed = keyboard.keys()
            for key in pressed:
                if key == "w":
                    target_pitch = limit_tilt(target_pitch - args.tilt_step)
                elif key == "s":
                    target_pitch = limit_tilt(target_pitch + args.tilt_step)
                elif key == "d":
                    target_roll = limit_tilt(target_roll - args.tilt_step)
                elif key == "a":
                    target_roll = limit_tilt(target_roll + args.tilt_step)
                elif key == "q":
                    target_yaw = (target_yaw + args.yaw_step + 180.0) % 360.0 - 180.0
                elif key == "e":
                    target_yaw = (target_yaw - args.yaw_step + 180.0) % 360.0 - 180.0
                elif key == " ":
                    target_roll = target_pitch = 0.0
                elif key == "r":
                    target_roll = target_pitch = 0.0
                    target_yaw = args.yawdeg
            if any(k in "wsadqe r" for k in pressed):
                print(f"Target: roll={target_roll:+.1f} pitch={target_pitch:+.1f} yaw={target_yaw:+.1f} deg", flush=True)

            if previous_z is None:
                previous_z = z
                last_pose_time = sample_time
            # Low pass filter for vz 
            elif z != previous_z and sample_time > last_pose_time:
                dt_pose = max(0.001, min(0.5, sample_time - last_pose_time))
                alpha = dt_pose / (0.05 + dt_pose)
                vz_raw = (z - previous_z) / dt_pose
                vz_raw = max(-15.0, min(15.0, vz_raw))
                vz = (1.0 - alpha) * vz + alpha * vz_raw
                previous_z = z
                last_pose_time = sample_time

            #previous_z, previous_time = z, cycle_start
            previous_time = cycle_start

            alpha_gyro = dt / (0.015 + dt)
            roll_rate = (1 - alpha_gyro) * roll_rate + (alpha_gyro * gyro_x)
            pitch_rate = (1 - alpha_gyro) * pitch_rate + (alpha_gyro * gyro_y)
            yaw_rate = (1 - alpha_gyro) * yaw_rate + (alpha_gyro * gyro_z)

            # Integral term for PID 
            altitude_error = (args.altitude - z)

            # Integral clamping to prevent windup at start of hover
            if (target_thrust < max_thrust or altitude_error < 0) and args.ki > 0.0:
                integral += altitude_error * dt
                max_integral = (max_thrust - (mass * 9.81)) / args.ki
                max_integral = max(0.0,min(max_integral,(0.20 * mass * 9.81) / args.ki))
                integral = max(-max_integral,min(max_integral,integral))

            # Main PID Term
            target_thrust = mass * 9.81 + args.kp * altitude_error + args.ki * integral - args.kd * vz
            target_thrust = max(0.0, min(max_thrust, target_thrust))

            tau = 0.12 if rotor_speed > rotor_speed_actual else 0.35
            rotor_speed_actual += (rotor_speed - rotor_speed_actual) * (dt / (tau + dt))
            if rotor_speed_actual > 1.0:
                blade_pitch = target_thrust * args.nominal_blade_pitch / (2.0 * args.thrust_coefficient * rotor_speed_actual**2)
            else:
                blade_pitch = max_blade_pitch
            #blade_pitch = max(0.0, min(max_blade_pitch, blade_pitch))
            #collective = blade_pitch / args.swash_pitch_gain
            #applied_thrust = 2.0 * args.thrust_coefficient * rotor_speed_actual**2 * blade_pitch / args.nominal_blade_pitch    

            roll_error = target_roll - roll
            roll_torque = args.roll_kp * roll_error - args.roll_kd * roll_rate
            # roll_torque = max(-args.max_attitude_torque, min(args.max_attitude_torque, args.roll_kp * (math.radians(target_roll) - roll) - args.roll_kd * roll_rate))
            
            pitch_error = target_pitch - pitch
            pitch_torque = args.pitch_kp * pitch_error - args.pitch_kd * pitch_rate
            #pitch_torque = max(-args.max_attitude_torque, min(args.max_attitude_torque, args.pitch_kp * (math.radians(target_pitch) - pitch) - args.pitch_kd * pitch_rate))

            yaw_error = math.radians(target_yaw) - yaw
            yaw_error = math.atan2(math.sin(yaw_error), math.cos(yaw_error))  # shortest way round
            yaw_torque = max(-15.0, min(15.0, args.yaw_kp * yaw_error - args.yaw_kd * yaw_rate))

            #-------------------------------------------------------------
            # Swash plate mixing 
            fz_front = 0.5 * target_thrust + (pitch_torque / wheel_base)
            fz_rear = 0.5 * target_thrust - (pitch_torque / wheel_base)
            fz_front = max(0.0,min(max_rotor_thrust,fz_front))
            fz_rear = max(0.0,min(max_rotor_thrust,fz_rear))

            fy_front = (-roll_torque / (2.0 * z_f)) - (yaw_torque / wheel_base)
            fy_rear = (-roll_torque / (2.0 * z_r)) + (yaw_torque / wheel_base)

            fx_front = 0.0
            fx_rear = 0.0

            blade_pitch_r = fz_rear * args.nominal_blade_pitch / (args.thrust_coefficient * args.rho * rotor_disk_area * rotor_speed_actual**2)
            blade_pitch_f = fz_front * args.nominal_blade_pitch / (args.thrust_coefficient * args.rho * rotor_disk_area * rotor_speed_actual**2)
            blade_pitch_f = max(0.0,min(max_blade_pitch,blade_pitch_f))
            blade_pitch_r = max(0.0,min(max_blade_pitch,blade_pitch_r))


            # TODO: Add air density args.thrust_coefficient * (density(rho) * A(area of rotor disk)) * rotor_speed_actual**2 * blade_pitch_i / args.nominal_blade_pitch
            
            # With air density 
            applied_fz_r = args.thrust_coefficient * args.rho * rotor_disk_area * rotor_speed_actual**2 * blade_pitch_r / args.nominal_blade_pitch
            applied_fz_f = args.thrust_coefficient * args.rho * rotor_disk_area * rotor_speed_actual**2 * blade_pitch_f / args.nominal_blade_pitch

            # Without air density 
            #applied_fz_r = args.thrust_coefficient * rotor_speed_actual**2 * blade_pitch_r / args.nominal_blade_pitch
            #applied_fz_f = args.thrust_coefficient * rotor_speed_actual**2 * blade_pitch_f / args.nominal_blade_pitch

            roll_swash_f = max(-0.2, min(0.2, math.atan2(fy_front,max(1.0,fz_front))))
            roll_swash_r = max(-0.2, min(0.2, math.atan2(fy_rear,max(1.0,fz_rear))))

            # Swash mixing collective calculations
            blade_pitch = 0.5 * (blade_pitch_f + blade_pitch_r)
            collective = blade_pitch / args.swash_pitch_gain
            roll_swash = 0.5 * (roll_swash_f + roll_swash_r)
            pitch_swash = 0.0

            applied_fy_r = applied_fz_r * math.tan(roll_swash_r)
            applied_fy_f = applied_fz_f * math.tan(roll_swash_f)

            fx_body = 0.0
            fy_body = applied_fy_f + applied_fy_r
            fz_body = applied_fz_f + applied_fz_r

            tx_body = -z_f * applied_fy_f - z_r * applied_fy_r 
            ty_body = -x_f * applied_fz_f - x_r * applied_fz_r
            tz_body = x_f * applied_fy_f + x_r * applied_fy_r
            #-------------------------------------------------------------


            #------------------------------------------------------------------------------------------
            # Normal Forces 
            #force = rotate_body_vector((0.0, 0.0, applied_thrust), orientation)
            #torque = rotate_body_vector((roll_torque, pitch_torque, 0.0), orientation)
            #command = (rotor_speed, *force, *torque, collective, roll_swash, pitch_swash, blade_pitch)
            #------------------------------------------------------------------------------------------


            #------------------------------------------------------------------------------------------
            # Swash mixing forces
            force = rotate_body_vector((fx_body,fy_body,fz_body),orientation)
            torque = rotate_body_vector((tx_body,ty_body,tz_body),orientation)
            command = (rotor_speed, *force, *torque, collective, roll_swash, pitch_swash, blade_pitch)
            bridge.stdin.write(" ".join(f"{v:.8f}" for v in command) + "\n")
            bridge.stdin.flush()
            #------------------------------------------------------------------------------------------


            if cycle_start - last_report >= 1.0:
                print(f"z={z:5.2f} m vz={vz:+5.2f} m/s targetT={target_thrust:6.1f} N yaw={math.degrees(yaw):+5.1f} deg roll={math.degrees(roll):+5.1f} deg pitch={math.degrees(pitch):+5.1f} deg", flush=True)
                last_report = cycle_start
            time.sleep(max(0.0, dt_nominal - (time.monotonic() - cycle_start)))
    except KeyboardInterrupt:
        print("\nStopping feedback and clearing simulated thrust. Stop Gazebo or land first.")
    except (RuntimeError, BrokenPipeError) as exc:
        print(f"Controller error: {exc}", file=sys.stderr)
        return 2
    finally:
        keyboard.__exit__()
        if bridge.poll() is None:
            try:
                bridge.stdin.write("0 0 0 0 0 0 0 0 0 0 0\n")
                bridge.stdin.flush()
                bridge.stdin.close()
                bridge.wait(timeout=2.0)
            except (BrokenPipeError, subprocess.TimeoutExpired):
                bridge.terminate()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
