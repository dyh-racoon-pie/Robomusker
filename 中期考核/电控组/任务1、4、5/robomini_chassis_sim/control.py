#!/usr/bin/env python3
"""Gazebo Harmonic command-line demo; no ROS2 / third-party Python packages required."""
import argparse
import math
import shutil
import subprocess
import time

TOPIC = "/model/pickup_chassis/cmd_vel"
RADIUS = 0.04
A = (0.20 + 0.25) / 2
MOVEMENTS = {
    "w": ("FORWARD", 1, 0, 0),
    "s": ("BACKWARD", -1, 0, 0),
    "a": ("LEFT", 0, 1, 0),
    "d": ("RIGHT", 0, -1, 0),
    "q": ("TURN LEFT", 0, 0, 1),
    "e": ("TURN RIGHT", 0, 0, -1),
    "x": ("STOP", 0, 0, 0),
}

def target_rpm(vx, vy, wz):
    """X roller convention; +x forward; +y left; +wz counterclockwise."""
    return [w / RADIUS * 60 / (2 * math.pi) for w in
            (vx - vy - A*wz, vx + vy + A*wz, vx + vy - A*wz, vx - vy + A*wz)]

def publish(vx, vy, wz):
    payload = f"linear: {{x: {vx} y: {vy} z: 0}} angular: {{x: 0 y: 0 z: {wz}}}"
    subprocess.run(["gz", "topic", "-t", TOPIC, "-m", "gz.msgs.Twist", "-p", payload],
                   check=True, timeout=8)

def run_command(key, speed, seconds):
    label,x,y,z=MOVEMENTS[key]
    vx,vy,wz=x*speed,y*speed,z*min(speed/A,1.2)
    rpms=target_rpm(vx,vy,wz)
    print(f"{label:10s}  v_x={vx:+.2f}  v_y={vy:+.2f}  w_z={wz:+.2f} "
          f"| Target RPM FL={rpms[0]:+.1f} FR={rpms[1]:+.1f} RL={rpms[2]:+.1f} RR={rpms[3]:+.1f}", flush=True)
    publish(vx,vy,wz)
    if key != "x":
        try:
            time.sleep(seconds)
        finally:
            publish(0,0,0)

def self_test():
    values=target_rpm(.4,0,0)
    assert all(v > 0 for v in values)
    assert all(v < 0 for v in target_rpm(-.4,0,0))
    assert [v>0 for v in target_rpm(0,.4,0)] == [False,True,True,False]
    assert [v>0 for v in target_rpm(0,0,1)] == [False,True,False,True]
    assert target_rpm(0,0,0) == [0,0,0,0]
    print("Kinematics unit checks: PASS (not a Gazebo runtime test).")

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--demo", action="store_true", help="Run all six motions and stop between them")
    p.add_argument("--self-test", action="store_true", help="Verify kinematics without Gazebo")
    p.add_argument("--speed", type=float, default=.32)
    p.add_argument("--seconds", type=float, default=2.0)
    args=p.parse_args()
    if args.self_test:
        self_test()
        return
    if not (0 < args.speed <= .6 and 0 < args.seconds <= 6):
        p.error("speed must be (0, .6] and seconds must be (0, 6]")
    if not shutil.which("gz"):
        p.error("gz not found; install Gazebo Harmonic first, see README.")
    print("Start Gazebo first. W/S: forward/back  A/D: left/right  Q/E: turn  X: stop  exit: quit")
    print("Target RPM values below are commanded values, not measured joint feedback.")
    try:
        if args.demo:
            for key in "wsadqe":
                run_command(key,args.speed,args.seconds)
                time.sleep(.8)
        else:
            while True:
                key=input("Command + Enter > ").strip().lower()
                if key=="exit": break
                if key not in MOVEMENTS:
                    print("Use W S A D Q E X, or exit.")
                    continue
                run_command(key,args.speed,args.seconds)
    except (KeyboardInterrupt,EOFError):
        pass
    finally:
        try: publish(0,0,0)
        except (subprocess.SubprocessError,OSError): pass
if __name__=="__main__":
    main()
