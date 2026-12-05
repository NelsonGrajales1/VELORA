"""Ejecuta el puente y el controlador ROS 2 en procesos separados."""

import argparse
import math
import signal
import subprocess
import sys
import time


def stop(process):
    if process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=3)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--level", type=int, choices=range(1, 6), default=5)
    parser.add_argument("--maze-size", type=int, help="tamaño de una cuadrícula procedural")
    parser.add_argument("--split", choices=("train", "val", "test"), default="val")
    parser.add_argument("--seed", type=int)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--model")
    parser.add_argument("--vecnormalize")
    args = parser.parse_args()
    if bool(args.model) != bool(args.vecnormalize):
        parser.error("--model y --vecnormalize se requieren juntos")
    if not args.model and args.level not in (4, 5):
        parser.error("Para los niveles 1–3 hay que seleccionar un modelo PPO.")
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed debe ser positiva y finita")
    if args.maze_size is not None and (args.level not in (4, 5) or args.maze_size < 2):
        parser.error("--maze-size requiere un nivel procedural (4 o 5) y un tamaño de al menos 2")
    controller = [sys.executable, "-m", "ros_velora.controller", "--level", str(args.level)]
    bridge = [
        sys.executable, "-m", "ros_velora.bridge", "--level", str(args.level),
        "--split", args.split, "--speed", str(args.speed),
    ]
    if args.model:
        controller.extend(["--model", args.model, "--vecnormalize", args.vecnormalize])
    if args.maze_size is not None:
        for command in (controller, bridge):
            command.extend(["--maze-size", str(args.maze_size)])
    if args.seed is not None:
        bridge.extend(["--seed", str(args.seed)])
    if args.gui:
        bridge.append("--gui")
    processes = []
    try:
        processes.append(subprocess.Popen(controller))
        processes.append(subprocess.Popen(bridge))
        while True:
            controller_status, bridge_status = (child.poll() for child in processes)
            if bridge_status is not None:
                return bridge_status
            if controller_status is not None:
                return controller_status or 1
            time.sleep(0.05)
    except KeyboardInterrupt:
        return 130
    finally:
        for child in reversed(processes):
            stop(child)


if __name__ == "__main__":
    raise SystemExit(main())
