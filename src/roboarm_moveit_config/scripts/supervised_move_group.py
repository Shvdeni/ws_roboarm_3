#!/usr/bin/env python3
import os
import signal
import subprocess
import sys
import time


child = None
shutting_down = False


def stop_child(signum, _frame):
    global shutting_down
    shutting_down = True
    if child is not None and child.poll() is None:
        child.kill()


def main():
    global child
    signal.signal(signal.SIGINT, stop_child)
    signal.signal(signal.SIGTERM, stop_child)

    command = ["/opt/ros/jazzy/lib/moveit_ros_move_group/move_group", *sys.argv[1:]]
    child = subprocess.Popen(command)

    while child.poll() is None:
        time.sleep(0.1)

    if shutting_down:
        return 0
    return child.returncode


if __name__ == "__main__":
    sys.exit(main())
