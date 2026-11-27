#!/usr/bin/env python3
"""Safety check of the C++ relay's `deactivate` against test/fake_cm.py: the controller must go off, and come back
on a normal end, SIGINT, SIGTERM and the max_duration guard. Exit 0 if every case behaves.

  ROS_DOMAIN_ID=84 python3 test/fake_cm.py &  ROS_DOMAIN_ID=84 python3 test/cpp_restore_check.py
"""
import signal
import subprocess
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListControllers


def state(node, cli):
    fut = cli.call_async(ListControllers.Request())
    rclpy.spin_until_future_complete(node, fut, timeout_sec=3)
    return {c.name: c.state for c in fut.result().controller}["arm_controller"]


def wait_for(node, cli, want, timeout=15):
    end = time.time() + timeout
    while time.time() < end:
        if state(node, cli) == want:
            return True
        time.sleep(0.2)
    return False


def relay(fault, **params):
    p = ["-p", f"faults:=['{fault}']", "-p", "source:=/joint_states_raw", "-p", "linger:=0.5"]
    for k, v in params.items():
        p += ["-p", f"{k}:={v}"]
    # the binary itself, not `ros2 run`, so the signal reaches the relay
    prefix = subprocess.check_output(["ros2", "pkg", "prefix", "armchaos_cpp"], text=True).strip()
    return subprocess.Popen([prefix + "/lib/armchaos_cpp/armchaos_fast", "--ros-args"] + p, stdout=subprocess.DEVNULL)


def main():
    rclpy.init()
    node = rclpy.create_node("cpp_restore_check")
    cli = node.create_client(ListControllers, "/controller_manager/list_controllers")
    if not cli.wait_for_service(timeout_sec=10):
        print("start test/fake_cm.py first (same ROS_DOMAIN_ID)")
        return 2
    results = []

    def check(name, ok):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name}")

    for sig, code in ((signal.SIGINT, 130), (signal.SIGTERM, 143)):
        p = relay("1,60,deactivate,controller=arm_controller")
        off = wait_for(node, cli, "inactive")
        p.send_signal(sig)
        rc = p.wait(40)
        check(f"{sig.name}: off, then restored, exit {rc}", off and wait_for(node, cli, "active", 3) and rc == code)
    p = relay("1,3600,deactivate,controller=arm_controller", max_duration=6.0)
    off = wait_for(node, cli, "inactive")
    rc = p.wait(40)
    check(f"max_duration guard: stopped itself, restored, exit {rc}", off and rc == 0 and wait_for(node, cli, "active", 3))
    p = relay("1,3,deactivate,controller=arm_controller")
    off = wait_for(node, cli, "inactive")
    rc = p.wait(40)
    check(f"normal run: restored when the fault ends, exit {rc}", off and rc == 0 and state(node, cli) == "active")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
