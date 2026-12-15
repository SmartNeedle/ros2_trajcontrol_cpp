#!/usr/bin/env python3
"""Loads the trajcontrol controller into the robot's controller manager, and unloads it when stopped.

Used by trajcontrol.launch.py. The controller is loaded inactive by the controller_manager spawner (with
its parameter file and --controller-ros-args): the robot's own position controller keeps the joints until
the insertion needs them. The spawner's --unload-on-kill is not enough here: it leaves an inactive
controller loaded, and it unloads an active one without giving the joints back. So this node:
  - at start, unloads a trajcontrol left from an earlier run (it would be reused with its old parameters),
    then runs the spawner;
  - when stopped (Ctrl+C, or the launch stopping), gives the joints back to the controller that trajcontrol
    replaced if it is active, then unloads it.

Arguments: --controller-manager NAME --restore-controller NAME [spawner arguments ...]
"""
import argparse
import signal
import subprocess
import sys
import time

import rclpy
from controller_manager.controller_manager_services import (
    ServiceNotFoundError, list_controllers, switch_controllers, unload_controller)
from controller_manager_msgs.srv import SwitchController
from rclpy.signals import SignalHandlerOptions

CONTROLLER = "trajcontrol"


def controller_states(node, manager, timeout):
    return {c.name: c for c in list_controllers(node, manager, service_timeout=timeout).controller}


def release(node, manager, restore, timeout):
    """Gives the joints back (if trajcontrol is active) and unloads trajcontrol, if it is loaded."""
    logger = node.get_logger()
    controllers = controller_states(node, manager, timeout)
    if CONTROLLER not in controllers:
        return
    if controllers[CONTROLLER].state == "active":
        # The controllers that need the joints trajcontrol holds: restore_controller if it is one of them
        joints = set(controllers[CONTROLLER].claimed_interfaces)
        waiting = [c.name for c in controllers.values()
                   if c.name != CONTROLLER and c.state == "inactive" and joints & set(c.required_command_interfaces)]
        activate = [restore] if restore in waiting else waiting[:1]
        result = switch_controllers(node, manager, [CONTROLLER], activate, SwitchController.Request.STRICT, True, 5.0)
        if result.ok:
            logger.info(f"Gave the joints back to {', '.join(activate) or 'no controller'}")
        else:
            logger.error(f"Could not switch from {CONTROLLER} to {activate}: unloading it anyway")
            switch_controllers(node, manager, [CONTROLLER], [], SwitchController.Request.BEST_EFFORT, True, 5.0)
    if unload_controller(node, manager, CONTROLLER).ok:
        logger.info(f"Unloaded {CONTROLLER}")
    else:
        logger.error(f"Could not unload {CONTROLLER}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--controller-manager", default="/controller_manager")
    parser.add_argument("--restore-controller", default="position_controller",
                        help="Controller to give the joints back to when trajcontrol stops while active")
    args, spawner_args = parser.parse_known_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    # Without rclpy's signal handlers, which would shut rclpy down before the cleanup's service calls.
    # A stop arrives as KeyboardInterrupt (SIGINT) or SystemExit (SIGTERM).
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("trajcontrol_loader")
    try:
        # A leftover from an earlier run. The robot may still be starting: wait for its controller manager.
        release(node, args.controller_manager, args.restore_controller, timeout=10.0)
        spawner = subprocess.run(["ros2", "run", "controller_manager", "spawner", CONTROLLER,
                                  "--controller-manager", args.controller_manager, "--inactive", *spawner_args])
        if spawner.returncode != 0:
            node.get_logger().error("The spawner could not load trajcontrol")
            return 1
        node.get_logger().info(f"{CONTROLLER} is loaded (inactive). Stop this to unload it.")
        # Nothing to spin (no callbacks): wait in Python, where the stop signals arrive
        while True:
            time.sleep(1.0)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        # A stop is often sent twice (to the process group, and again by launch): ignore the rest
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            # Briefly: if the robot has stopped too, there is nothing to clean up
            release(node, args.controller_manager, args.restore_controller, timeout=2.0)
        except ServiceNotFoundError:
            print("trajcontrol_loader: the robot's controller manager is gone: nothing to unload", file=sys.stderr)
        except Exception as error:  # noqa: B902 - stopping: report and leave
            print(f"trajcontrol_loader: cleanup failed: {error!r}", file=sys.stderr)
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
