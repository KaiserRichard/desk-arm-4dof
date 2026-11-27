#!/usr/bin/python3
"""Reproduce the stock idle launch with independently observed exits."""
import argparse
import asyncio
import importlib.util
import json
import os
from pathlib import Path
import time

from launch import EventHandler, LaunchDescription, LaunchService
from launch.actions import EmitEvent, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit, OnProcessIO, OnProcessStart
from launch.events import Shutdown, matches_action
from launch.events.process import ShutdownProcess, SignalProcess


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("receipt", type=Path)
    parser.add_argument("--ordered", action="store_true")
    parser.add_argument("--loader-log", type=Path)
    parser.add_argument("--preload", type=Path)
    parser.add_argument("--tty", action="store_true")
    parser.add_argument("--pidfd-watcher", action="store_true")
    args = parser.parse_args()
    path = Path(__file__).resolve().parents[1] / "src/arm4_bringup/launch/demo.launch.py"
    spec = importlib.util.spec_from_file_location("baseline", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    additional_env = {}
    if args.loader_log:
        additional_env.update(LD_DEBUG="files", LD_DEBUG_OUTPUT=str(args.loader_log.resolve()))
    if args.preload:
        additional_env["LD_PRELOAD"] = str(args.preload.resolve())
    publisher, control, move_group = module.mock_nodes(additional_env)
    from launch_ros.actions import Node
    spawner = Node(package="controller_manager", executable="spawner", output="screen",
                   emulate_tty=args.tty,
                   arguments=["joint_state_broadcaster", "arm_controller", "--activate-as-group",
                              "--controller-manager-timeout", "12", "--service-call-timeout", "12"])
    names = {publisher: "publisher", control: "control", move_group: "move_group", spawner: "spawner"}
    start = time.monotonic()
    children = {name: {} for name in names.values()}
    descriptors = {}
    signals = []
    ready = {"spawner": False, "move_group": False, "stop_requested": False}
    deadline = {"expired": False}
    stdout = bytearray()
    stop_order = [move_group, control, publisher]

    def stop(action):
        return EmitEvent(event=ShutdownProcess(process_matcher=matches_action(action)))

    def maybe_stop():
        if ready["spawner"] and ready["move_group"] and not ready["stop_requested"]:
            ready["stop_requested"] = True
            return [stop(move_group) if args.ordered else EmitEvent(event=Shutdown(reason="activated idle"))]

    def on_start(event, _context):
        row = children[names[event.action]]
        row["pid [COMPUTED]"] = event.pid
        fd = os.pidfd_open(event.pid)
        descriptors[event.action] = fd
        loop = asyncio.get_running_loop()

        def kernel_exit():
            row["pidfd_ready_s [COMPUTED]"] = time.monotonic() - start
            row["transport_at_pidfd_ready [COMPUTED]"] = event.action.return_code
            loop.remove_reader(fd)

        loop.add_reader(fd, kernel_exit)

    def on_exit(event, _context):
        row = children[names[event.action]]
        row["event_exit_s [COMPUTED]"] = time.monotonic() - start
        row["exit_code [COMPUTED]"] = event.returncode
        if event.action == spawner:
            ready["spawner"] = event.returncode == 0
            return maybe_stop()
        if args.ordered and ready["stop_requested"]:
            next_index = stop_order.index(event.action) + 1
            if next_index < len(stop_order):
                return [stop(stop_order[next_index])]
            return [EmitEvent(event=Shutdown(reason="ordered idle stop completed"))]

    def on_move_output(event):
        if not ready["move_group"]:
            stdout.extend(event.text)
            if b"You can start planning now!" in stdout:
                ready["move_group"] = True
                return maybe_stop()

    def on_signal(event, _context):
        for action, name in names.items():
            if event.process_matcher(action):
                signals.append({"component": name, "signal": event.signal_name,
                                "at_s [COMPUTED]": time.monotonic() - start})

    def on_deadline(_context):
        deadline["expired"] = True
        return [EmitEvent(event=Shutdown(reason="idle probe deadline (failure)"))]

    from launch.actions import OpaqueFunction
    if args.pidfd_watcher:
        asyncio.set_child_watcher(asyncio.PidfdChildWatcher())
    service = LaunchService()
    service.include_launch_description(LaunchDescription([
        RegisterEventHandler(OnProcessStart(on_start=on_start)),
        RegisterEventHandler(OnProcessExit(on_exit=on_exit)),
        RegisterEventHandler(OnProcessIO(target_action=move_group, on_stdout=on_move_output,
                                        on_stderr=on_move_output)),
        RegisterEventHandler(EventHandler(matcher=lambda event: isinstance(event, SignalProcess),
                                          entities=[OpaqueFunction(function=lambda context: on_signal(
                                              context.locals.event, context))])),
        publisher, control, move_group, spawner,
        TimerAction(period=25.0, actions=[OpaqueFunction(function=on_deadline)]),
    ]))
    result = service.run()
    for action, row in ((action, children[name]) for action, name in names.items()):
        row["final_transport_exit [COMPUTED]"] = action.return_code
        if action in descriptors:
            os.close(descriptors[action])
    clean = (result == 0 and all(ready.values()) and not deadline["expired"] and
             all(row.get("exit_code [COMPUTED]") == row["final_transport_exit [COMPUTED]"] == 0
                 for row in children.values()) and
             all(item["signal"] == "SIGINT" for item in signals))
    args.receipt.write_text(json.dumps({"children": children, "signals": signals, "ready": ready,
                                        "deadline": deadline, "ordered": args.ordered,
                                        "launch_exit [COMPUTED]": result, "clean": clean}, indent=2) + "\n")
    print(f"IDLE_PROBE clean={clean} exits={[action.return_code for action in names]} [COMPUTED]")
    return 0 if clean else 1


if __name__ == "__main__":
    raise SystemExit(main())
