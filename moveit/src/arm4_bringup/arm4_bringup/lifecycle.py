"""Watch process exits and stop the mock stack in dependency order."""
import asyncio
import json
import os
import select
import time

from launch import EventHandler
from launch.actions import EmitEvent, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit, OnProcessIO, OnProcessStart, OnShutdown
from launch.events import Shutdown, matches_action
from launch.events.process import ShutdownProcess, SignalProcess

STOP_ORDER = ("move_group", "controller_manager", "robot_state_publisher")
ACTIVATED = b"Configured and activated all the parsed controllers list : ['joint_state_broadcaster', 'arm_controller']"
PLANNING_READY = b"You can start planning now!"


def use_pidfd_watcher(_context):
    watcher = asyncio.PidfdChildWatcher()
    asyncio.set_child_watcher(watcher)
    watcher.attach_loop(asyncio.get_running_loop())


def exit_errors(children, signals):
    errors = []
    for name, child in children.items():
        if (child.get("event_exit_code [COMPUTED]") != 0 or
                child.get("transport_exit_code [COMPUTED]") != 0 or
                "kernel_exit_s [COMPUTED]" not in child):
            errors.append(f"{name}: missing or abnormal exit: {child}")
    expected = [(name, "SIGINT") for name in STOP_ORDER]
    actual = [(item["component"], item["signal"]) for item in signals]
    if actual != expected:
        errors.append(f"Unexpected signal sequence: {actual}")
    return errors


class Lifecycle:
    def __init__(self, components, output, trials):
        self.components = components
        self.names = {action: name for name, action in components.items()}
        self.output = output
        self.children = {name: {} for name in components}
        self.signals = []
        self.descriptors = {}
        self.start = time.monotonic()
        self.pending = None
        self.stop_complete = False
        self.failure = None
        self.checks = {"activated": False, "planning_ready": False}
        self.markers = {"spawner": ACTIVATED, "move_group": PLANNING_READY}
        self.buffers = {}
        if trials:
            self.checks["demo_completed"] = False
            self.markers["demo"] = f"MOCK_CYCLES_OK {trials} [COMPUTED]".encode()
        self.marker_checks = dict(spawner="activated", move_group="planning_ready", demo="demo_completed")
        self.deadline = TimerAction(period=230.0 if trials else 25.0,
                                    actions=[OpaqueFunction(function=self.on_deadline)])

    def actions(self):
        return [OpaqueFunction(function=use_pidfd_watcher),
                RegisterEventHandler(OnProcessStart(on_start=self.on_start)),
                RegisterEventHandler(OnProcessExit(on_exit=self.on_exit)),
                RegisterEventHandler(OnProcessIO(on_stdout=self.on_output, on_stderr=self.on_output)),
                RegisterEventHandler(OnShutdown(on_shutdown=self.on_shutdown)),
                RegisterEventHandler(EventHandler(matcher=lambda event: isinstance(event, SignalProcess),
                    entities=[OpaqueFunction(function=self.on_signal)])), self.deadline]

    def elapsed(self):
        return time.monotonic() - self.start

    def receive_kernel_exit(self, name):
        loop, descriptor = self.descriptors.pop(name)
        loop.remove_reader(descriptor)
        os.close(descriptor)
        self.children[name]["kernel_exit_s [COMPUTED]"] = self.elapsed()

    def on_start(self, event, _context):
        name = self.names.get(event.action)
        if name is None:
            return
        self.children[name]["pid [COMPUTED]"] = event.pid
        loop = asyncio.get_running_loop()
        descriptor = os.pidfd_open(event.pid)
        self.descriptors[name] = (loop, descriptor)
        loop.add_reader(descriptor, self.receive_kernel_exit, name)

    def on_output(self, event):
        name = self.names.get(event.action)
        marker = self.markers.get(name)
        if marker is None:
            return
        key = self.marker_checks[name]
        if self.checks[key]:
            return
        buffer_key = (name, event.from_stdout)
        data = self.buffers.get(buffer_key, b"") + event.text
        self.buffers[buffer_key] = data[-len(marker):]
        if marker in data:
            self.checks[key] = True
            if "demo" not in self.components and self.exited_cleanly("spawner") and all(self.checks.values()):
                return self.stop(STOP_ORDER[0])

    def exited_cleanly(self, name):
        return self.children[name].get("event_exit_code [COMPUTED]") == 0

    def stop(self, name):
        self.pending = name
        return [EmitEvent(event=ShutdownProcess(process_matcher=matches_action(self.components[name])))]

    def abort(self, reason):
        self.failure = self.failure or reason
        return [EmitEvent(event=Shutdown(reason=reason))]

    def on_deadline(self, _context):
        return self.abort("Mock lifecycle deadline expired")

    def on_exit(self, event, context):
        name = self.names.get(event.action)
        if name is None:
            return
        if name in self.descriptors:
            _, descriptor = self.descriptors[name]
            poller = select.poll()
            poller.register(descriptor, select.POLLIN)
            if poller.poll(0):
                self.receive_kernel_exit(name)
        self.children[name].update({"event_exit_code [COMPUTED]": event.returncode,
                                    "transport_exit_code [COMPUTED]": event.action.return_code,
                                    "event_exit_s [COMPUTED]": self.elapsed()})
        followups = None
        if not context.is_shutdown:
            if name == "spawner" and self.exited_cleanly(name) and self.checks["activated"]:
                if "demo" in self.components:
                    followups = [self.components["demo"]]
                elif self.checks["planning_ready"] and self.pending is None:
                    followups = self.stop(STOP_ORDER[0])
            elif name == "demo" and self.exited_cleanly(name) and self.checks["demo_completed"]:
                followups = self.stop(STOP_ORDER[0])
            elif name == self.pending:
                next_index = STOP_ORDER.index(name) + 1
                if next_index == len(STOP_ORDER):
                    self.stop_complete = True
                    self.deadline.cancel()
                else:
                    followups = self.stop(STOP_ORDER[next_index])
            else:
                followups = self.abort(f"{name} exited before its lifecycle gate (code {event.returncode})")
        self.write_receipt()
        return followups

    def on_signal(self, context):
        event = context.locals.event
        self.signals.extend({"component": name, "signal": event.signal_name, "at_s [COMPUTED]": self.elapsed()}
                            for name, action in self.components.items() if event.process_matcher(action))
        self.write_receipt()

    def on_shutdown(self, _event, _context):
        self.write_receipt()

    def write_receipt(self):
        errors = exit_errors(self.children, self.signals)
        receipt = dict(children=self.children, signals=self.signals, checks=self.checks,
                       ordered_stop_completed=self.stop_complete, failure=self.failure, errors=errors,
                       clean=not errors and not self.failure and self.stop_complete and all(self.checks.values()))
        self.output.mkdir(parents=True, exist_ok=True)
        path = self.output / "component_exits.json"
        temp = path.with_suffix(".tmp")
        temp.write_text(json.dumps(receipt, indent=2) + "\n")
        temp.replace(path)
