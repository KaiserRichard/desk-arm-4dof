"""Tick-sampled acceptance evidence; never feeds evaluator truth into control."""
import numpy as np

from arm4.model import JOINT_NAMES


def by_joint(vector):
    return dict(zip(JOINT_NAMES, map(float, vector)))


class Trace:
    def __init__(self):
        self.samples = []
        self.commands = []
        self.boundaries = []

    def sample(self, phase, error, measured_margin, planned_margin, actual_payload):
        self.samples.append((phase, error, measured_margin, planned_margin, actual_payload))

    def command(self, phase, raw, command, applied, payload_command, event=None):
        self.commands.append((phase, raw, command, applied))
        if event is not None:
            self.boundaries.append(dict(event=event, tick=len(self.samples) - 1, phase=phase,
                                        actual_payload_before_kg=self.samples[-1][-1],
                                        scheduled_model_payload_kg=payload_command,
                                        raw_nm=by_joint(raw), command_nm=by_joint(command),
                                        applied_nm=None if applied is None else by_joint(applied)))

    def summarize(self, trial):
        result = dict(trial=trial, scored_samples=len(self.samples), phases={}, switches=self.boundaries)
        if not self.samples:
            return result
        phase, error, measured, planned, mass = zip(*self.samples)
        error = np.asarray(error)
        tick, axis = np.unravel_index(error.argmax(), error.shape)
        result.update(peak=dict(tick=int(tick), phase=phase[tick], joint=JOINT_NAMES[axis],
                                actual_payload_kg=mass[tick], error_mrad=float(error[tick, axis] * 1000)),
                      measured_joint_margin_rad=min(measured), planned_joint_margin_rad=min(planned))
        for label in dict.fromkeys(phase):
            commands = [row for row in self.commands if row[0] == label]
            result["phases"][label] = dict(scored_samples=phase.count(label),
                                          max_mrad=by_joint(error[np.asarray(phase) == label].max(axis=0) * 1000),
                                          **torque_summary(commands))
        return result


def torque_summary(commands):
    if not commands:
        return dict(command_samples=0, applied_samples=0)
    raw, limited = (np.asarray([row[column] for row in commands]) for column in (1, 2))
    applied = np.asarray([row[3] for row in commands if row[3] is not None]).reshape(-1, len(JOINT_NAMES))
    clipped = raw != limited
    return dict(command_samples=len(raw), applied_samples=len(applied), clipped_ticks=int(np.any(clipped, axis=1).sum()),
                clipped_ticks_per_joint=by_joint(clipped.sum(axis=0)), peak_raw_nm=by_joint(abs(raw).max(axis=0)),
                peak_command_nm=by_joint(abs(limited).max(axis=0)),
                peak_applied_nm=by_joint(abs(applied).max(axis=0)) if len(applied) else None,
                max_command_applied_delta_nm=by_joint(abs(limited[:len(applied)] - applied).max(axis=0))
                if len(applied) else None)
