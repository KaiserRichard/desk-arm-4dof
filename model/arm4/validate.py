"""Record reproducible geometry errors, input hashes and small sizing sensitivities."""
import csv
import hashlib
import json
from pathlib import Path
import time

import mujoco
import numpy as np

from .kin import fk, ik, jacobian
from .model import LIMITS, ROOT, load_model, mass_report
from .sizing import MOVES, move_peak, static_peak


def run():
    start = time.perf_counter()
    model = load_model()
    data = mujoco.MjData(model)
    site = model.site("tool").id
    rng = np.random.default_rng(11025)
    errors = dict(fk_site_max_m=0.0, ik_roundtrip_max_pose_error=0.0,
                  jacobian_site_max_m_per_rad=0.0)
    for q in rng.uniform(LIMITS[:, 0], LIMITS[:, 1], (1000, 4)):
        data.qpos[:] = q
        mujoco.mj_forward(model, data)
        errors["fk_site_max_m"] = max(errors["fk_site_max_m"],
            float(np.max(np.abs(fk(q)[:3]-data.site_xpos[site]))))
        for solution in ik(fk(q)):
            errors["ik_roundtrip_max_pose_error"] = max(
                errors["ik_roundtrip_max_pose_error"],
                float(np.max(np.abs(fk(solution)-fk(q)))))
        jp = np.zeros((3, 4))
        mujoco.mj_jacSite(model, data, jp, None, site)
        errors["jacobian_site_max_m_per_rad"] = max(
            errors["jacobian_site_max_m_per_rad"],
            float(np.max(np.abs(jp-jacobian(q)[:3]))))

    sensitivities = []
    for material, ratio in (("pla", 6), ("pla", 8), ("pla", 10),
                            ("petg", 8), ("aluminium", 8)):
        model = load_model(1.0, material, armature_scale=(ratio/8)**2)
        static = static_peak(model)
        dynamic = np.max([move_peak(model, m, 401)[0] for m in MOVES], axis=0)
        for j, name in enumerate(("base_yaw", "shoulder_pitch", "elbow_pitch", "wrist_pitch")):
            sensitivities.append(dict(material_ASSUMED=material,
                rotor_ratio_ASSUMED=ratio, payload_kg=1.0, joint=name,
                moving_mass_without_payload_kg=mass_report(material)["moving_mass_excluding_payload_kg"],
                static_Nm=float(static[j]), dynamic_Nm=float(dynamic[j]),
                design_1p5_Nm=float(1.5*max(static[j], dynamic[j])), status="COMPUTED"))
    with (ROOT/"results/model_sensitivity.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=sensitivities[0])
        writer.writeheader()
        writer.writerows(sensitivities)
    workspace = ROOT.parent
    inputs = list((workspace/"ref").glob("*")) + [
        ROOT/"arm4.xml", ROOT/"kin.py", ROOT/"model.py", ROOT/"sizing.py",
        ROOT/"trade.py", ROOT/"validate.py", *sorted((workspace/"tests").glob("*.py"))]
    record = dict(status="COMPUTED", mujoco_version=mujoco.__version__, seed=11025,
        states=1000, **errors, wall_time_s=time.perf_counter()-start,
        hash_algorithm="sha256", inputs={
            str(p.relative_to(workspace)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in inputs if p.is_file()})
    (ROOT/"results/validation.json").write_text(json.dumps(record, indent=2)+"\n")
    print(json.dumps(errors, indent=2))


if __name__ == "__main__":
    run()
