"""Model sheet for the 4-DOF desk arm: MuJoCo render of arm4.xml from three views in two poses.
Usage (from the repo root): MUJOCO_GL=egl python tools/render_model_sheet.py model/arm4/arm4.xml media/arm4-model-sheet.png
Adds a floor, lights and a sky for the picture only; the model file is not changed."""
import sys
import numpy as np, mujoco, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

xml, out = sys.argv[1], sys.argv[2]
import re, os
src = open(xml).read()
stage = ('<light pos="0.3 -0.4 1.2" dir="-0.2 0.3 -1" diffuse=".8 .8 .8"/>'
         '<light pos="-0.5 0.5 1.0" dir="0.4 -0.4 -1" diffuse=".4 .4 .45"/>'
         '<geom name="stage_floor" type="plane" size="1 1 .01" rgba=".86 .88 .9 1" contype="0" conaffinity="0"/>')
src = src.replace('</worldbody>', stage + '</worldbody>', 1)
sky = '<texture type="skybox" builtin="gradient" rgb1=".97 .98 1" rgb2=".80 .84 .90" width="256" height="256"/>'
src = src.replace('<asset>', '<asset>' + sky, 1) if '<asset>' in src else src.replace('<worldbody>', '<asset>' + sky + '</asset><worldbody>', 1)
cwd = os.getcwd(); os.chdir(os.path.dirname(os.path.abspath(xml)))
m = mujoco.MjModel.from_xml_string(src); os.chdir(cwd)
d = mujoco.MjData(m)
m.vis.global_.offwidth, m.vis.global_.offheight = 800, 600
r = mujoco.Renderer(m, 600, 800)
names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(m.njnt)]
poses = {"Home": np.zeros(m.nq)}
reach = np.zeros(m.nq)
if m.nq >= 4: reach[:4] = [0.6, 0.6, -1.0, 0.5]
poses["Reach pose"] = reach
views = {"Front": (90, -5), "Side": (0, -5), "3/4": (135, -25)}
fig, ax = plt.subplots(2, 3, figsize=(15, 8.4), dpi=110)
for i, (pn, q) in enumerate(poses.items()):
    d.qpos[:] = np.clip(q, m.jnt_range[:m.nq, 0], m.jnt_range[:m.nq, 1]) if m.jnt_limited.any() else q
    mujoco.mj_forward(m, d)
    for k, (vn, (az, el)) in enumerate(views.items()):
        cam = mujoco.MjvCamera(); cam.lookat[:] = [0.15, 0, 0.10]; cam.distance = 0.62; cam.azimuth = az; cam.elevation = el
        r.update_scene(d, camera=cam)
        ax[i, k].imshow(r.render()); ax[i, k].set_axis_off(); ax[i, k].set_title(f"{pn} — {vn}", fontsize=12)
fig.suptitle("4-DOF desk arm — MuJoCo model (arm4.xml), primitive geometry [SIMULATED]", fontsize=14)
fig.tight_layout(); fig.savefig(out, facecolor="white")
print("joints:", names, "nq", m.nq, "->", out)
