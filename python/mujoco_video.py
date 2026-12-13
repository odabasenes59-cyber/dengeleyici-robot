"""MuJoCo videosu: kutup yerlestirme (sol) ve LQR (sag) yan yana.

Senaryo (gozlemci + sensor gurultusu acik):
  t = 0 s   : robot 10 derece egik baslar, toparlanir
  t = 2 s   : 0 -> 30 cm noktadan noktaya takip (kirmizi isaret = hedef x_r)
  t = 7 s   : 0.2 s boyunca 2 N itme
Calistir: MUJOCO_GL=glfw python3 mujoco_video.py   (ffmpeg gerekir)
Cikti   : ../media/mujoco_pp_vs_lqr.mp4
"""
import os
import subprocess

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import gozlemci as GZ
import mujoco_dogrulama as MD
import takip as T

FPS, T_SON, W, H = 30, 10.0, 480, 400
X_HEDEF, T0_HEDEF = 0.3, 2.0
ITME = (7.0, 0.2, 2.0)

MJCF = MD.MJCF.replace("<worldbody>", """<asset>
    <texture name="gok" type="skybox" builtin="gradient" rgb1="1 1 1" rgb2="0.75 0.82 0.9" width="64" height="64"/>
    <texture name="dama" type="2d" builtin="checker" rgb1="0.92 0.92 0.92" rgb2="0.78 0.78 0.78" width="64" height="64"/>
    <material name="zemin_m" texture="dama" texrepeat="40 8"/>
  </asset>
  <visual><headlight ambient="0.5 0.5 0.5" diffuse="0.5 0.5 0.5"/></visual>
  <worldbody>""", 1).replace('rgba="0.85 0.85 0.85 1"/>', 'material="zemin_m"/>', 1).replace("</worldbody>", """
    <body name="hedef" mocap="true" pos="0 0 0.002">
      <geom type="box" size="0.004 0.08 0.002" rgba="0.9 0.1 0.1 1" contype="0" conaffinity="0"/>
    </body>
    <geom type="box" pos="0.15 0 0.001" size="0.4 0.002 0.001" rgba="0.5 0.5 0.5 1" contype="0" conaffinity="0"/>
  </worldbody>""")


def ref(t):
    return T.min_jerk(t, t0=T0_HEDEF, X=X_HEDEF)


def kare_uret(K):
    m = mujoco.MjModel.from_xml_string(MJCF)
    d = mujoco.MjData(m)
    jx, jth = m.joint("x").qposadr[0], m.joint("theta").qposadr[0]
    vx, vth = m.joint("x").dofadr[0], m.joint("theta").dofadr[0]
    gid = m.body("govde").id
    d.qpos[jth] = np.deg2rad(10)
    mujoco.mj_forward(m, d)
    kc = GZ.gozlemcili_kontrolcu(MD.p, K, GZ.gozlemci_kazanc(MD._A), ref, 1, 1, m.opt.timestep)
    r = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance, cam.elevation, cam.azimuth = 0.8, -8, 90
    her = int(round(1 / (FPS * m.opt.timestep)))
    kareler = []
    for k in range(int(round(T_SON / m.opt.timestep))):
        t = d.time
        s = np.array([d.qpos[jx], d.qvel[vx], d.qpos[jth], d.qvel[vth]])
        d.ctrl[:] = kc(t, s) / 2
        d.xfrc_applied[gid] = 0
        if ITME[0] <= t < ITME[0] + ITME[1]:
            d.xfrc_applied[gid, 0] = ITME[2]
        d.mocap_pos[0, 0] = ref(t)[0][0]
        mujoco.mj_step(m, d)
        if k % her == 0:
            cam.lookat[:] = [0.2, 0, 0.09]
            r.update_scene(d, cam)
            kareler.append((t, s.copy(), r.render().copy()))
    return kareler


def main():
    Kt = T.kazanclar(MD.p)
    A = kare_uret(Kt["PP"])
    B = kare_uret(Kt["LQR"])
    out = os.path.join(os.path.dirname(__file__), "..", "media")
    os.makedirs(out, exist_ok=True)
    yol = os.path.join(out, "mujoco_pp_vs_lqr.mp4")
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 16)
        kucuk = ImageFont.truetype("DejaVuSans.ttf", 13)
    except OSError:
        font = kucuk = ImageFont.load_default()
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                           "-s", f"{2 * W}x{H}", "-r", str(FPS), "-i", "-", "-pix_fmt", "yuv420p",
                           "-vcodec", "libx264", "-crf", "23", yol], stdin=subprocess.PIPE)
    for (t, sa, ia), (_, sb, ib) in zip(A, B):
        im = Image.fromarray(np.hstack([ia, ib]))
        dr = ImageDraw.Draw(im)
        for x0, ad, s in ((0, "Pole placement + observer", sa), (W, "LQR + observer", sb)):
            dr.text((x0 + 10, 8), ad, fill=(0, 0, 0), font=font)
            dr.text((x0 + 10, 30), f"x = {100 * s[0]:5.1f} cm   theta = {np.rad2deg(s[2]):5.1f} deg",
                    fill=(30, 30, 30), font=kucuk)
        olay = ("start tilted 10 deg" if t < T0_HEDEF else
                "move to red target (30 cm)" if t < ITME[0] else
                "2 N push" if t < ITME[0] + 0.6 else "recover")
        dr.text((10, H - 44), f"MuJoCo (independent physics engine)   t = {t:4.1f} s   {olay}",
                fill=(0, 0, 0), font=kucuk)
        dr.text((10, H - 24), "sensor noise on, x, theta, theta_dot measured, wheel velocity estimated",
                fill=(60, 60, 60), font=kucuk)
        dr.line([(W, 0), (W, H)], fill=(0, 0, 0), width=2)
        ff.stdin.write(np.asarray(im).tobytes())
    ff.stdin.close()
    ff.wait()
    print(yol)


if __name__ == "__main__":
    main()
