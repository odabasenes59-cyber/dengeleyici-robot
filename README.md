# Two-Wheeled Self-Balancing Robot: Pole Placement vs LQR Tracking Control with a Full-Order Observer

Control-systems course project: modelling, state-feedback design, observer design, tracking control, and verification of a two-wheeled self-balancing robot (wheeled inverted pendulum).

**Report:** [`docs/rapor/Rapor_Dengeleyici_Robot.docx`](docs/rapor/Rapor_Dengeleyici_Robot.docx) (English). Its Markdown source is [`docs/rapor/rapor.md`](docs/rapor/rapor.md).

## Videos

| | |
|---|---|
| [`media/mujoco_pp_vs_lqr.mp4`](media/mujoco_pp_vs_lqr.mp4) | **MuJoCo (independent physics engine):** pole placement (left) and LQR (right), both with the observer and sensor noise. The robot starts tilted 10°, moves to the red target 30 cm away, then receives a 2 N push. |
| [`media/python_animasyon_gurultu.mp4`](media/python_animasyon_gurultu.mp4) | Design-model animation: recovery from a tilt with sensor noise, pole placement and LQR side by side. |

## What is in the project

| Step | Content | MATLAB / Simulink | Python reference |
|---|---|---|---|
| Model | Euler–Lagrange derivation, linearisation, A and B matrices | `adim1_model_turetme.m`, `robot_dinamik.m` | `robot.py` |
| Analysis | Controllability, observability, transfer functions, RHP zero (+7.68 rad/s) | `adim2_kontrolcu_tasarim.m` | `rapor_hesap.py` |
| Controllers | Pole placement (coefficient matching + Ackermann), LQR (Riccati) | `adim2_kontrolcu_tasarim.m` | `kontrol.py` |
| Simulink | Nonlinear plant, saturation, noise, live 3-D animation | `adim3`, `adim5`, `adim6`, `simulink_*_kur.m` | — |
| Tracking | Reference-state feedback, model-based feedforward, integral action | `adim7_takip.m`, `dengeleyici_takip.slx` | `takip.py` |
| Observer | Full-order observer (hand-derived L), separation principle, margins, noise (Lyapunov) | `adim8_gozlemci.m` | `gozlemci.py`, `rapor_hesap_gozlemci.py` |
| Independent simulator | Same controllers in MuJoCo with frictional wheel contact | — | `mujoco_dogrulama.py`, `mujoco_video.py` |

Measured signals: wheel position $x$ (encoder), tilt $\theta$ and tilt rate $\dot\theta$ (IMU). The wheel velocity $\dot x$ is estimated by the observer.

## Key results

| | Pole placement | LQR |
|---|---|---|
| Gain $\mathbf K$ | [−0.0659 −0.0705 −0.4469 −0.0328] | [−0.3162 −0.3564 −1.5946 −0.1601] |
| Phase margin: full state / with observer | 41.4° / 34.8° | 82.7° / 55.1° |
| RMS tilt with sensor noise (observer) | 0.204° | 0.123° |
| RMS torque with sensor noise (observer) | 2.26 mN m | 4.85 mN m |
| Constant 0.3 N push: offset without / with integral | 13.9 cm / 0 | 18.8 cm / 0 |
| MuJoCo vs design model | identical to 3–4 digits | identical to 3–4 digits |

## How to run

**MATLAB / Simulink** (requires Simulink and the Control System Toolbox; MATLAB Online is enough):

```matlab
cd matlab
adim2_kontrolcu_tasarim   % gains -> kontrolcu.mat
adim7_takip               % tracking: figures and tables -> sonuclar_takip/
adim8_gozlemci            % observer, margins, noise -> sonuclar_gozlemci/
runtests('tests')
```

**Python** (3.10+):

```bash
cd python
pip install -r requirements.txt
python3 -m pytest tests/              # 26 tests
python3 rapor_hesap_gozlemci.py       # all numbers and figures of the report
python3 mujoco_dogrulama.py           # independent MuJoCo verification
MUJOCO_GL=glfw python3 mujoco_video.py
```

File and variable names are in Turkish (the team's working language): *adim* = step, *kutup yerlestirme* = pole placement, *gozlemci* = observer, *takip* = tracking, *gurultu* = noise, *durum* = state.
