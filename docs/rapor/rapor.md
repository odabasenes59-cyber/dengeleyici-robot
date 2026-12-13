---
lang: en-GB
---

# Abstract {.unnumbered}

This report designs a tracking control system for a two-wheeled self-balancing robot. A nonlinear Euler–Lagrange model is linearised about the upright equilibrium, which has an unstable pole at $+15.36$ rad/s and a right-half-plane zero at $+7.68$ rad/s. Pole-placement and LQR state-feedback controllers are designed, together with a hand-derived full-order observer for the unmeasured wheel velocity, and extended to position tracking with feedforward and integral action. With identical sensor noise, LQR holds the body 40 % tighter but uses 2.2 times more torque activity; at equal activity LQR is better. The observer cuts torque noise 1.8–2.7 times at the cost of smaller margins. Feedforward reduces the sinusoidal tracking error more than 500 times, and integral action removes a 14–19 cm offset under a constant push. The designs are implemented in MATLAB/Simulink, and the MuJoCo physics engine, not used in the design, reproduces every result to within 0.1 %.

# Introduction

The self-balancing robot is a body on a single axle with two wheels. The upright posture is open-loop unstable, and one torque input must control two degrees of freedom: the wheel position $x$ and the body tilt $\theta$. This makes it a standard benchmark for state-space control [1], [2]. Pole placement and LQR have been compared on a balancing robot [3] and on a reaction-wheel pendulum [4], but mostly without sensor noise and without measuring actuator activity.

The task here is a **tracking control system**: the robot must balance and follow a commanded position $x_r(t)$, using only noisy measurements. The report derives and analyses the model, designs pole-placement and LQR controllers and a full-order observer, extends them to position tracking, compares them with and without sensor noise in MATLAB/Simulink, and verifies them in an independent physics simulator (MuJoCo).

All code, Simulink models, results and videos are available at <https://github.com/odabasenes59-cyber/dengeleyici-robot>.

# System Model

## Physical system

The robot consists of a body of mass $M$ (centre of mass at distance $l$ from the axle) and wheels of total mass $m_w$ and radius $r$ (Fig. 1). The motors apply a total torque $\tau$ between body and wheels. A horizontal disturbance force $F$ may act at the body centre of mass. The model assumes planar motion, rolling without slip, a rigid body, torque as the input, and no friction.

![Figure 1. Generalised coordinates $x$ and $\theta$, torque $\tau$, disturbance $F$.](sekiller/s01_sema.png){width=32%}

Table: Table 1. Parameters.

| $M$ | $l$ | $I_b=Ml^2/3$ | $m_w$ | $r$ | $I_w$ | $g$ | $\tau_{max}$ |
|:--:|:--:|:--:|:--:|:--:|:--:|:--:|:--:|
| 1.0 kg | 0.10 m | $3.33\times10^{-3}$ kg m² | 0.06 kg | 0.033 m | $3.27\times10^{-5}$ kg m² | 9.81 m/s² | 0.5 N m |

## Lagrangian derivation

With $q=\begin{bmatrix}x & \theta\end{bmatrix}^T$, the body centre of mass is at $x_b=x+l\sin\theta$, $z_b=r+l\cos\theta$, and the wheels roll with $\dot\varphi=\dot x/r$. The kinetic and potential energies are

$$
T=\tfrac12 M\left(\dot x_b^2+\dot z_b^2\right)+\tfrac12 I_b\dot\theta^2+\tfrac12 m_w\dot x^2+\tfrac12 I_w\frac{\dot x^2}{r^2}
=\tfrac12 a_{11}\dot x^2+Ml\cos\theta\,\dot x\dot\theta+\tfrac12 a_{22}\dot\theta^2 , \qquad (1)
$$

$$
V=Mg(r+l\cos\theta),\qquad a_{11}=M+m_w+\frac{I_w}{r^2}=1.09,\qquad a_{22}=I_b+Ml^2=0.01333 . \qquad (2)
$$

The torque acts through the relative angle $\varphi-\theta$, and $F$ acts at $x_b$. The virtual work $\delta W=\tau\,\delta(\varphi-\theta)+F\delta x_b$ therefore gives the generalised forces $Q_x=\tau/r+F$ and $Q_\theta=-\tau+Fl\cos\theta$. Applying $\frac{d}{dt}\frac{\partial\mathcal L}{\partial\dot q_i}-\frac{\partial\mathcal L}{\partial q_i}=Q_i$ with $\mathcal L=T-V$ gives

$$
\underbrace{\begin{bmatrix}a_{11} & Ml\cos\theta\\ Ml\cos\theta & a_{22}\end{bmatrix}}_{\mathbf M(\theta)}
\begin{bmatrix}\ddot x\\ \ddot\theta\end{bmatrix}=
\begin{bmatrix}\tau/r+Ml\sin\theta\,\dot\theta^2+F\\ Mgl\sin\theta-\tau+Fl\cos\theta\end{bmatrix}. \qquad (3)
$$

The determinant $\Delta(\theta)=a_{11}a_{22}-M^2l^2\cos^2\theta\geq4.53\times10^{-3}>0$, so (3) can always be solved for the accelerations. This gives the nonlinear model $\dot{\mathbf s}=\mathbf f(\mathbf s,\tau,F)$ with $\mathbf s=\begin{bmatrix}x & \dot x & \theta & \dot\theta\end{bmatrix}^T$, used in all simulations. The derivation was verified symbolically.

## Linearisation

The equilibria are $\theta_e\in\{0,\pi\}$ with arbitrary $x$. Linearising about the upright point ($\sin\theta\approx\theta$, $\cos\theta\approx1$, $\dot\theta^2\approx0$) and inverting $\mathbf M(0)$, with $D=a_{11}a_{22}-M^2l^2$:

$$
\mathbf A=\begin{bmatrix}0&1&0&0\\0&0&a_{23}&0\\0&0&0&1\\0&0&a_{43}&0\end{bmatrix}=\begin{bmatrix}0&1&0&0\\0&0&-21.640&0\\0&0&0&1\\0&0&235.873&0\end{bmatrix},\qquad
\mathbf B=\begin{bmatrix}0\\b_2\\0\\b_4\end{bmatrix}=\begin{bmatrix}0\\111.185\\0\\-908.890\end{bmatrix}, \qquad (4)
$$

$$
a_{23}=-\frac{M^2l^2g}{D},\quad a_{43}=\frac{a_{11}Mgl}{D},\quad b_2=\frac{a_{22}/r+Ml}{D},\quad b_4=-\frac{Ml/r+a_{11}}{D}. \qquad (5)
$$

The disturbance input vector is $\mathbf E=\begin{bmatrix}0 & 0.735 & 0 & 1.985\end{bmatrix}^T$. The characteristic polynomial is $\det(s\mathbf I-\mathbf A)=s^2(s^2-235.873)$, with eigenvalues $\{-15.358,\ 0,\ 0,\ +15.358\}$. The pole at $+15.36$ rad/s makes the upright posture unstable: a tilt doubles every 45 ms.

# System Analysis

**Controllability.**

$$
\mathcal C=\begin{bmatrix}\mathbf B & \mathbf{AB} & \mathbf A^2\mathbf B & \mathbf A^3\mathbf B\end{bmatrix}=\begin{bmatrix}0&111.19&0&19668.1\\111.19&0&19668.1&0\\0&-908.89&0&-214382.5\\-908.89&0&-214382.5&0\end{bmatrix}, \qquad (6)
$$

with $\operatorname{rank}\mathcal C=4$ and $\det\mathcal C=3.55\times10^{13}$. The system is completely controllable. The robot has a wheel encoder ($x$) and an IMU (accelerometer angle $\theta$, gyroscope rate $\dot\theta$). The measured output is therefore $\mathbf y=\mathbf C\mathbf s$ with $\mathbf C=\begin{bmatrix}1&0&0&0\\0&0&1&0\\0&0&0&1\end{bmatrix}$, and $\operatorname{rank}\mathcal O=\operatorname{rank}\begin{bmatrix}\mathbf C^T & (\mathbf{CA})^T & (\mathbf{CA}^2)^T & (\mathbf{CA}^3)^T\end{bmatrix}^T=4$: the system is observable. The wheel velocity $\dot x$ is not measured. Differentiating the encoder would make it very noisy, so it is estimated by an observer (Section 5). The IMU alone is not enough: from $\theta$ only, $\operatorname{rank}\mathcal O=2$, because the position never appears in the tilt dynamics.

**Transfer functions and the right-half-plane zero.**

$$
G_{\theta\tau}(s)=\frac{-908.89}{s^2-235.873},\qquad
G_{x\tau}(s)=\frac{111.185\,s^2-6557.49}{s^2\,(s^2-235.873)}, \qquad (7)
$$

$$
z_{1,2}=\pm\sqrt{\frac{Mgl}{a_{22}+Mlr}}=\pm7.680\ \text{rad/s}. \qquad (8)
$$

The zero at $+7.68$ rad/s makes the position channel **non-minimum phase**. To accelerate forward, the robot must first lean forward, so the wheels initially roll *backwards*. Every position step therefore starts with a reverse motion, which limits the achievable position bandwidth [5].

# Controller Design

Both designs use state feedback $u=-\mathbf K\mathbf s$, $\mathbf K=\begin{bmatrix}k_1 & k_2 & k_3 & k_4\end{bmatrix}$.

## Pole placement

From (4), the closed-loop characteristic polynomial is

$$
\det\left(s\mathbf I-\mathbf A+\mathbf{BK}\right)=s^4+(b_2k_2+b_4k_4)s^3+(b_2k_1+b_4k_3-a_{43})s^2+k_2\beta\,s+k_1\beta,\qquad \beta=a_{23}b_4-a_{43}b_2=-6557.49 . \qquad (9)
$$

The poles $\{-2,-3,-8,-9\}$ are chosen: the fast pair recovers the tilt with the torque well inside its limit, and the slow pair returns the wheel to its position. The desired polynomial is $(s+2)(s+3)(s+8)(s+9)=s^4+22s^3+163s^2+462s+432$. Matching coefficients gives four linear equations:

$$
-6557.49k_1=432,\quad -6557.49k_2=462,\quad 111.185k_1-908.89k_3-235.873=163,\quad 111.185k_2-908.89k_4=22 , \qquad (10)
$$

$$
\boxed{\mathbf K_{PP}=\begin{bmatrix}-0.06588 & -0.07045 & -0.44692 & -0.03282\end{bmatrix}} \qquad (11)
$$

Ackermann's formula $\mathbf K=\begin{bmatrix}0&0&0&1\end{bmatrix}\mathcal C^{-1}\phi(\mathbf A)$, with $\phi(\mathbf A)=\mathbf A^4+22\mathbf A^3+163\mathbf A^2+462\mathbf A+432\mathbf I$ [6], and MATLAB's `place` both return the same gain.

## Linear Quadratic Regulator

LQR minimises $J=\int_0^\infty(\mathbf s^T\mathbf Q\mathbf s+Ru^2)\,dt$ [7], with $\mathbf Q=\operatorname{diag}(10,1,100,1)$ (tilt weighted most) and $R=100$. With $V=\mathbf s^T\mathbf P\mathbf s$, the HJB condition $\min_u[\mathbf s^T\mathbf Q\mathbf s+Ru^2+2\mathbf s^T\mathbf P(\mathbf A\mathbf s+\mathbf Bu)]=0$ gives $u=-R^{-1}\mathbf B^T\mathbf P\mathbf s$ and the algebraic Riccati equation

$$
\mathbf A^T\mathbf P+\mathbf P\mathbf A-\mathbf P\mathbf BR^{-1}\mathbf B^T\mathbf P+\mathbf Q=\mathbf 0 . \qquad (12)
$$

Its stabilising solution (residual $1.3\times10^{-12}$, eigenvalues $0.011$–$22.5$, positive definite) is

$$
\mathbf P=\begin{bmatrix}11.271&5.852&5.063&0.751\\5.852&5.894&4.956&0.760\\5.063&4.956&15.891&0.782\\0.751&0.760&0.782&0.111\end{bmatrix},\qquad
\boxed{\mathbf K_{LQR}=R^{-1}\mathbf B^T\mathbf P=\begin{bmatrix}-0.31623 & -0.35642 & -1.59461 & -0.16011\end{bmatrix}} \qquad (13)
$$

The closed-loop poles are $\{-93.56,\ -10.10,\ -1.12\pm0.97j\}$; they are also the stable eigenvalues of the Hamiltonian matrix $\begin{bmatrix}\mathbf A & -\mathbf BR^{-1}\mathbf B^T\\ -\mathbf Q & -\mathbf A^T\end{bmatrix}$. The LQR tilt gain is **3.57 times** that of pole placement. From $\theta_0=10^\circ$ the cost $J$ is $0.484$ for LQR and $0.667$ for pole placement (from the Lyapunov equation). A smaller weight ($R=1$) would push one pole to $-916$ rad/s, which a real motor cannot follow.

## Stability margins

The loop is broken at the plant input, $L(s)=\mathbf K\left(s\mathbf I-\mathbf A\right)^{-1}\mathbf B$. For LQR, Kalman's identity $\left|1+L(j\omega)\right|\geq1$ guarantees a phase margin of at least $60^\circ$ and a gain range $\left[\tfrac12,\infty\right)$ [8]. Pole placement has no such guarantee.

Table: Table 2. Stability margins (loop broken at the plant input). Observer rows: Section 5.

| | stable gain range | phase margin | crossover | delay margin | $\min\left|1+L\right|$ |
|:--|--:|--:|--:|--:|--:|
| Pole placement | 0.68 to above 20 | $41.4^\circ$ | 17.1 rad/s | 42.1 ms | 0.47 |
| LQR | 0.20 to above 20 | $82.7^\circ$ | 104.3 rad/s | 13.8 ms | 1.00 |
| Pole placement + observer | 0.71 to above 20 | $34.8^\circ$ | 16.6 rad/s | 36.6 ms | 0.41 |
| LQR + observer | 0.28 to above 20 | $55.1^\circ$ | 57.4 rad/s | 16.8 ms | 0.79 |

With full-state feedback, LQR is far more robust to gain and phase errors. Because of its higher crossover, however, it tolerates less time delay. The 200 Hz control period (5 ms) is safe for both: the discretised closed loops have spectral radii of 0.989 and 0.994.

# Full-Order Observer

The observer runs a copy of the linear model, corrected by the measurement error:

$$
\dot{\hat{\mathbf s}}=\mathbf A\hat{\mathbf s}+\mathbf B\tau+\mathbf L\left(\mathbf y-\mathbf C\hat{\mathbf s}\right),\qquad
\mathbf e_o=\mathbf s-\hat{\mathbf s},\qquad \dot{\mathbf e}_o=\left(\mathbf A-\mathbf{LC}\right)\mathbf e_o . \qquad (14)
$$

**Gain by hand.** $\mathbf L$ is $4\times3$, so the poles can be placed in many ways. A structure is chosen that splits $\mathbf A-\mathbf{LC}$ into two $2\times2$ blocks. The entries $L_{22}=a_{23}$ and $L_{42}=a_{43}$ cancel the coupling of the tilt into both accelerations. The remaining entries give

$$
\mathbf L=\begin{bmatrix}l_1&0&0\\l_2&a_{23}&0\\0&\lambda&0\\0&a_{43}&\lambda\end{bmatrix},\qquad
\mathbf A-\mathbf{LC}=\begin{bmatrix}-l_1&1&0&0\\-l_2&0&0&0\\0&0&-\lambda&1\\0&0&0&-\lambda\end{bmatrix}, \qquad (15)
$$

$$
\det\left(s\mathbf I-\mathbf A+\mathbf{LC}\right)=\left(s^2+l_1s+l_2\right)\left(s+\lambda\right)^2 . \qquad (16)
$$

The observer poles are chosen 5–9 times faster than the pole-placement poles: $\{-50,-55\}$ for the position block and a double pole at $-80$ for the tilt block. Then $l_1=50+55=105$, $l_2=50\cdot55=2750$, $\lambda=80$:

$$
\mathbf L=\begin{bmatrix}105&0&0\\2750&-21.640&0\\0&80&0\\0&235.873&80\end{bmatrix}. \qquad (17)
$$

Faster poles would follow the true state more closely, but they would let more sensor noise through. The observer is started from the first measurement, $\hat{\mathbf s}(0)=\begin{bmatrix}y_1 & 0 & y_2 & y_3\end{bmatrix}^T$.

**Separation principle.** With $u=-\mathbf K\hat{\mathbf s}$, the closed loop in the coordinates $(\mathbf s,\mathbf e_o)$ is block triangular:

$$
\begin{bmatrix}\dot{\mathbf s}\\ \dot{\mathbf e}_o\end{bmatrix}=\begin{bmatrix}\mathbf A-\mathbf{BK} & \mathbf{BK}\\ \mathbf 0 & \mathbf A-\mathbf{LC}\end{bmatrix}\begin{bmatrix}\mathbf s\\ \mathbf e_o\end{bmatrix}. \qquad (18)
$$

Its eight eigenvalues are therefore the controller poles together with the observer poles. For pole placement these are $\{-2,-3,-8,-9\}\cup\{-50,-55,-80,-80\}$, as confirmed numerically. Controller and observer can thus be designed separately.

**Price in robustness.** Table 2 shows that the observer reduces the margins, especially those of LQR. LQR's guaranteed $60^\circ$ phase margin holds only for full-state feedback. With an observer there is no such guarantee [10], and the phase margin drops from $82.7^\circ$ to $55.1^\circ$. Both loops remain robust, and the 5 ms control period is still well below both delay margins.

# Tracking Control System

Fig. 2 shows the implemented structure: a reference generator, state feedback on the estimated tracking error, the observer, and an optional integral channel.

**Reference-state feedback.** The control law is $u=u_{ff}+\mathbf K\left(\mathbf s_{ref}-\hat{\mathbf s}\right)$. If the reference satisfies $\dot{\mathbf s}_{ref}=\mathbf A\mathbf s_{ref}+\mathbf Bu_{ff}$, the tracking error $\mathbf e=\mathbf s-\mathbf s_{ref}$ obeys $\dot{\mathbf e}=(\mathbf A-\mathbf{BK})\mathbf e+\mathbf{BK}\mathbf e_o$, which is stable by (18). For a constant target, $\mathbf s_{ref}=\begin{bmatrix}x_r & 0 & 0 & 0\end{bmatrix}^T$ gives $\mathbf A\mathbf s_{ref}=\mathbf 0$ (the first column of $\mathbf A$ is zero), so $u_{ff}=0$. The free integrator in $x$ then gives zero steady-state error. Targets are commanded smoothly with a minimum-jerk profile $x_r=X(10\sigma^3-15\sigma^4+6\sigma^5)$, $\sigma=(t-t_0)/T$, with $X=0.3$ m and $T=1.5$ s.

![Figure 2. Tracking control system as implemented in Simulink. The controller sees only the noisy measurement $\mathbf y$; the observer supplies $\hat{\mathbf s}$.](sekiller/g02_blok.png){width=82%}

**Model-based feedforward.** For continuous trajectories, eliminating $\tau$ from the linearised equations gives the zero dynamics and the feedforward torque:

$$
(a_{22}+Mlr)\,\ddot\theta_r-Mgl\,\theta_r=-(Ml+a_{11}r)\,\ddot x_r,\qquad u_{ff}=a_{11}r\,\ddot x_r+Mlr\,\ddot\theta_r . \qquad (19)
$$

The zero dynamics have eigenvalues $\pm7.68$ rad/s, the zeros (8), so they are unstable. For $x_r=X\sin\omega t$ the bounded solution is $\theta_r=\Theta\sin\omega t$ with

$$
\Theta=-\frac{(Ml+a_{11}r)\,\omega^2X}{(a_{22}+Mlr)\,\omega^2+Mgl}=-1.83^\circ\quad(X=0.15\ \text{m},\ f=0.2\ \text{Hz}), \qquad (20)
$$

and $\mathbf s_{ref}=\begin{bmatrix}x_r & \dot x_r & \theta_r & \dot\theta_r\end{bmatrix}^T$. The robot leans back as it decelerates.

**Integral action.** A constant force $F$ enters the plant as $\mathbf EF$ but is not known to the observer. The steady state of (18) with this input is

$$
\begin{bmatrix}\mathbf s_{ss}\\ \hat{\mathbf s}_{ss}\end{bmatrix}=-\begin{bmatrix}\mathbf A & -\mathbf{BK}\\ \mathbf{LC} & \mathbf A-\mathbf{BK}-\mathbf{LC}\end{bmatrix}^{-1}\begin{bmatrix}\mathbf E\\ \mathbf 0\end{bmatrix}F . \qquad (21)
$$

For $F=0.3$ N, (21) gives a permanent offset $x_{ss}=13.91$ cm (PP) and $18.76$ cm (LQR), with $\theta_{ss}=-2.33^\circ$. The offset is 8–11 % larger than with full-state feedback. The observer explains the push as a velocity and reports a wrong $\hat{\dot x}_{ss}=-8.4$ mm/s, which the controller then tries to cancel. Adding $\dot\xi=x_r-y_x$ (on the *measured* position) gives the augmented system

$$
\mathbf A_a=\begin{bmatrix}\mathbf A&\mathbf 0\\-\mathbf C_x&0\end{bmatrix},\quad \mathbf B_a=\begin{bmatrix}\mathbf B\\0\end{bmatrix},\quad \det\begin{bmatrix}\mathbf A&\mathbf B\\-\mathbf C_x&0\end{bmatrix}=6557.49\neq0\ \Rightarrow\ \operatorname{rank}\mathcal C(\mathbf A_a,\mathbf B_a)=5 , \qquad (22)
$$

with $\mathbf C_x=\begin{bmatrix}1&0&0&0\end{bmatrix}$ and the control law $u=u_{ff}+\mathbf K_{1:4}\left(\mathbf s_{ref}-\hat{\mathbf s}\right)-k_i\xi$. Pole placement at $\{-2,-2.5,-3,-8,-9\}$ gives $\mathbf K_{PP,I}=\begin{bmatrix}-0.242&-0.135&-0.529&-0.044&0.165\end{bmatrix}$. LQR with $\mathbf Q_a=\operatorname{diag}(10,1,100,1,5)$ gives $\mathbf K_{LQR,I}=\begin{bmatrix}-0.557&-0.470&-1.693&-0.175&0.224\end{bmatrix}$. At equilibrium $\dot\xi=0$, so the measured position equals $x_r$ for any constant disturbance, whatever the observer error. The price is overshoot. In the disturbance-free case ($F=0$) the integrator starts and ends at zero, so $\int_0^\infty\left(x_r-x\right)dt=\xi(\infty)-\xi(0)=0$, and the initial lag must be repaid by an equal area of overshoot. With $F\neq0$, $\xi(\infty)\neq0$: the integrator settles at the value that cancels the disturbance.

# Sensor Noise Model

Each measurement carries independent white noise, held over the 5 ms sensor period: $\mathbf y=\mathbf C\mathbf s+\mathbf n$. The standard deviations are 0.1 mm for the encoder, $0.5^\circ$ for the accelerometer angle and $0.5^\circ$/s for the gyroscope [9]. A wheel velocity obtained by differentiating the encoder would have about 0.01 m/s. Both controllers always see the same noise realisation, which keeps the comparison fair. In Simulink, the *Band-Limited White Noise* block receives the noise power $\sigma^2T_s$ (Simulink documentation).

**Analytic prediction.** The noise enters (18) through $\mathbf L$. Treating it as white noise of intensity $\mathbf W=\operatorname{diag}(\sigma_i^2T_s)$, the steady covariance $\boldsymbol\Sigma$ of $\mathbf z=\begin{bmatrix}\mathbf s & \hat{\mathbf s}\end{bmatrix}^T$ solves the Lyapunov equation

$$
\mathbf A_{cl}\boldsymbol\Sigma+\boldsymbol\Sigma\mathbf A_{cl}^T+\mathbf B_n\mathbf W\mathbf B_n^T=\mathbf 0,\qquad \mathbf B_n=\begin{bmatrix}\mathbf 0\\ \mathbf L\end{bmatrix},\qquad \sigma_u^2=\mathbf K\boldsymbol\Sigma_{\hat s\hat s}\mathbf K^T,\quad \sigma_\theta^2=\Sigma_{33}, \qquad (23)
$$

where $\mathbf A_{cl}$ is the matrix in (21). Without an observer, the controller would use all four noisy measurements directly, and $\sigma_u=\sqrt{\sum_i k_i^2\sigma_i^2}$.

Table: Table 3. Noise at the upright position: prediction and simulation ($t\geq3$ s).

| | | PP | LQR |
|:--|:--|--:|--:|
| no observer ($\dot x$ by differencing) | $\sigma_u$ analytic / simulated | 3.97 / 4.12 mN m | 14.43 / 13.23 mN m |
| observer | $\sigma_u$ from (23) / simulated | **2.36 / 2.26 mN m** | **5.36 / 4.85 mN m** |
| observer | $\sigma_\theta$ from (23) / simulated | 0.220° / 0.204° | 0.122° / 0.123° |

The observer reduces the torque noise by a factor of 1.8 (PP) and 2.7 (LQR) without making the tilt worse. Most of this gain comes from the wheel velocity: the observer's estimate has an RMS error of 2.4 mm/s, against 10 mm/s for a differentiated encoder. The small gap between (23) and the simulation comes from treating noise held for 5 ms as white.

# Simulink Implementation and Results

The nonlinear model (3) is coded in a MATLAB Function block that feeds a vector Integrator (`ode45`, maximum step 1 ms). The observer (14) is a State-Space block with input $\begin{bmatrix}\tau & \mathbf y^T\end{bmatrix}^T$ and output $\hat{\mathbf s}$. A Saturation block enforces $\pm0.5$ N m, and a Stop Simulation block ends the run if $\left|\theta\right|>90^\circ$. All models are built by scripts: `dengeleyici_gurultu.slx` (noise comparison), `dengeleyici_canli.slx` (both controllers side by side with a live 3-D animation) and `dengeleyici_takip.slx` (the tracking system of Fig. 2).
The figures and tables below were computed with a Python reference implementation of the same nonlinear model, integrator step and noise seed. The MATLAB scripts `adim7_takip.m` (tracking) and `adim8_gozlemci.m` (observer, margins, noise) reproduce them, and `mujoco_dogrulama.py` produces Section 9.

*[Figure placeholder: Simulink screenshot of `dengeleyici_takip.slx`.]*

## Regulation with and without noise

Table: Table 4. Recovery from $\theta_0=10^\circ$ with the observer. Swing-back: opposite-side tilt as % of $\theta_0$. RMS values for $t\geq3$ s.

| Controller | Noise | Settling ($1^\circ$) | Swing-back | max $\left|x\right|$ | RMS $\theta$ | RMS $\tau$ | max $\left|\tau\right|$ |
|:-------|:---|----:|----:|----:|----:|----:|----:|
| Pole placement | off | 0.79 s | 36.4 % | 7.5 cm | 0.011° | 0.05 mN m | 0.078 N m |
| Pole placement | on | 0.89 s | 35.5 % | 7.5 cm | **0.204°** | **2.26 mN m** | 0.081 N m |
| LQR | off | 0.71 s | 16.0 % | 5.9 cm | 0.032° | 0.15 mN m | 0.278 N m |
| LQR | on | 0.85 s | 16.3 % | 6.0 cm | **0.123°** | **4.85 mN m** | 0.290 N m |

Noise barely changes the recovery itself, since a 10° error dwarfs 0.5° of noise. Once the robot is upright, however, the noise dominates (Fig. 3). LQR keeps $\theta$ 40 % tighter, and in return its motor works 2.2 times harder.

![Figure 3. Upright robot with noise. Top and middle: tilt and torque with the observer (colour) and with all four states measured directly (grey). Bottom: wheel velocity from encoder differences, from the observer, and true.](sekiller/g05_gurultu.png){width=62%}

To compare the *methods* rather than two single designs, $R$ was swept over $1$–$3000$ and the pole-placement poles were scaled by $c=0.5$–$3$ (Fig. 4). **Where the curves overlap, LQR is always lower.** At equal torque activity (≈3.0 mN m), LQR ($R=1000$) gives 0.140° RMS tilt against 0.181° for pole placement ($c=1.5$). Pole placement cannot go below 0.175°: faster poles ($c=3$) amplify the noise and make the tilt worse again.

![Figure 4. Noise trade-off with the observer: RMS tilt against RMS torque (lower-left is better).](sekiller/g07_odunlesim.png){width=48%}

## Tracking

Table: Table 5. Tracking results with the observer.

| Test | PP | LQR |
|:----------------------------|------:|------:|
| Step 0.3 m: initial reverse motion | 0.69 cm | 0.54 cm |
| Minimum-jerk 0.3 m: reverse motion / overshoot / settling (2 %) | 0.05 / 0.00 cm / 3.53 s | 0.04 / 0.77 cm / 4.71 s |
| Minimum-jerk with integral action: overshoot | 9.91 cm | 9.75 cm |
| Sinusoid, RMS error, no feedforward (noise off / on) | 5.12 / 5.18 cm | 7.50 / 7.56 cm |
| Sinusoid, RMS error, with feedforward (noise off / on) | **0.008 / 0.38 cm** | **0.014 / 0.28 cm** |
| Constant 0.3 N: final $x$ without integral (analytic (21) / simulated) | 13.91 / 13.90 cm | 18.76 / 18.75 cm |
| Constant 0.3 N: final $x$ / peak $\left|x\right|$ with integral | 0.00 / 5.14 cm | 0.00 / 10.35 cm |

![Figure 5. Point-to-point tracking 0 → 30 cm with the observer and sensor noise: reference-state design (solid) and integral action (dotted).](sekiller/g08_takip.png){width=56%}

The step response shows the reverse motion predicted by the zero (8). The minimum-jerk reference reduces it more than ten times. Without feedforward, feedback lags the sinusoid $x_r=0.15\sin(2\pi\,0.2\,t)$ m by about a quarter period. With feedforward (19)–(20), the noise-free error falls by a factor of 500–650, and with noise the remaining error is set by the sensors. Under a constant push, the analytic offset (21) matches the simulation to 0.01 cm. Integral action removes this offset, at the cost of about 10 cm overshoot in reference tracking (Fig. 5).

# Verification in an Independent Simulator

The designs were also run in **MuJoCo** 3.17 [11], a physics engine that played no part in the design. MuJoCo receives only the physical description of the robot: a body ($M$, $l$, $I_b$) that can slide in $x$ and $z$ and pitch, and two cylindrical wheels ($r$, $m_w/2$, $I_w/2$ each) on hinge joints, each driven by a motor with $\tau/2$. The wheels touch a floor plane through MuJoCo's frictional contact model, so rolling is not imposed by an equation, and equations (1)–(3) are not used. The controller and observer code are identical to the design; they read $x$, $\theta$ and $\dot\theta$ from the MuJoCo state with the same added noise.

![Figure 6. Design model (thick, light) against MuJoCo (dashed), observer-based controllers.](sekiller/g14_mujoco.png){width=72%}

Table: Table 6. Design model against MuJoCo (observer-based controllers).

| Scenario and quantity | PP model | PP MuJoCo | LQR model | LQR MuJoCo |
|:--------------------------------|------:|------:|------:|------:|
| Regulation 10°: settling time | 0.791 s | 0.791 s | 0.713 s | 0.713 s |
| Regulation 10° with noise: RMS $\theta$ | 0.2037° | 0.2037° | 0.1233° | 0.1233° |
| Regulation 10° with noise: RMS $\tau$ (mN m) | 2.255 | 2.255 | 4.850 | 4.850 |
| Minimum-jerk 0.3 m: settling time | 3.531 s | 3.531 s | 4.709 s | 4.709 s |
| Sinusoid + feedforward with noise: RMS error | 0.379 cm | 0.379 cm | 0.2765 cm | 0.2765 cm |
| Push 0.3 N without integral: final $x$ | 13.897 cm | 13.897 cm | 18.752 cm | 18.752 cm |

All quantities agree to the third or fourth significant digit (Fig. 6, Table 6). This independently confirms that the Lagrangian model (3) is correct and that the designs work when the dynamics come from a different solver. The wheels roll without slipping: after the first 6 ms, while the contact settles, the slip velocity $\dot x-r\omega_w$ stays below 0.25 mm/s.

# Conclusions

1. The upright robot is unstable ($+15.36$ rad/s) and non-minimum phase in position ($+7.68$ rad/s). It is controllable from one torque input, and observable from the encoder and IMU.
2. With full-state feedback, LQR has a 27 % lower quadratic cost and much larger gain and phase margins than pole placement, but a smaller delay margin.
3. The hand-designed full-order observer estimates the wheel velocity 4 times more accurately than differentiating the encoder and reduces torque noise 1.8–2.7 times. The price is smaller margins (LQR phase margin $82.7^\circ\rightarrow55.1^\circ$).
4. With identical noise, LQR holds the body 40 % tighter and uses 2.2 times more torque activity, as predicted by (23). On the trade-off curve, LQR is better wherever the two methods overlap.
5. Tracking needs smooth references (right-half-plane zero), model-based feedforward for trajectories (error reduced more than 500 times), and integral action on the measured position for constant disturbances (offset removed, at the cost of overshoot).
6. MuJoCo, an independent physics engine with frictional wheel contact, reproduces every result to within 0.1 %. Next steps are a Kalman choice of $\mathbf L$ and tests on the physical robot.

# References {.unnumbered}

[1] F. Grasser, A. D'Arrigo, S. Colombi and A. C. Rufer, "JOE: a mobile, inverted pendulum," *IEEE Trans. Industrial Electronics*, vol. 49, no. 1, pp. 107–114, 2002.

[2] Control Tutorials for MATLAB and Simulink, "Inverted Pendulum: State-Space Methods for Controller Design," University of Michigan / Carnegie Mellon University.

[3] K. Laddach, M. Czyżniewski and R. Łangowski, "A selection of PID type controller settings via LQR approach for two-wheeled balancing robot," *Proc. MMAR*, 2021.

[4] R. H. S. de Souza, J. B. dos Santos, L. D. da Silva, R. Breganon and U. N. L. T. Alves, "State-feedback control of a reaction-wheel inverted pendulum prototype," *Frontiers in Control Engineering*, vol. 7, art. 1905949, 2026, doi: 10.3389/fcteg.2026.1905949.

[5] J. S. Freudenberg and D. P. Looze, "Right half plane poles and zeros and design tradeoffs in feedback systems," *IEEE Trans. Automatic Control*, vol. 30, no. 6, pp. 555–565, 1985.

[6] K. Ogata, *Modern Control Engineering*, 5th ed. Prentice Hall, 2010.

[7] B. D. O. Anderson and J. B. Moore, *Optimal Control: Linear Quadratic Methods*. Prentice Hall, 1990.

[8] M. G. Safonov and M. Athans, "Gain and phase margin for multiloop LQG regulators," *IEEE Trans. Automatic Control*, vol. 22, no. 2, pp. 173–179, 1977.

[9] InvenSense, "MPU-6000 and MPU-6050 Product Specification," Rev. 3.4; Bosch Sensortec, "BNO055 Data Sheet," BST-BNO055-DS000.

[10] J. C. Doyle, "Guaranteed margins for LQG regulators," *IEEE Trans. Automatic Control*, vol. 23, no. 4, pp. 756–757, 1978.

[11] E. Todorov, T. Erez and Y. Tassa, "MuJoCo: A physics engine for model-based control," *Proc. IEEE/RSJ IROS*, pp. 5026–5033, 2012.
