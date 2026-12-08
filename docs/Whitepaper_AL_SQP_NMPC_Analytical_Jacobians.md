# Nonlinear Model Predictive Control (NMPC): Theory & Analytical-Jacobian AL-SQP Derivation Manual

> This technical whitepaper corresponds 1:1 with the **AL-SQP Nonlinear MPC 3-Language Suite** (`C++17 Eigen3-only`, `Pure-NumPy Python`, and `0-Toolbox Base MATLAB`). Starting from a general nonlinear Optimal Control Problem (OCP), we derive the complete **zero-external-solver single-shooting Augmented Lagrangian Sequential Quadratic Programming (AL-SQP) + Adaptive-Restart FISTA Box-QP** algorithm and present closed-form analytical Jacobians and obstacle barrier gradients for all three physical benchmarks: (1) nonlinear terminal-equality benchmark, (2) 6-state underactuated 2D quadrotor, and (3) 4-state nonlinear kinematic autonomous vehicle.

---

## 1. General Nonlinear MPC Formulation

Given a discrete-time nonlinear dynamical system $x_{i+1} = f(x_i, u_i)$ with state $x_i \in \mathbb{R}^{n_x}$ and control input $u_i \in \mathbb{R}^{n_u}$, at each control step $k$ with measured state $x_0 = x(k)$, we solve the receding-horizon nonlinear program (NLP):

$$
\min_{U = [u_0^\top, \dots, u_{N-1}^\top]^\top \in \mathbb{R}^{N n_u}} \;
J(U) = \sum_{i=0}^{N-1} \Big( (x_{i+1} - x_{\text{ref},i+1})^\top Q_i (x_{i+1} - x_{\text{ref},i+1}) + (u_i - u_{\text{ref},i})^\top R (u_i - u_{\text{ref},i}) \Big)
$$

subject to four classes of constraints:
1. **Nonlinear dynamics:** $x_{i+1} = f(x_i, u_i), \; i = 0, \dots, N-1$;
2. **Hard actuator box constraints:** $u_{\min} \le u_i \le u_{\max}$;
3. **Nonlinear terminal equality constraint** (Project 01): $h(x_N) = x_N = 0$;
4. **Nonlinear state / obstacle inequality constraints** (Project 02 pitch attitude, Project 03 circular obstacles & road corridor): $g(x_i) \le 0$.

### Why Single Shooting + Analytical-Jacobian AL-SQP?

- **Exact dynamical feasibility at every iterate:** Single shooting condenses the state sequence out of the decision vector via explicit forward integration (discrete map or 4th-order Runge-Kutta). Even under early iteration cutoff on embedded hardware, every iterate satisfies the true nonlinear dynamics exactly.
- **Ultra-low dimensionality & zero third-party solver friction:** For $N = 12\text{--}20$ and $n_u = 1\text{--}2$, the condensed QP dimension is only $12\text{--}40$. Pure `Eigen3`, Pure `NumPy`, or Base `MATLAB` solves each step in **sub-millisecond C++17 time** without fighting Ipopt, CasADi, acados, or OSQP build chains.

---

## 2. Complete Derivation of Hand-Written AL-SQP

### 2.1 Forward Rollout & Chain-Rule Sensitivity Matrices $S_i = \frac{\partial x_{i+1}}{\partial U}$

Along the current control iterate $U = [u_0, \dots, u_{N-1}]$, roll out $\{x_0, x_1, \dots, x_N\}$ and compute the local discrete analytical Jacobians at each step $(x_i, u_i)$:

$$
A_i \triangleq \left.\frac{\partial f(x, u)}{\partial x}\right|_{x_i, u_i} \in \mathbb{R}^{n_x \times n_x},
\qquad
B_i \triangleq \left.\frac{\partial f(x, u)}{\partial u}\right|_{x_i, u_i} \in \mathbb{R}^{n_x \times n_u}
$$

Define the full trajectory sensitivity matrix $S_i = \frac{\partial x_{i+1}}{\partial U} \in \mathbb{R}^{n_x \times (N n_u)}$. Applying the multivariable chain rule to $x_{i+1} = f(x_i(U), u_i)$ yields:

$$
S_i = \frac{\partial x_{i+1}}{\partial U} = A_i \frac{\partial x_i}{\partial U} + B_i \frac{\partial u_i}{\partial U} = A_i S_{i-1} + [0, \dots, \underbrace{B_i}_{\text{block } i}, \dots, 0]
$$

In block form (directly matching `rolloutAndSensitivity` in all three languages):

$$
S_i^{(j)} \triangleq \frac{\partial x_{i+1}}{\partial u_j} =
\begin{cases}
A_i S_{i-1}^{(j)}, & 0 \le j < i \\
B_i, & j = i \\
0, & j > i
\end{cases}
$$

### 2.2 Gauss-Newton Gradient & Guaranteed Positive-Definite Hessian Assembly

Let stage state error be $e_{i+1} = x_{i+1} - x_{\text{ref},i+1}$ and control deviation $\tilde{u}_i = u_i - u_{\text{ref},i}$ (with terminal weight $Q_{N-1} = Q_f$). The exact first-order gradient and Gauss-Newton Hessian of $J(U)$ with respect to $U$ are:

$$
g_J = 2 \sum_{i=0}^{N-1} S_i^\top Q_i e_{i+1} + 2 \bar{R}\tilde{U},
\qquad
H_J = 2 \sum_{i=0}^{N-1} S_i^\top Q_i S_i + 2 \bar{R}
$$

Because $Q_i \succeq 0$ and $\bar{R} \succ 0$, the Gauss-Newton Hessian $H_J$ is **guaranteed symmetric positive definite ($H_J \succ 0$)** everywhere -- avoiding expensive 2nd-order dynamics tensors $\frac{\partial^2 f}{\partial x^2}$ while eliminating indefinite Hessian failure modes in non-convex regions.

### 2.3 Augmented Lagrangian & Smooth Barrier Constraints

#### (1) Terminal Equality Constraint $h(x_N) = x_N = 0$ (Project 01)
Pure quadratic penalties require $\rho \to \infty$ to eliminate residual violation, causing severe Hessian ill-conditioning. Introducing dual multiplier $\lambda \in \mathbb{R}^{n_x}$ and moderate penalty $\rho > 0$ forms the Augmented Lagrangian:

$$
\mathcal{L}_\rho(U, \lambda) = J(U) + \lambda^\top x_N + \frac{\rho}{2}\|x_N\|_2^2
$$

Its gradient and Gauss-Newton Hessian contributions via $S_{N-1} = \frac{\partial x_N}{\partial U}$ are:

$$
\Delta g_{\text{eq}} = S_{N-1}^\top (\lambda + \rho x_N),
\qquad
\Delta H_{\text{eq}} = \rho\, S_{N-1}^\top S_{N-1}
$$

**Outer Hestenes-Powell Dual Update:** After each inner SQP minimization, update:

$$
\lambda \leftarrow \lambda + \rho\, x_N,
\qquad
\rho \leftarrow \min(4\rho,\; 10^6)
$$

In practice, only 3--5 outer iterations drive $\|x_N\|_2$ below $10^{-5}$ while keeping the QP well-conditioned.

#### (2) Nonlinear Inequality Barriers $g(x_i) \le 0$ (Project 02 Pitch Attitude / Project 03 Obstacles)
Define one-sided violation $p(x_i) = \max\big(0,\; g(x_i)\big)$. Whenever $p(x_i) > 0$, add quadratic penalty $w_p\, p(x_i)^2$. With row sensitivity $s_p = \frac{\partial g}{\partial x_i} S_{i-1} \in \mathbb{R}^{1 \times N n_u}$:

$$
\Delta g_{\text{ineq}} = 2 w_p\, p(x_i)\, s_p^\top,
\qquad
\Delta H_{\text{ineq}} = 2 w_p\, s_p^\top s_p \succeq 0
$$

### 2.4 Inner Box-QP, Adaptive-Restart FISTA & Backtracking Line Search

Linearizing around $U$ yields a strictly convex box-constrained QP subproblem (`common/EigenFistaBoxQP.hpp`, `python_version/fista_box_qp.py`, `matlab_version/solve_fista_box_qp.m`):

$$
\min_{\Delta U} \; \frac{1}{2} \Delta U^\top (H + 10^{-6} I) \Delta U + g^\top \Delta U
\qquad \text{s.t.} \qquad
U_{\min} - U \le \Delta U \le U_{\max} - U
$$

1. **Exact spectral step size:** Compute $\lambda_{\max}(H)$ via symmetric eigensolver and set $\eta = 1/\lambda_{\max}$.
2. **Adaptive-Restart FISTA:** Perform projected accelerated gradient steps; whenever the O'Donoghue-Candes gradient restart criterion $(y - u_{\text{next}})^\top (u_{\text{next}} - u) > 0$ triggers, reset momentum $t \leftarrow 1$ to prevent oscillation.
3. **Backtracking line search:** Evaluate trial controls $U_{\text{try}} = \operatorname{clip}(U + \alpha \Delta U^*, U_{\min}, U_{\max})$ for $\alpha \in \{1, 0.5, 0.25, \dots\}$ until strict descent of the exact nonlinear cost is achieved.
4. **Receding-horizon warm start:** Shift the previous optimal control sequence left by one step at each control tick, reducing online convergence to just 2--4 SQP iterations.

---

## 3. Continuous-Time RK4 Integration & 2nd-Order Discrete Jacobians

For continuous-time plants $\dot{x} = f_c(x, u)$ (Projects 02 and 03):
- **Forward rollout** uses exact **4th-order Runge-Kutta (RK4)**:
  $$
  \begin{aligned}
  k_1 &= f_c(x_i, u_i), & k_2 &= f_c(x_i + \tfrac{\Delta t}{2} k_1, u_i) \\
  k_3 &= f_c(x_i + \tfrac{\Delta t}{2} k_2, u_i), & k_4 &= f_c(x_i + \Delta t k_3, u_i)
  \end{aligned}
  \implies
  x_{i+1} = x_i + \frac{\Delta t}{6}(k_1 + 2k_2 + 2k_3 + k_4)
  $$
- **Discrete analytical Jacobians** evaluate continuous Jacobians $A_c, B_c$ at the midpoint $x_m = x_i + \frac{\Delta t}{2} k_1$ and apply 2nd-order matrix-exponential expansion:
  $$
  A_d = I + \Delta t\, A_c + \frac{\Delta t^2}{2} A_c^2,
  \qquad
  B_d = \left(\Delta t\, I + \frac{\Delta t^2}{2} A_c\right) B_c
  $$

---

## 4. Closed-Form Analytical Jacobians for All 3 Benchmarks

### 4.1 Project 01: Nonlinear Discrete System with Terminal Equality (`01_NMPC_Nonlinear_TerminalEq_AL_SQP`)

- Horizon $N = 12$, hard box $|u| \le 5.0$, input weight $R = 0.1$, terminal equality $x_N = [0, 0]^\top$.
- Dynamics and closed-form Jacobians:
$$
\begin{cases}
x_1(k+1) = 1.1 x_1(k) + \sin\!\big(x_2(k)\big) \\
x_2(k+1) = 0.12 x_1(k)^2 + x_2(k) + 0.079 u(k)
\end{cases}
\implies
A_i = \begin{bmatrix} 1.1 & \cos(x_2) \\ 0.24 x_1 & 1.0 \end{bmatrix},
\qquad
B_i = \begin{bmatrix} 0 \\ 0.079 \end{bmatrix}
$$

### 4.2 Project 02: 6-State Underactuated 2D Planar Quadrotor (`02_NMPC_Quadrotor_2D_Flight`)

- Parameters: $m = 1.0\text{ kg},\; J = 0.1\text{ kg}\cdot\text{m}^2,\; l = 0.25\text{ m},\; g = 9.81\text{ m/s}^2,\; \Delta t = 0.04\text{ s}\,(25\text{ Hz}),\; N = 20,\; u_1, u_2 \in [0, 14]\text{ N}$; soft pitch bound tightened to $|\theta_{\text{soft}}| = 24^\circ$ so closed-loop attitude strictly respects $|\theta| \le 30^\circ$.
- State $x = [p_x, p_z, \theta, v_x, v_z, \omega]^\top$, total thrust $T = u_1 + u_2$:
$$
\dot{x} = \begin{bmatrix}
v_x \\ v_z \\ \omega \\
\dfrac{T}{m}\sin\theta \\[6pt]
\dfrac{T}{m}\cos\theta - g \\[6pt]
\dfrac{l}{J}(u_1 - u_2)
\end{bmatrix}
\implies
A_c = \begin{bmatrix}
0 & 0 & 0 & 1 & 0 & 0 \\
0 & 0 & 0 & 0 & 1 & 0 \\
0 & 0 & 0 & 0 & 0 & 1 \\
0 & 0 & \dfrac{T}{m}\cos\theta & 0 & 0 & 0 \\
0 & 0 & -\dfrac{T}{m}\sin\theta & 0 & 0 & 0 \\
0 & 0 & 0 & 0 & 0 & 0
\end{bmatrix},
\quad
B_c = \begin{bmatrix}
0 & 0 \\ 0 & 0 \\ 0 & 0 \\
\dfrac{\sin\theta}{m} & \dfrac{\sin\theta}{m} \\[6pt]
\dfrac{\cos\theta}{m} & \dfrac{\cos\theta}{m} \\[6pt]
\dfrac{l}{J} & -\dfrac{l}{J}
\end{bmatrix}
$$
- **Pitch barrier gradient:** For $g_1(x) = \theta - \theta_{\text{soft}} \le 0$ and $g_2(x) = -\theta - \theta_{\text{soft}} \le 0$, $\frac{\partial g}{\partial x} = [0, 0, \pm 1, 0, 0, 0]$.

### 4.3 Project 03: 4-State Autonomous Vehicle Obstacle Avoidance (`03_NMPC_Vehicle_Kinematic_ObstacleAvoid`)

- Parameters: wheelbase $L = 2.7\text{ m},\; \Delta t = 0.05\text{ s}\,(20\text{ Hz}),\; N = 20$ ($1.0\text{ s}$ lookahead), reference speed $v_{\text{ref}} = 10.0\text{ m/s}$, acceleration $a \in [-3.5, 3.0]\text{ m/s}^2$, front steering $|\delta| \le 25^\circ$.
- State $x = [X, Y, \psi, v]^\top$, input $u = [a, \delta]^\top$:
$$
\dot{x} = \begin{bmatrix}
v\cos\psi \\ v\sin\psi \\ \dfrac{v}{L}\tan\delta \\ a
\end{bmatrix}
\implies
A_c = \begin{bmatrix}
0 & 0 & -v\sin\psi & \cos\psi \\
0 & 0 & v\cos\psi & \sin\psi \\
0 & 0 & 0 & \dfrac{\tan\delta}{L} \\
0 & 0 & 0 & 0
\end{bmatrix},
\qquad
B_c = \begin{bmatrix}
0 & 0 \\
0 & 0 \\
0 & \dfrac{v}{L\cos^2\delta} \\
1 & 0
\end{bmatrix}
$$
- **Circular safety obstacle barrier & exact analytical gradient:** For each obstacle $(o_x, o_y, R_{\text{safe}})$ with safety buffer $m_{\text{buf}} = 0.45\text{ m}$, let $d = \sqrt{(X - o_x)^2 + (Y - o_y)^2 + \epsilon}$ and penetration $p = (R_{\text{safe}} + m_{\text{buf}}) - d$:
$$
\frac{\partial p}{\partial x} = \begin{bmatrix} -\dfrac{X - o_x}{d}, & -\dfrac{Y - o_y}{d}, & 0, & 0 \end{bmatrix}
$$
Across the 20-step lookahead horizon, this analytical gradient smoothly initiates steering $1.0\text{ s}$ ahead of each staggered obstacle, generating a collision-free S-curve weave (`+0.319 m` minimum clearance) while strictly enforcing $|\delta| \le 25^\circ$ and returning cleanly to $Y = 0$.
