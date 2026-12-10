# 01 The model

A body that can tip over, on two wheels that roll without slipping. The motors are steppers, and
that changes which model is right.

## A stepper is not a torque source

A DC motor gives a torque; what the wheel does next depends on the load. A stepper with enough
torque does the opposite: it puts its rotor at the angle the step count says, and gives whatever
torque that takes. So the firmware does not choose a torque. It chooses how many steps to send, that
is, the angle $\psi$ between the body (stator) and the wheel (rotor).

The input of the model is therefore a kinematic quantity, the relative acceleration

$$u = r\,\ddot\psi \qquad [\text{m/s}^2] \tag{1}$$

and the motor torque $\tau$ becomes an *output*: something to compute afterwards and compare with
what the motor can give. If the model asks for more, the motor loses steps and the model is wrong
from that moment. That check is in [05 Steps](05-steps.md).

Note what the stepper does **not** set: the wheel's angle in the world. Since
$\varphi = \psi + \theta$, a body that tips forward turns the wheels forward with it:

$$\ddot x = r\ddot\varphi = u + r\,\ddot\theta \tag{2}$$

## Energies

The axle is at $(x, r)$. The body's centre of mass is at $(x + l\sin\theta,\; r + l\cos\theta)$.

Kinetic energy: wheels translating and turning, body translating and turning.

$$T = \tfrac12 m_w\dot x^2 + \tfrac12 I_w\dot\varphi^2
    + \tfrac12 m_b\left[(\dot x + l\cos\theta\,\dot\theta)^2 + (l\sin\theta\,\dot\theta)^2\right]
    + \tfrac12 I_b\dot\theta^2$$

With $\dot\varphi = \dot x / r$ and two abbreviations,

$$M = m_b + m_w + \frac{I_w}{r^2}, \qquad J = I_b + m_b l^2 \tag{3}$$

it becomes

$$T = \tfrac12 M\dot x^2 + m_b l\cos\theta\,\dot x\dot\theta + \tfrac12 J\dot\theta^2,
\qquad V = m_b g l\cos\theta$$

$M$ is everything that moves along the floor, as one mass. $J$ is the body's inertia about the axle.
The rotors turn with the wheels, so their inertia is inside $I_w$.

## Equations of motion

Coordinates $(x, \theta)$. The motor torque $\tau$ acts between body and wheel and does work
$\tau\,\delta\psi = \tau\,(\delta x / r - \delta\theta)$, so the generalised forces are
$\tau / r$ on $x$ and $-\tau$ on $\theta$. Lagrange's equations give

$$M\ddot x + m_b l\cos\theta\,\ddot\theta - m_b l\sin\theta\,\dot\theta^2 = \frac{\tau}{r} \tag{4}$$

$$J\ddot\theta + m_b l\cos\theta\,\ddot x - m_b g l\sin\theta = -\tau \tag{5}$$

Multiply (4) by $r$ and add (5): the torque cancels. That is the point of the trick, because
$\tau$ is unknown and $u$ is known.

$$(Mr + m_b l\cos\theta)\,\ddot x + (J + m_b l r\cos\theta)\,\ddot\theta
  - m_b l r\sin\theta\,\dot\theta^2 - m_b g l\sin\theta = 0 \tag{6}$$

Substitute the stepper's constraint (2), $\ddot x = u + r\ddot\theta$, and collect $\ddot\theta$:

$$D(\theta) = J + 2 m_b l r\cos\theta + M r^2 \tag{7}$$

$$\boxed{\;\ddot\theta = \frac{m_b g l\sin\theta + m_b l r\,\dot\theta^2\sin\theta
      - (Mr + m_b l\cos\theta)\,u}{D(\theta)}\;}, \qquad \ddot x = u + r\ddot\theta \tag{8}$$

This is the whole nonlinear model: `theta_ddot` in `sim/src/pendulo_sim/model.py`. The torque the
motors must give comes back out of (4): $\tau = r\,(M\ddot x + m_b l\cos\theta\,\ddot\theta - m_b l\sin\theta\,\dot\theta^2)$.

**Worked number.** Example robot, $\theta = 0.2$, $\dot\theta = 0.5$, $u = 1.0$:
$M = 1 + 0.1 + 1.5\text{e-}4 / 0.045^2 = 1.174074$;
$D = 0.002 + 2(0.03)(0.045)\cos 0.2 + 1.174074\,(0.045)^2 = 0.0070237$;
numerator $= 0.2943\sin 0.2 + 0.00135\,(0.25)\sin 0.2 - (0.052833 + 0.03\cos 0.2)(1.0) = -0.023700$;
so $\ddot\theta = -3.3743\ \text{rad/s}^2$ and $\tau = 0.04028$ N m for both motors together.

## Linearisation

Near upright, $\sin\theta \approx \theta$, $\cos\theta \approx 1$, and $\dot\theta^2\theta$ is third
order. With $D_0 = D(0) = J + 2 m_b l r + M r^2$:

$$\ddot\theta = \alpha\,\theta - \beta\,u, \qquad
\alpha = \frac{m_b g l}{D_0}, \qquad \beta = \frac{Mr + m_b l}{D_0} \tag{9}$$

$$\ddot x = r\alpha\,\theta + (1 - r\beta)\,u, \qquad 1 - r\beta = \frac{J + m_b l r}{D_0} > 0 \tag{10}$$

State $s = [\theta,\ \dot\theta,\ x,\ \dot x]^T$:

$$\dot s = \begin{bmatrix} 0 & 1 & 0 & 0 \\ \alpha & 0 & 0 & 0 \\ 0 & 0 & 0 & 1 \\ r\alpha & 0 & 0 & 0 \end{bmatrix} s
 + \begin{bmatrix} 0 \\ -\beta \\ 0 \\ 1 - r\beta \end{bmatrix} u \tag{11}$$

**Worked numbers** (example robot): $D_0 = 0.002 + 0.0027 + 0.0023775 = 0.0070775$,

| Quantity | Value |
| --- | --- |
| $\alpha = 0.2943 / 0.0070775$ | 41.5825 1/s² |
| $\beta = (0.052833 + 0.03) / 0.0070775$ | 11.7038 1/m |
| $r\alpha$ | 1.8712 |
| $1 - r\beta$ | 0.47333 |

## What the model says

**It falls.** With the wheels held ($u = 0$), $\ddot\theta = \alpha\theta$: the eigenvalues are
$\pm\sqrt\alpha$, and the positive one is the unstable pole

$$p = \sqrt{\alpha} = 6.448\ \text{rad/s}, \qquad 1/p = 0.155\ \text{s}$$

A tilt error grows by a factor $e$ every 155 ms. A control period of 4 ms is 39 times shorter, which
is the margin the loop rate buys.

**It can be caught.** The controllability matrix $[B\ AB\ A^2B\ A^3B]$ has rank 4 (checked in
`test_model.py`), so one input can place all four eigenvalues.

**The wheels pull the body upright.** In (9), $u > 0$ (wheels accelerate forward) makes
$\ddot\theta$ negative. To stop a forward fall, drive forward.

**Holding a lean costs a constant acceleration.** Setting $\ddot\theta = 0$ in (9):
$u = (\alpha/\beta)\,\theta$, and then (10) gives $\ddot x = (\alpha/\beta)\,\theta$. So a robot that
leans by $\theta$ and stays there accelerates at

$$\ddot x = \kappa\,\theta, \qquad \kappa = \frac{\alpha}{\beta} = \frac{m_b g l}{Mr + m_b l} = 3.553\ \text{m/s}^2\text{ per rad} \tag{12}$$

The speed loop of the PID uses exactly this.

**It starts the wrong way.** From (9) and (10), the transfer function from $u$ to $x$ is
$\frac{(1 - r\beta)s^2 - \alpha}{s^2 (s^2 - \alpha)}$, with a zero at
$+\sqrt{\alpha / (1 - r\beta)} = 9.37$ rad/s in the right half plane. To move forward the robot must
first roll back a little to lean forward. No controller removes that; it limits how fast the
position loop can be.

## A push

A horizontal force $F$ on the body at height $h$ above the axle adds $F$ to the right side of (4)
and $F h\cos\theta$ to (5). The same elimination gives

$$\ddot\theta = \frac{\ldots\ \text{as in (8)}\ \ldots + F\,(r + h\cos\theta)}{D(\theta)} \tag{13}$$

**Worked number.** Upright and at rest, $F = 10$ N at $h = 0.08$ m:
$\ddot\theta = 10\,(0.045 + 0.08) / 0.0070775 = 176.6\ \text{rad/s}^2$.

## Mass low, or mass high?

The brief says mass up high is the enemy. The model agrees in part.

- **Time.** The pole is $p = \sqrt{m_b g l / D_0}$. For this robot $l$ is small, so $D_0$ is
  dominated by terms that do not depend on $l$, and $p$ grows roughly like $\sqrt{l}$: a lower
  centre of mass makes the fall **slower**, not faster. (For a tall, thin pendulum it is the other
  way round, $p \approx \sqrt{g/l}$; this robot is not in that regime.)
- **Torque and travel.** Holding a lean needs $\ddot x = \kappa\theta$ with
  $\kappa = m_b g l / (Mr + m_b l)$, which also grows with $l$. Mass up high means more wheel
  acceleration, so more torque, for the same lean.

Both arguments point the same way here: keep $l$ small. `numbers.md` lists $p$ and $\kappa$ for
this robot's estimated mass distribution.

## What the model leaves out

Rolling resistance, tyre flex, the motor's own dynamics between steps, slip, and anything sideways.
It also assumes the stepper follows its steps. A lost step breaks (2) silently: there is no encoder.
