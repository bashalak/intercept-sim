# Proportional Navigation — Theory and Derivations

*A from-scratch guide for the intercept-sim project. Assumes you know calculus
(derivatives, the chain rule) and basic vectors (dot and cross products), but
nothing about guidance. Every equation is derived, not just stated.*

---

## 0. What we are trying to do

Two objects fly through space: a **target** (T) we want to hit, and an
**interceptor / missile** (M) we control. We can make the interceptor
accelerate sideways (steer). The question this whole document answers is:

> **Given only what the interceptor can sense about the target right now, in
> which direction should it steer so that the two bodies collide?**

The answer is a remarkably simple rule called **Proportional Navigation (PN)**:

$$ \boxed{\;a_c = N \, V_c \, \dot{\lambda}\;} $$

"Command a sideways acceleration proportional to how fast the line of sight is
rotating." By the end of this report you will understand what every symbol
means, where the equation comes from, and why it works. We build up to it
slowly.

---

## 1. Notation and reference frame

We work in an **inertial frame**: a set of fixed, non-accelerating axes
(x, y, z) against which we measure everything. Think of it as a fixed grid
painted on space. Positions and velocities are measured relative to this grid.

| Symbol | Meaning | Units |
|--------|---------|-------|
| $\vec{r}_T,\ \vec{r}_M$ | position of target, interceptor | m |
| $\vec{v}_T,\ \vec{v}_M$ | velocity of target, interceptor | m/s |
| $\vec{r} = \vec{r}_T - \vec{r}_M$ | **relative position** (LOS vector, M→T) | m |
| $\vec{v} = \vec{v}_T - \vec{v}_M$ | **relative velocity** | m/s |
| $R = \lvert \vec{r} \rvert$ | **range** (distance between them) | m |
| $\lambda$ | **line-of-sight (LOS) angle** | rad |
| $\dot{\lambda}$ | **LOS rotation rate** (how fast the sightline turns) | rad/s |
| $V_c$ | **closing velocity** (how fast range shrinks) | m/s |
| $N$ | **navigation constant** (a chosen gain, ~3–5) | – |
| $\vec{a}_c$ | commanded acceleration on the interceptor | m/s² |

A dot over a symbol means "time derivative": $\dot{R} = dR/dt$.

The single most important object is the **line-of-sight vector**
$\vec{r} = \vec{r}_T - \vec{r}_M$. It is the arrow pointing *from the
interceptor to the target*. Its length is the range; its direction is the
"bearing" to the target. Everything in PN is about how this one arrow behaves.

---

## 2. The engagement geometry (planar case)

We start in **2D** (a flat plane) because the geometry is easy to picture and
every idea generalizes cleanly to 3D afterward. This is exactly how Zarchan's
textbook and every guidance course begins.

Place the interceptor and target in the x–y plane. Draw the LOS vector
$\vec{r}$ from M to T. Describe it with two numbers instead of its x/y
components:

- its length $R$ (the range), and
- the angle $\lambda$ it makes with the fixed x-axis (the LOS angle).

Then, by basic trigonometry, the components of the LOS vector are:

$$ \vec{r} = \big(R\cos\lambda,\ \ R\sin\lambda\big). \tag{2.1} $$

This is just "polar coordinates" for the sightline: a length $R$ and a
direction $\lambda$. Picture the target sitting at the tip of an arrow of
length $R$ tilted at angle $\lambda$.

**Two ways the sightline can change:**

1. $R$ changes → the target moves closer or farther (arrow gets shorter/longer).
2. $\lambda$ changes → the sightline *rotates* (arrow swings like a clock hand).

These two motions are independent and, as we'll see, they play completely
different roles. Closing ($\dot R$) is unavoidable and good. Rotation
($\dot\lambda$) is the enemy — it is what causes a miss.

---

## 3. Kinematics: differentiating the geometry

We now ask how the sightline changes with time by differentiating (2.1). The
relative velocity is the time-derivative of the relative position:
$\vec{v} = \dot{\vec{r}}$. Differentiate each component using the **product
rule** and **chain rule** (remember $\frac{d}{dt}\cos\lambda =
-\dot\lambda\sin\lambda$, because $\lambda$ itself depends on time):

$$
\dot{r}_x = \dot{R}\cos\lambda - R\,\dot{\lambda}\sin\lambda, \tag{3.1}
$$
$$
\dot{r}_y = \dot{R}\sin\lambda + R\,\dot{\lambda}\cos\lambda. \tag{3.2}
$$

This looks messy, but it has a beautiful interpretation. Group the terms:

- The $\dot{R}$ terms, $(\dot R\cos\lambda,\ \dot R\sin\lambda)$, point **along**
  the LOS (same direction as $\vec r$ in 2.1). This is the **closing motion** —
  the target getting nearer along the sightline.
- The $R\dot\lambda$ terms, $(-R\dot\lambda\sin\lambda,\ R\dot\lambda\cos\lambda)$,
  point **perpendicular** to the LOS (rotate the LOS direction by 90°). This is
  the **rotation motion** — the sightline swinging sideways.

So the relative velocity splits cleanly into two perpendicular pieces:

$$
\vec{v} = \underbrace{\dot{R}\,\hat{u}}_{\text{along LOS (closing)}}
        + \underbrace{R\dot{\lambda}\,\hat{u}_\perp}_{\text{across LOS (rotation)}},
\tag{3.3}
$$

where $\hat{u} = \vec r / R$ is the unit vector along the LOS and
$\hat{u}_\perp$ is the unit vector 90° from it. **This decomposition is the
heart of everything.** Read it as: *how the target moves in your view = (how
fast it approaches) + (how fast it drifts sideways).*

### 3.1 Range rate and closing velocity

The speed along the LOS is $\dot R$. There's a clean way to get it without
angles. Start from $R^2 = \vec r \cdot \vec r$ and differentiate both sides
(product rule on the dot product):

$$
2R\dot{R} = 2\,\vec r \cdot \dot{\vec r} = 2\,\vec r \cdot \vec v
\quad\Longrightarrow\quad
\dot{R} = \frac{\vec r \cdot \vec v}{R}. \tag{3.4}
$$

The **closing velocity** is defined as the *rate at which range decreases*, so
it's just the negative of the range rate:

$$
\boxed{\;V_c = -\dot{R} = -\frac{\vec r \cdot \vec v}{R}\;} \tag{3.5}
$$

$V_c > 0$ means the gap is shrinking (a live engagement); $V_c < 0$ means they
are separating (you've already flown past — the miss is locked in).

> This is exactly the code line `double Vc = -dot(r, v) / range;`.

### 3.2 The LOS rotation rate $\dot\lambda$ — the key signal

From the decomposition (3.3), the *sideways* (perpendicular) part of the
relative velocity has magnitude $R\dot\lambda$. Therefore:

$$
\dot{\lambda} = \frac{(\text{relative velocity} \perp \text{LOS})}{R}. \tag{3.6}
$$

We want this in terms of vectors we can compute. In 2D, the cross product
extracts exactly the perpendicular component. Compute the (scalar,
out-of-plane) cross product $\vec r \times \vec v$ using (2.1), (3.1), (3.2):

$$
\vec r \times \vec v = r_x \dot r_y - r_y \dot r_x .
$$

Substitute:

$$
= R\cos\lambda\,(\dot R\sin\lambda + R\dot\lambda\cos\lambda)
- R\sin\lambda\,(\dot R\cos\lambda - R\dot\lambda\sin\lambda).
$$

Expand — the $\dot R$ terms cancel, and the $R\dot\lambda$ terms combine using
$\cos^2\lambda + \sin^2\lambda = 1$:

$$
= R^2\dot\lambda(\cos^2\lambda + \sin^2\lambda) = R^2\,\dot{\lambda}.
$$

So we get the clean, frame-independent result:

$$
\boxed{\;\dot{\lambda} = \frac{\vec r \times \vec v}{R^2}
      = \frac{\vec r \times \vec v}{\vec r \cdot \vec r}\;} \tag{3.7}
$$

In 3D this becomes a **vector** $\vec\Omega$ (the LOS angular-velocity vector),
whose length is the rotation rate $\dot\lambda$ and whose direction is the axis
the sightline rotates about:

$$
\boxed{\;\vec{\Omega} = \frac{\vec r \times \vec v}{\vec r \cdot \vec r}\;} \tag{3.8}
$$

> This is exactly the code line `Vec3 Omega = cross(r, v) / dot(r, r);`.

Why the cross product? Because $\vec r \times \vec v$ automatically throws away
any part of $\vec v$ that is parallel to $\vec r$ (the closing part contributes
nothing to a cross product with $\vec r$) and keeps only the perpendicular part
— which is precisely the rotation we want. Dividing by $R^2$ turns a
"length × sideways-speed" into an angular rate (rad/s).

---

## 4. The collision condition (why constant bearing = impact)

Here is the central physical fact. Suppose, for a moment, that neither body
accelerates — both fly in straight lines at constant velocity. Then $\vec v$ is
constant. Claim:

> **The two bodies collide if and only if the LOS does not rotate,
> i.e. $\dot\lambda = 0$, while the range is closing ($V_c > 0$).**

**Why.** If $\dot\lambda = 0$, then by (3.3) the entire relative velocity is
along the LOS: the target moves straight down the sightline toward the
interceptor, arrow shrinking to zero length — a direct hit. If instead
$\dot\lambda \neq 0$, there's a permanent sideways component $R\dot\lambda$; the
target keeps sliding across the interceptor's view and slips past at some
nonzero distance — a miss.

This is the "constant bearing, decreasing range" collision rule sailors use.
The profound part: it needs **no knowledge of the target's speed or heading, and
no time-to-impact** — only the *rotation of the sightline*. That is why PN
steers on $\dot\lambda$ and nothing else.

The distance by which you miss (the **miss distance**) is, to first
approximation, proportional to the leftover LOS rate near the end of the
engagement. Drive $\dot\lambda \to 0$ and you drive the miss to zero.

---

## 5. The Proportional Navigation law

Now the guidance rule. The interceptor cannot instantly set $\dot\lambda$ to
zero, but it *can* accelerate sideways to bend its own velocity, which changes
$\dot\lambda$ over time. PN chooses that sideways acceleration to be
**proportional to the current LOS rate**:

$$
\boxed{\;a_c = N\,V_c\,\dot{\lambda}\;} \tag{5.1}
$$

directed **perpendicular to the LOS**, in the sense that reduces $\dot\lambda$.
Let's justify each factor:

- **Proportional to $\dot\lambda$:** the LOS rate *is* the error signal (§4).
  No rotation → no correction needed → zero command. Fast rotation → hard
  correction. This is a feedback controller whose target value is
  $\dot\lambda = 0$.
- **Proportional to $V_c$:** the faster you're closing, the less time remains,
  so the same amount of sightline drift must be corrected more aggressively.
  Scaling by closing velocity makes the law behave consistently across fast and
  slow engagements. (It also makes the math produce a clean constant-$N$ result;
  see §7.)
- **The constant $N$:** the overall gain, typically **3–5**. Too small and the
  interceptor corrects too weakly to null $\dot\lambda$ before impact (miss);
  large enough and it nulls the rotation with time to spare.

### 5.1 Vector form (what the code uses)

In 3D, we need equation (5.1) as a vector: magnitude $N V_c \dot\lambda$,
pointed perpendicular to the LOS in the plane of rotation, toward cancelling the
drift. The construction is:

$$
\boxed{\;\vec{a}_c = N\,V_c\,\big(\vec{\Omega} \times \hat{u}\big)\;},
\qquad \hat{u} = \frac{\vec r}{R}. \tag{5.2}
$$

Check that this has the right **magnitude**: $\vec\Omega$ is perpendicular to
$\hat u$ (because $\vec\Omega \propto \vec r \times \vec v$ is perpendicular to
$\vec r$), so
$\lvert \vec\Omega \times \hat u \rvert = \lvert\vec\Omega\rvert\,\lvert\hat u\rvert = \dot\lambda \cdot 1 = \dot\lambda.$
Hence $\lvert\vec a_c\rvert = N V_c \dot\lambda$, matching (5.1). ✓

Check the **direction**: $\vec\Omega \times \hat u$ is perpendicular to the LOS
($\hat u$) and lies in the rotation plane, pointing the way the sightline tip is
drifting — exactly the direction to accelerate so your velocity chases and
cancels the drift. ✓

> This is exactly the code line
> `Vec3 int_acc = N * Vc * cross(Omega, u);`.

### 5.2 The feedback loop in words

1. Sense the sightline: compute $\vec r$, $\vec v$ from the two states.
2. Measure its rotation: $\vec\Omega = (\vec r \times \vec v)/(\vec r \cdot \vec r)$.
3. Measure closing speed: $V_c = -(\vec r \cdot \vec v)/R$.
4. Command sideways acceleration $\vec a_c = N V_c (\vec\Omega \times \hat u)$.
5. The interceptor's velocity bends; the target stops drifting in view;
   $\dot\lambda \to 0$; the command fades; collision.

It is self-correcting: any residual rotation generates exactly the acceleration
needed to remove it.

---

## 6. Worked micro-example (the numbers in your simulator)

Setup: target at $\vec r_T = (5000, 0)$ moving up at $\vec v_T = (0, 300)$ m/s;
interceptor at the origin closing along x with effective relative closing so
that $\vec v = \vec v_T - \vec v_M = (-1000, 300)$ m/s. Then:

- LOS vector $\vec r = (5000, 0)$, range $R = 5000$ m.
- Cross product $\vec r \times \vec v = r_x v_y - r_y v_x = 5000\cdot 300 - 0 = 1.5\times10^6$.
- LOS rate $\dot\lambda = 1.5\times10^6 / 5000^2 = 0.06$ rad/s. *(The target is
  drifting upward in view — not a collision course yet.)*
- Closing velocity $V_c = -(\vec r\cdot\vec v)/R = -(5000\cdot(-1000))/5000 = 1000$ m/s.
- Command magnitude $a_c = N V_c \dot\lambda = 4 \cdot 1000 \cdot 0.06 = 240$ m/s²
  (≈ 24 g), directed **+y** (upward) — steer up to lead the climbing target.

The interceptor was aimed straight at the target's *starting* point yet PN
instantly commands "steer up," having deduced the lead purely from the sightline
drift, with no model of the target's motion. That is the elegance of PN.

---

## 7. Why N ≈ 3 (optional, deeper)

This section explains the famous "N between 3 and 5" using the idea of
**zero-effort miss (ZEM)** — the miss that would occur if, from now on, the
interceptor stopped maneuvering.

Consider the simplified linearized problem: relative lateral position $y(t)$
perpendicular to the reference LOS, with time-to-go $t_{go}$ remaining. If the
interceptor stops steering now, the predicted miss is

$$
\text{ZEM} = y + \dot{y}\,t_{go},
$$

(current offset plus the offset that builds up over the remaining time). One can
show that for this geometry the LOS rate relates to ZEM by

$$
\dot\lambda \approx \frac{\text{ZEM}}{V_c\, t_{go}^2}.
$$

Substituting into the PN law (5.1):

$$
a_c = N V_c \dot\lambda = \frac{N}{t_{go}^2}\,\text{ZEM}.
$$

So **PN is really "accelerate proportionally to the zero-effort miss, weighted
by $1/t_{go}^2$."** Now solve the optimal-control problem: find the acceleration
history that drives the miss to zero while minimizing the total control effort
$\int a_c^2\,dt$. The mathematics (linear-quadratic optimal control) yields
*exactly* the PN form with

$$
\boxed{\;N = 3\;}
$$

as the effort-optimal gain. In practice engineers use **N = 3 to 5**: slightly
higher than 3 gives faster nulling and robustness against lag and noise (which
you'll add in later milestones), at the cost of larger acceleration demands.
Below 3, the interceptor is too sluggish and leaves residual $\dot\lambda$ at
impact — a miss. You will *reproduce this exact threshold* numerically by
sweeping N in your simulator.

---

## 8. Augmented Proportional Navigation (preview)

Plain PN assumes the target flies straight. Against a **maneuvering** target
(one that accelerates — e.g. your weaving target) there's a persistent
$\dot\lambda$ that PN is always a step behind, so the miss grows. **Augmented
PN (APN)** adds a term that feeds the *known/estimated target acceleration*
$\vec a_T$ forward into the command:

$$
\boxed{\;\vec a_c = N V_c (\vec\Omega \times \hat u) + \tfrac{N}{2}\,\vec a_{T\perp}\;} \tag{8.1}
$$

where $\vec a_{T\perp}$ is the component of the target's acceleration
perpendicular to the LOS. The $\tfrac{N}{2}$ factor again falls out of the
optimal-control derivation. This is a later milestone; note the first term is
identical to plain PN — APN is PN *plus a feed-forward correction* for target
maneuver.

---

## 9. Equation → code map

| Theory | Equation | Code (`derivative()`) |
|--------|----------|------------------------|
| LOS vector | $\vec r = \vec r_T - \vec r_M$ | `Vec3 r = s.tgt_pos - s.int_pos;` |
| Relative velocity | $\vec v = \vec v_T - \vec v_M$ | `Vec3 v = s.tgt_vel - s.int_vel;` |
| Range | $R = \lvert\vec r\rvert$ | `double range = r.norm();` |
| LOS direction | $\hat u = \vec r / R$ | `Vec3 u = r / range;` |
| LOS rate vector | $\vec\Omega = (\vec r\times\vec v)/(\vec r\cdot\vec r)$ | `Vec3 Omega = cross(r, v) / dot(r, r);` |
| Closing velocity | $V_c = -(\vec r\cdot\vec v)/R$ | `double Vc = -dot(r, v) / range;` |
| PN command | $\vec a_c = N V_c(\vec\Omega\times\hat u)$ | `Vec3 int_acc = N * Vc * cross(Omega, u);` |

---

## 10. Summary sheet

$$
\vec r = \vec r_T - \vec r_M, \qquad \vec v = \vec v_T - \vec v_M, \qquad R = \lvert\vec r\rvert
$$
$$
V_c = -\frac{\vec r \cdot \vec v}{R} \quad\text{(closing velocity)}
$$
$$
\vec\Omega = \frac{\vec r \times \vec v}{\vec r \cdot \vec r} \quad\text{(LOS rate vector, } \lvert\vec\Omega\rvert = \dot\lambda)
$$
$$
\vec a_c = N\,V_c\,(\vec\Omega \times \hat u), \qquad \hat u = \frac{\vec r}{R}, \qquad N \approx 3\text{–}5
$$

**One-sentence summary:** measure how fast the sightline to the target rotates,
and steer with an acceleration proportional to that rotation (scaled by closing
speed) in the direction that cancels it — because a non-rotating sightline is,
geometrically, a guaranteed collision.

---

### Further reading
- Zarchan, *Tactical and Strategic Missile Guidance* — chapters 2–6 cover all of the above with more rigor.
- Palumbo et al., "Basic Principles of Homing Guidance," *Johns Hopkins APL Technical Digest* (free PDF) — excellent concise derivation.
- Ben Dickinson, "Missile Guidance" YouTube series — follows Zarchan step by step.
