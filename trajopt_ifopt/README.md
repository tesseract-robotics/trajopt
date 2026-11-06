# trajopt_ifopt

This package provides robotics costs and constraints, built on an in-tree core derived from [ifopt](https://github.com/ethz-adrl/ifopt) (`trajopt_ifopt/core`), and solved by `trajopt_sqp`. Each term is written as a constraint that can then be converted into a cost.

## Why Weights Usually Apply to Slack Penalties (Not Constraint Rows)

A soft constraint keeps its **constraint function** in natural units and allows controlled violation through a **slack** `s >= 0`:

- Original constraint (example): `g(x) <= 0`
- Softened with slack: `g(x) <= s`, `s >= 0` (an equality needs two slacks)
- Penalize `s` in the objective: `w * s` for a hinge or absolute cost, `mu * w * s` for a constraint (ℓ1 penalty), `w * s^2` for a one-sided row of a squared cost

The weight `w` scales the **slack penalty**, not the **constraint value** and **Jacobian** (the QP row).

### Key reasons

#### 1) Clean separation of “constraint definition” vs “priority”
`g(x)` represents geometry or physics (meters, radians); `w` represents how much violating it matters. Keeping `g(x)` unscaled lets you tune priorities without changing what the constraint means.

#### 2) Conditioning depends on the QP solver
The two placements give the same penalty but different QPs. Interior-point and active-set solvers (the original TrajOpt used Gurobi) are much less sensitive to row scaling than first-order methods. ADMM solvers such as OSQP are sensitive to it:
- OSQP's Ruiz equilibration rescales the constraint rows and the NLP variables, but not a slack: the slack's column holds only its own row and its `s >= 0` bound, so the formulation fixes its scale.
- With the weight on the slack, a row's coupling in OSQP is set by its Jacobian, independent of its weight. With the weight in the row, as in `trajopt_sco`, heavier rows are coupled more strongly.
- ADMM tends to converge faster when the rows active at the QP solution are strongly coupled and the inactive ones weakly, so on OSQP this placement can cost iterations compared with `trajopt_sco`.

`trajopt_sqp::PIQPSolver`, an interior-point solver, is insensitive to this scaling: its iteration count per QP stays nearly constant across constraint weights.

#### 3) Slack variables remain interpretable
With `g(x)` in natural units, the slack is the amount of violation in those units. Scaling rows by `w` puts slacks in weighted units.

#### 4) Weights can change without changing the constraint
The constraint and its Jacobian do not depend on the weight, so a weight can follow the iterate (collision coefficients change with the contact pairs found). A weight of exactly `0` disables a row cleanly instead of leaving an all-zero row.

#### 5) Equivalent in theory, not in practice
For `w >= 0` both placements give the same ℓ1 penalty (`w * |g|⁺ = |w * g|⁺`) and the same merit. Two things differ: the QP the solver sees (reason 2), and the tolerance. Here `cnt_tolerance` applies to violations in the constraint's own units; `trajopt_sco` applies it to weighted violations, so a small weight loosens it there.

### Practical rule of thumb
- **Scale constraints/Jacobians** only to normalize units or improve conditioning (e.g., meters vs millimeters).
- **Use weights** on the **slack penalty** to express priority.

## Merit Weighting in trajopt_sqp

`TrustRegionSQPSolver` is an ℓ1-penalty SQP. For row $i$, let $c_i(x)$ be its value, $[l_i, u_i]$ its bounds and $w_i$ its weight from `getCoefficients()`. Its violation is

$$v_i(x) = \max(l_i - c_i(x),\, 0) + \max(c_i(x) - u_i,\, 0)$$

which is $\lvert c_i(x) - l_i\rvert$ for an equality row and a hinge for a one-sided one. With $\mu_s$ the merit coefficient of constraint set $s$, the merit is

$$\phi(x) = \sum_{\text{squared}} w_i v_i(x)^2 + \sum_{\text{hinge, abs}} w_i v_i(x) + \sum_s \mu_s \sum_{i \in s} w_i v_i(x)$$

The QP model $m$ is the same expression with each row linearized at the iterate $x_k$. Slacks carry the $v_i$ terms of the linear penalties at cost $\mu_s w_i$ ($w_i$ for costs). A squared cost puts an equality row, $w_i (c_i(x) - l_i)^2$, straight into the objective and gives a one-sided row a slack $s_i$ at cost $w_i s_i^2$. The trust-region ratio $\rho = (\phi(x_k) - \phi(x^+)) / (\phi(x_k) - m(x^+))$ compares merit and model, so both must use the same weights. `TrajOptQPProblem` re-reads the weights at every `convexify()`, so the model stays exact at $x_k$ when weights follow the iterate (collision coefficients do).

Violations are reported per constraint set in two forms (`ConstraintViolations`):
- `weighted` sums $w_i v_i$ and feeds the merit.
- `raw` reduces the $v_i$, in the rows' own units, to one number per set and is compared with `cnt_tolerance`. The solve is feasible once no set's `raw` is above it; otherwise the $\mu_s$ of each set above it is multiplied by `merit_coeff_increase_ratio`, or every $\mu_s$ if `inflate_constraints_individually` is off.

`sum_constraint_set_violations` chooses the reduction behind `raw`:
- On (default): the sum of the $v_i$. Being a sum, it is not a per-row tolerance: a set of $k$ rows has to keep them within `cnt_tolerance` together. `trajopt_sco` applies the same test to its weighted sums, with a strict comparison.
- Off: the largest $v_i$, so every row is held to `cnt_tolerance` on its own, and a set of $k$ rows may carry up to $k$ times that in total. A collision set has one row per contact.

A row whose weight is exactly `0` is disabled: the QP does not penalize it, and it is left out of both forms.

`IfoptQPProblem` reports one entry per row and applies no per-row weights to constraints, in the QP or the merit, so its two forms are equal and `sum_constraint_set_violations` has no effect.

## Trust-Box Construction Near Variable Bounds

The trust region in `TrajOptQPProblem` is an $L_\infty$ box on the NLP step, $|p_i| \le \Delta_i$, which the QP sees as bounds on $x_i + p_i$ intersected with the variable bounds $[l_i, u_i]$. Two cases need care:

1. $x_i$ is at or near a bound, so $[x_i - \Delta_i, x_i + \Delta_i]$ extends past it.
2. $x_i$ is outside $[l_i, u_i]$, after a step rejection, a bad warm start, or a failed solve.

`TrajOptQPProblem::Implementation::updateNLPVariableBounds` handles both with one rule: **clamp $x_i$ into $[l_i, u_i]$, then shrink the box to fit within the bounds.**

$$x_i^{\text{eff}} \;=\; \mathrm{clamp}(x_i,\, l_i,\, u_i), \qquad \text{box}_i \;=\; [\,\max(x_i^{\text{eff}} - \Delta_i,\, l_i),\; \min(x_i^{\text{eff}} + \Delta_i,\, u_i)\,].$$

For $x_i$ strictly inside its bounds the clamp is a no-op and $\|p\|_\infty \le \Delta$ holds, which the ratio $\rho$ relies on: it is only meaningful for steps within the radius the model was built for. Near a bound the box width shrinks monotonically:

| $x$ position relative to upper bound $u$ | Box width |
|---|---|
| $x \le u - \Delta$ | $2\Delta$ (centered) |
| $u - \Delta < x < u$ | $\Delta + (u - x)$ (linear ramp from $2\Delta$ down to $\Delta$) |
| $x = u$ | $\Delta$ |
| $x > u$ | $\Delta$ (constant; $x^{\text{eff}} = u$) |

Past the bound $\|p\|_\infty \le \Delta$ cannot hold, since any step back through the bound has magnitude $\ge |x - u|$, but the box stays non-empty, so the QP solver does not error out.

## QP Row Reduction

Every collision contact is its own $\ell_1$ row with its own slack, so the QP has about as many slacks as rows. Many of those rows cannot change sign inside the trust box: a contact well clear of its margin cannot become violated, and one deep inside cannot become satisfied. `qp_row_reduction` leaves such rows out of the QP handed to the solver, a bound-based row reduction in the spirit of LP presolve (Andersen & Andersen 1995), adapted to soft rows and to the trust box. A row is eligible if it is one-sided, $a^T x - s \le b$ or $a^T x + s \ge b$, with one slack weighted $w > 0$ in the gradient: a hinge-cost or constraint row. The one-sided rows of squared costs are left alone. Writing an eligible row as $a^T x - s \le b$, with $x_0$ the current values and $[l, u]$ the trust box (centred on $x_0$ clamped to its limits), the maximum and minimum of $a^T x - b$ over the box are $a^T x_0 - b$ plus the sum over $j$ of the larger or smaller of $a_j (u_j - x_{0,j})$ and $a_j (l_j - x_{0,j})$. A row whose maximum is at most 0 is dropped. A row whose minimum is at least 0 has the slack $a^T x - b$ everywhere in the box and is folded into the gradient as $w a$. Both tests keep a relative margin of $10^{-12}$ for rounding. Of the remaining rows, those with equal sparsity that are positive multiples of one another, row and bound, become one of them, row $L$, with weight $\sum_m w_m \lVert a_m \rVert / \lVert a_L \rVert$; a collision cost and a collision constraint with the same settings give such pairs. Each slack sits in one row only, so minimizing the full QP over its slacks leaves $\sum w \max(0, a^T x - b)$, which on the box equals the reduced QP's objective plus a constant. The two QPs therefore have the same minimizers, and the predicted improvement, taken on the full convex model, is the one the full QP would give. The reduced QP solves over at most the box it was built for: a box grown without a new convexification is clipped to it. Rows that can change sign are kept even when nearly parallel, since merging them would misstate the model to first order near the bound. The reduced QP is the same optimization problem, not the same input to the QP solver: its matrix differs, so a solver that stops at a loose tolerance can return a different approximate step, and the SQP run can then take a different path with more or fewer QP solves. The gain also depends on the problem and the solver, and rows near their bound, which are most of the contacts of an octree, always stay. Compare planning time and results with the option on and off before relying on it. Only `TrajOptQPProblem` reduces; `IfoptQPProblem` ignores the option. It defaults to false, which solves the full QP.

## Currently Supported Constraints
* Joint Position
* Joint Velocity
* Joint Acceleration
* Joint Jerk
* Cartesian Position (FK), in one state or between two states (see below)
* Cartesian Axis Cone and Cartesian Axis Align (see below)
* Cartesian Line
* Inverse Kinematics
* Collision, in fixed-size and dynamic-size forms, with these evaluators:
  * single timestep
  * longest valid segment, discrete
  * longest valid segment, continuous
* Numerical-Jacobian variants of the discrete and continuous collision constraints

### Cartesian Position Between Two States
`CartPosConstraint` takes a second variable for the state of its target frame. The source frame of one state is then held at the target frame of another. With a frame on a link with a constant offset $O$, a unit axis $a$ in frame coordinates and a signed distance $d$, a source offset $O$ and a target offset $O\, \mathrm{Trans}(d\,a)$ give

$$T_t = \mathrm{FK}(q_t)\, O\, \mathrm{Trans}(d\,a), \qquad T_s = \mathrm{FK}(q_s)\, O,$$

and the six rows are the pose of $T_s$ in the coordinates of $T_t$: the translation $R_t^\top (p_s - p_t)$ and the rotation vector of $R_t^\top R_s$. All rows zero means the source frame has the orientation of the target frame and sits at $d\,a$ in the coordinates of $\mathrm{FK}(q_t)\, O$.

Use it where a pose is reached with a free rotation, a zero coefficient or a tolerance on a rotation row, and the state before it must lie on an axis of the pose actually reached, as for a straight approach. A Cartesian target fixed for that state follows the nominal pose only.

The analytic Jacobian is exact for both states and the numeric one is their forward difference; either state may come first in the variable set. The rotation rows need the rotation between the two frames to stay below half a turn.

### Cartesian Axis Constraints
Both constrain the direction of a unit axis $a_s$ fixed in a source link relative to a unit axis $a_t$ fixed in a target link. Either link, or both, may move. Rotation about the source axis is free. Both use the source axis expressed in target link coordinates,

$$v(q) = R_t(q)^\top R_s(q) a_s, \qquad \frac{\partial v}{\partial q} = -R_t^\top \left[ R_s a_s \right]_\times (J_{\omega,s} - J_{\omega,t})$$

where the Jacobian is exact, built from the angular rows of the links' geometric Jacobians.

* `CartAxisConeConstraint` keeps the angle between the axes within a half angle $\theta \in (0, \pi)$: one row, $\varphi = \mathrm{atan2}(\lVert a_t \times v\rVert, a_t \cdot v) \le \theta$, in radians. Box bounds on `CartPosConstraint`'s rotation-vector error describe a square, never this cone: the inscribed square rejects tilts inside the cone, the circumscribing one accepts tilts outside it. `atan2` keeps full precision near $0$ and $\pi$, where $\arccos(a_t \cdot v)$ does not. $\varphi$ is not differentiable at $0$, which lies strictly inside the cone; the Jacobian there is zero. At $\varphi = \pi$ the direction the joints can move the axis fastest is used.
* `CartAxisAlignConstraint` aligns the axes with two equality rows, the logarithm map of the sphere at $a_t$: $r = \frac{\varphi}{\sin \varphi} P v = 0$, with $P$ the $2 \times 3$ basis perpendicular to $a_t$ fixed in target link coordinates. $\lVert r \rVert = \varphi$, so the only zero is $v = a_t$ and the $\ell_1$ merit decreases monotonically as the tilt shrinks. The simpler rows $P v = 0$ also vanish at $v = -a_t$, and adding $a_t \cdot v \ge 0$ does not help a gradient method: within $\pi/4$ of $-a_t$ the merit decreases towards it. At the solution the Jacobian is $P \partial v / \partial q$, with full rank. Use this instead of a cone with $\theta = 0$, whose gradient vanishes on the feasible set.

`cart_axis_formulation_study_unit` in `trajopt_sqp` compares both against alternative formulations on seeded orientation-only problems with `TrajOptQPProblem` (100 per band, PR2 right arm, macOS arm64):

| formulation | any start: solved, median SQP iterations | start ≥ 150°: solved, median iterations |
|---|---|---|
| align, logarithm map | 99/100, 6 | 100/100, 8 |
| align, $P v = 0$ and $a_t \cdot v \ge 0$ | 85/100, 6 | 0/100 |
| align, `CartPosConstraint` with $r_z$ dropped | 100/100, 6 | 100/100, 8 |
| cone $\theta = 0.2$, `atan2` | 99/100, 5 | 99/100, 8 |
| cone $\theta = 0.2$, $\arccos$ with forward differences | 99/100, 5 | 99/100, 8 |
| cone $\theta = 0.2$, $a_t \cdot v \ge \cos\theta$ | 99/100, 6 | 99/100, 8 |
| cone $\theta = 0.2$, `CartPosConstraint` inscribed box | 100/100, 4 | 100/100, 6 |
| cone $\theta = 0.01$, `atan2` | 99/100, 10 | 99/100, 14 |
| cone $\theta = 0.01$, $\arccos$ with forward differences | 99/100, 10 | 99/100, 14 |
| cone $\theta = 0.01$, $a_t \cdot v \ge \cos\theta$ | 99/100, 12 | 98/100, 14 |
| cone $\theta = 0.01$, `CartPosConstraint` inscribed box | 100/100, 5 | 100/100, 7 |

The new constraints are as robust as the alternatives with the same feasible set, not more; the failures that remain end at local minima against joint limits. The cone's distinguishing property is its feasible set. Tight cones cost more iterations than a box, because a linearizing solver has to approximate a round boundary of curvature $1/\theta$.

### Adding New Constraints
* Fill in only your own block of the Jacobian; its placement in the full Jacobian is handled for you.
* `getCoefficients()` returns exactly one finite, non-negative weight per row, in row order; `0` disables the row. Validate weights where they are set, as the in-tree constraints do.
* `getBounds()` returns an equality or a one-sided bound per row. `TrajOptQPProblem` refuses a set with a row bounded on both sides or on neither, as a constraint and as a cost; split a range into two one-sided rows (`RangeBoundHandling::kSplitToTwoInequalities`).

## Currently Supported Costs
Any constraint set can be used as a cost:

* `TrajOptQPProblem::addCostSet` takes a `CostPenaltyType`, squared or linear (`kAbsolute` and `kHinge` name the same linear penalty), and charges each row for its distance outside its own bounds. A set may mix equality rows with one-sided rows, so a toleranced row is free inside its tolerance and charged outside it. A row bounded on both sides must be split into two one-sided rows, which `CartPosConstraint` and `JointPosConstraint` do by default (`RangeBoundHandling::kSplitToTwoInequalities`).
* The `SquaredCost` and `AbsoluteCost` wrappers turn a constraint set into a `CostTerm` for a `trajopt_ifopt::Problem`.

## Solver
`trajopt_sqp` (in `trajopt_optimizers`) solves these problems with OSQP through [OsqpEigen](https://github.com/gbionics/osqp-eigen/tree/master/include/OsqpEigen), or with [PIQP](https://github.com/PREDICT-EPFL/piqp) through `PIQPSolver` when PIQP is found at build time. It is the only NLP solver: the ifopt dependency, and with it the IPOPT and SNOPT interfaces, was removed.

## TODO

- [ ] Collision plotting callback (`CollisionPlottingCallback::plot` is a stub)

### Additional Solvers

- [ ] [IPOPT](https://github.com/coin-or/Ipopt)
- [ ] [SNOPT](http://www.sbsi-sol-optimize.com/asp/sol_product_snopt.htm)
- [ ] [OptimLib](https://github.com/kthohr/optim)
- [ ] Gurobi QP interface for `trajopt_sqp`
- [ ] [Pagmo2](https://github.com/esa/pagmo2) - "A C++ scientific library for massively parallel optimization"
- [ ] [NOMAD](https://sourceforge.net/projects/nomad-bb-opt/) - LGPL Derivative free
- [ ] [Others](http://plato.asu.edu/sub/nlores.html)

### Core Improvements
- [ ] Add Hessians to the core (upstream request: [ethz-adrl/ifopt#41](https://github.com/ethz-adrl/ifopt/issues/41))
- [ ] Add caching to functions like `Problem::evaluateCostFunction`
