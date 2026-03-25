### 2.5 Challenge and Motivation for GMP

The preceding formulation defines a trajectory planning problem within a highly non-convex feasible set \(C_{\text{total}} = C_{\text{space}} \cap C_{\text{dyn}} \cap C_{\text{ends}}\). The principal challenge arises from the tight coupling between geometric constraints \(C_{\text{space}}\) (workspace bounds and obstacle avoidance) and dynamic constraints \(C_{\text{dyn}}\) (velocity, acceleration, load factor, curvature, etc.), which renders conventional decoupled approaches ineffective.

**The Core Issue: Constraint Processing Order**

Fundamentally, the distinction between GMP and conventional planning methods lies not in *which* constraints are considered, but in the **order** in which they are processed:

- **Conventional approach**: First search for a geometric path satisfying \(C_{\text{space}}\) (collision-free, within workspace), then attempt to enforce \(C_{\text{dyn}}\) (dynamic feasibility) through post-hoc optimization or verification.
- **GMP approach**: First construct motion primitives that inherently satisfy \(C_{\text{dyn}}\), then search for their feasible composition within \(C_{\text{space}}\).

This difference in processing order has profound implications for both computational efficiency and solution quality.

**Why Conventional Order Fails**

When geometric constraints are processed first, the planner operates in a space that is largely **ignorant of the system's physical capabilities**:

1. **Sampling- or lattice-based planners** suffer from extreme inefficiency or dimensionality explosion, as their search is largely blind to the system's differential constraints. They explore geometric paths that may be dynamically unreachable, leading to a high rejection rate during post-hoc feasibility checks.

2. **Trajectory optimization methods** become brittle and initialization-sensitive. The geometric path found in the first stage often violates dynamic constraints, and the optimizer struggles to simultaneously satisfy collision avoidance and non-linear dynamics. This frequently leads to:
   - Convergence failures when the initial geometric guess is dynamically infeasible
   - Suboptimal solutions that over-constrain the trajectory to remain feasible
   - Numerical instabilities when attempting to reconcile conflicting geometric and dynamic requirements

3. **The fundamental mismatch**: The geometric search space \(C_{\text{space}}\) and the dynamically reachable space are fundamentally misaligned. A collision-free geometric path does not guarantee that there exists a dynamically feasible trajectory following that path, especially for strongly-constrained systems like fixed-wing aircraft.

**Why GMP's Order Aligns with Physical Nature**

The GMP approach prioritizes dynamic constraints because **dynamics are the fundamental physical law governing motion**, while geometry is a consequence of that motion. This ordering reflects the causal structure of Newtonian mechanics:

1. **Dynamics determine reachability**: The dynamic constraints \(C_{\text{dyn}}\) fundamentally govern **state-space reachability**—they define which states can be reached from a given initial condition under the system's physical limitations. For a fixed-wing aircraft, the minimum turn radius, maximum climb rate, and speed limits are not arbitrary restrictions but **emergent properties of the system's dynamics**. These constraints determine the **kinematic reachable set** from any given state.

2. **Geometry is a consequence, not a cause**: The geometric path \(P = \{\mathbf{p}_1, \mathbf{p}_2, \ldots, \mathbf{p}_N\}\) is not an independent entity—it is the **spatial projection** of a dynamically feasible state trajectory \(\xi(t) = [\mathbf{p}(t), \mathbf{v}(t)]^\top\). In Newtonian mechanics, position evolves according to \(\dot{\mathbf{p}} = \mathbf{v}\), and velocity evolves according to \(\dot{\mathbf{v}} = \mathbf{a}\), where acceleration \(\mathbf{a}\) is constrained by the system's dynamics. The geometric path is therefore **determined by** the velocity and acceleration profiles, not vice versa.

3. **Causal hierarchy in motion**: The physical causality is clear:
   - **Dynamics** (forces, accelerations) → **Kinematics** (velocities) → **Geometry** (positions)
   
   Processing constraints in the reverse order (geometry first, then dynamics) violates this natural hierarchy and forces the planner to work against the physical structure of the problem.

4. **Reachability as the primary constraint**: For strongly-constrained systems, the dynamically reachable set is often **much smaller** than the geometrically free space. By first constructing motion primitives within the reachable set \(\Xi_{\text{feasible}} \subset C_{\text{dyn}}\), GMP ensures that every candidate solution is physically realizable. The subsequent geometric search (obstacle avoidance) then operates within this **pre-filtered, dynamically feasible subspace**, dramatically reducing the search space and eliminating infeasible candidates before they are even considered.

**The Paradigm Shift**

This leads to our core insight: **for strongly-constrained systems, dynamic feasibility must be an intrinsic property of the search space, not a posterior verification step**. Consequently, the planning problem should be transformed from a constrained search in \(\mathcal{X}\) (the full state space) to a targeted search within a **pre-constructed space of inherently feasible motion primitives** \(\Xi_{\text{feasible}} \subset C_{\text{dyn}}\).

This paradigm shift is the foundation of Guided Morphological Planning (GMP). By embedding dynamics into the atomic units of planning (guided morphologies) and focusing on their feasible composition, GMP directly addresses the coupled nature of the problem while respecting the physical hierarchy of motion. The framework's structure, detailed in Section 3, reflects this ordering: dynamic feasibility is **constructed into** each morphology during generation, and geometric constraints (obstacle avoidance) are handled through **composition and reconstruction** of these dynamically sound building blocks.

