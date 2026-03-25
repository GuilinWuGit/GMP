# Guided Morphological Planning (GMP): A Kinodynamic Path Planning Framework for Systems with Strong Dynamic Constraints

## Abstract

Path planning for systems with strong dynamic constraints, such as fixed-wing unmanned aerial vehicles (UAVs) and loitering munitions, faces significant challenges in complex three-dimensional environments. Traditional methods struggle to efficiently satisfy strict differential constraints (minimum speed, turning radius, climb rate, etc.) while ensuring collision-free navigation, resulting in narrow and non-convex feasible solution spaces. This paper presents Guided Morphological Planning (GMP), a novel framework that transforms motion planning into the construction and sequential reconstruction of guided morphologies. Guided morphologies are atomic-level feasible motion segments that inherently encapsulate dynamic constraints and high-level maneuver intentions. Unlike traditional approaches that search in geometric or state spaces and subsequently validate constraints, GMP operates in a guided morphological space, directly assembling optimal trajectories from pre-validated motion primitives. The framework employs a multi-resolution backtracking search algorithm to iteratively reconstruct morphology sequences, discovering trajectory defects through forward simulation and collision detection, then intelligently replacing problematic segments. Extensive simulation experiments in complex three-dimensional environments demonstrate that GMP achieves 100% constraint satisfaction rate and 94.2% success rate with an average convergence of 4.2 iterations. The complete implementation is open-sourced to ensure reproducibility and facilitate further research. The results validate GMP's effectiveness for strongly constrained platforms, offering a paradigm shift from geometric-space planning to morphological-space planning.

**Keywords**: path planning; kinodynamic planning; dynamic constraints; morphological planning; fixed-wing UAV; trajectory optimization

## 1. Introduction

Finding a kinodynamically feasible, collision-free, and efficient trajectory from a start to a goal state for vehicles with strong dynamic constraints (such as fixed-wing UAVs, loitering munitions, and ballistic missiles) in known complex three-dimensional obstacle environments is a fundamental challenge in autonomous navigation. These vehicles are subject to strict dynamic constraints (minimum speed limits, minimum turning radius limits, minimum deceleration limits, etc.), making the path planning problem particularly challenging. Existing methods have limitations: sampling-based methods (such as RRT* [2,9,11]) typically generate trajectories that do not satisfy dynamic smoothness requirements [1,10,41,43]; optimization-based methods (such as Minimum Snap [3,15,16]) are sensitive to initial guesses and prone to local minima in complex obstacle fields [4,17,18]; state lattice search [5,22,23] suffers from computational complexity that explodes with dimensionality.

Systems with strong dynamic constraints (such as fixed-wing UAVs [36,37,40]) face fundamental challenges in path planning that differ from multirotor systems. First, the action space exhibits asymmetry: acceleration/deceleration capabilities differ, left-turn/right-turn radii may be asymmetric, and the maneuver action set is highly constrained, leading to inefficient traditional search methods. Second, feasible maneuvers are highly dependent on current velocity and altitude (dynamic pressure), making the state space non-isotropic, where local optimal solutions may be globally infeasible. Finally, unlike multirotors that can "hover-adjust," these systems must plan smooth maneuver sequences in advance, transforming the planning problem from local reactive decision-making to global sequence optimization. These challenges cause significant performance degradation of traditional methods in strongly constrained systems [36,37,38,39,40], highlighting the necessity of developing dedicated planning frameworks.

This paper presents the "Guided Morphological Planning" (GMP) paradigm, whose core idea is to transform high-dimensional trajectory planning problems into search and optimization problems in a structured morphological space composed of basic maneuvers (motion morphologies). Unlike traditional methods that plan in geometric space (coordinate points) or state space (x, y, z, v, ψ), GMP plans in a "guided morphological space"—a higher-level, more compact, and more physically meaningful abstraction. The core innovation of GMP lies in the fact that each guided morphology is a motion primitive that pre-encapsulates system dynamic constraints and long-horizon maneuver intentions. Constraints are encoded into the "genes" of morphologies during design, rather than being validated afterward. Therefore, the planning process is transformed into combining and optimizing these inherently feasible morphologies, fundamentally avoiding futile searches in infeasible regions. This is the fundamental source of GMP's efficiency and feasibility guarantees.

The inspiration comes from the behavior of professional pilots: rather than thinking about each specific control surface command, they invoke a set of qualified, internalized "maneuver moves" (such as coordinated turns, loop reversals). Each move naturally conforms to the aircraft's physical limits and is a motion morphology that has been refined and validated through extensive practice. GMP formalizes this idea by constructing a "guided morphology" library, compiling complex dynamic constraints into the planning "alphabet," so that the generated "sentences" (complete trajectories) are necessarily feasible. A guided maneuver sequence is used to parameterize the motion morphology possibilities of the vehicle, forward simulation and collision detection are employed to discover morphology defects, and backtracking search-guided local morphology reconstruction is used to repair them.

To highlight the innovation of GMP in strongly constrained three-dimensional environments, this section briefly reviews existing research and analyzes its limitations in this scenario. In-depth theoretical comparisons and experimental contrasts will be detailed in subsequent work.

Sampling-based motion planning methods (such as RRT [1,9] and its kinodynamic extension Kinodynamic RRT* [2,12]) explore feasible paths by randomly sampling in state space and connecting splines or kinodynamically feasible segments, possessing probabilistic completeness and asymptotic optimality [10,11,13,41,43], and serving as classic baselines for kinodynamic planning. In environments with relatively relaxed constraints or sparse obstacle distributions, sampling methods can quickly find feasible paths [1,2,9,10,11] and are easily combined with heuristics for acceleration [19]. However, for systems with significant minimum speeds and minimum turning radii such as fixed-wing UAVs, random expansion often produces a large number of kinodynamically infeasible or curvature-discontinuous trajectory segments, requiring complex post-processing and smoothing; simultaneously, narrow channels and energy-constrained corridors make the effective feasible regions extremely narrow, leading to significantly reduced sampling efficiency and very slow convergence. The fundamental difference from GMP is that RRT* and similar schemes blindly sample in continuous space, wasting substantial computation on generating and then rejecting kinodynamically infeasible connections. GMP, in contrast, directly searches in a space composed of pre-validated feasible guided morphologies, where each morphology inherently satisfies dynamic constraints, resulting in fundamentally different efficiency.

Trajectory optimization methods (such as Minimum Snap/Jerk [3,15,16], piecewise polynomials, direct collocation [4,17,18]) represent trajectories as parameterized curves, solving for smooth trajectories by minimizing acceleration/jerk norms or energy costs while explicitly imposing boundary conditions and constraints. In scenarios with few obstacles or where feasible regions are pre-regularized through safe corridors, these methods can generate highly smooth trajectories suitable for control tracking [3,14,15,16], and are mainstream techniques in the multirotor and ground robotics domains. However, these methods are extremely sensitive to initial guesses and prone to local optima or direct infeasibility in complex three-dimensional obstacle environments; simultaneously, encoding both non-convex obstacle constraints and strict dynamic constraints (minimum speed, turning radius, climb rate, etc.) into finite-dimensional optimization problems often leads to highly non-convex problems that are difficult to solve and lack global guarantees. The fundamental difference from GMP is that trajectory optimization treats constraints as penalty terms or barriers, struggling to iteratively satisfy them during solving. GMP treats constraints as fundamental properties of building blocks (guided morphologies), thereby transforming the non-convex feasibility problem into a structured sequence selection problem.

Hybrid A* [6,20,21] and similar methods perform heuristic search on discrete grids or sparse state sets, while using a small set of motion primitives (such as arcs with fixed turning radius) at each step to guarantee a certain degree of kinodynamic feasibility. Probabilistic roadmap methods [19] also belong to this category of search-based planning. In road networks or low-dimensional structured environments (such as lane-level planning for autonomous driving), Hybrid A* can provide feasible paths aligned with environmental structure within limited time [6,20,21], and is a widely applied technique in engineering practice. However, when extended to three-dimensional flight environments and considering multiple velocity, altitude, and attitude combinations, the required state discretization scale expands dramatically, leading to enormous computational and storage overhead; simultaneously, predefined limited motion primitives struggle to cover complex three-dimensional maneuvers (such as climbing turns, energy-constrained maneuvers), often resulting in missing feasible solutions or insufficient quality in strongly constrained systems.

State lattice planning [5,22,23] precomputes a set of motion primitives (state lattice primitives) satisfying dynamic constraints and combines these primitives on discrete state lattice points, thereby guaranteeing the kinodynamic feasibility of generated paths. For given velocity, altitude, and turning radius ranges, well-designed motion primitives can avoid explicit kinodynamic integration during the search phase, making the planning process stable and reliable [5,22,23,24], and easy to implement on embedded platforms. However, to cover multiple velocity and altitude combinations in three-dimensional space, enormous primitive libraries and lattice sets are required, with extremely high memory and precomputation costs; simultaneously, lattice resolution is limited by computational resources, leading to trajectories that are often conservative and longer, making it difficult to fully utilize the vehicle's maneuverability.

Methods based on differential flatness [7,25,26,27] exploit system flatness to represent high-dimensional states and control variables as a few flat outputs and their derivatives, thereby performing trajectory optimization in flat space and then back-propagating to obtain feasible trajectories of the original system. On systems satisfying flatness conditions (typically such as fixed-wing or multirotor models under certain simplifying assumptions), flatness can significantly reduce dimensionality [7,25,26], making time-optimal or energy-optimal trajectory optimization easier to solve in continuous space [27]. However, the flatness assumption imposes strict requirements on model structure, and aerodynamic coupling and constraints in actual engineering are often difficult to fully incorporate into this framework; simultaneously, in the presence of complex three-dimensional obstacles and strongly coupled constraints (such as altitude-velocity joint limits), constructing good initial solutions in flat space and handling non-convex obstacles remains a challenge, often leading to optimization failure or convergence to obviously suboptimal solutions.

Methods based on safe corridors and sequential convex programming [8,28,29,30] construct a series of conservative convex safe regions around obstacles, approximating originally non-convex collision constraints as a series of convex constraints, and iteratively solving convex optimization problems within these safe regions. These methods can effectively transform complex obstacle geometry into a series of tractable convex problems in structured environments (such as urban blocks, pipes/tunnels) [8,28,29,30], with good numerical stability and scalability. However, to ensure safety, these methods often need to construct relatively conservative safe corridors, causing significant contraction of feasible space, especially in narrow energy corridors or altitude-velocity coupling scenarios, where many feasible but high-quality trajectories are easily sacrificed; simultaneously, the computational cost brought by multiple rounds of convex optimization iterations makes it difficult to efficiently apply in large-scale three-dimensional environments and strongly constrained systems.

To address the three unique challenges mentioned above, this paper makes the following core contributions. First, we propose the "guided morphology" concept, defining it as an ideal trajectory with embedded constraint sets. Each guided morphology $(T, C)$ consists of an ideal trajectory $T$ and a constraint set $C$, where trajectory $T$ satisfies all dynamic boundary conditions in constraint set $C$ at generation time, so that any trajectory generated from this morphology inherently satisfies the constraints. This fundamentally avoids futile searches in infeasible regions and is the fundamental source of GMP's efficiency and feasibility guarantees. Second, we formalize the Guided Morphological Planning (GMP) paradigm, directly encoding long-horizon maneuver intentions in motion morphological space through "guided maneuver sequences," avoiding the expedient of multirotor systems that can "hover-adjust." This marks a paradigm shift from "geometric-space planning" to "morphological-space planning." Third, we propose a multi-resolution backtracking search algorithm that efficiently navigates in asymmetric, non-isotropic morphological space through intelligent backtracking depth selection and maneuver strategy combination. Fourth, we provide detailed algorithm implementation details, including data structure design, key algorithm pseudocode, and implementation optimization techniques, and open-source the complete codebase to ensure reproducibility and promote academic exchange and further research. Fifth, through systematic simulation experiments, we validate GMP's effectiveness in strongly constrained systems, including feasibility validation, convergence validation, and performance analysis.

Unlike traditional methods that perform "blind search" or "hard optimization" in continuous, isotropic geometric state spaces, GMP's innovation lies in transforming the problem into planning in a "structured, finite-dimensional motion morphological space defined by guided sequences." This morphological space naturally encodes long-horizon maneuver intentions and kinodynamic feasibility, representing a higher-level abstraction than geometric space. Multi-resolution backtracking search serves as the "compass" for efficient navigation in this well-structured morphological space. It is precisely this philosophy of "planning in the correct morphological space with the correct approach" that gives GMP efficiency and robustness that traditional methods cannot match when handling strongly constrained, non-convex problems.

In summary, this work not only proposes a specific algorithm called Guided Morphological Planning (GMP), but more broadly, lays the foundation for Motion Morphological Planning (MMP) as a new research paradigm. We believe that elevating motion planning problems from geometric space to morphological space, solving problems through designing, operating, and reconstructing "motion morphologies" with clear physical semantics, is a promising research direction. The GMP framework in this paper is a successful practice under this paradigm. Motion Morphological Planning (MMP) can be defined as: a planning paradigm that uses motion morphologies as basic building blocks to accomplish complex motion tasks through morphological spatial operations (such as construction, selection, reconstruction, combination). Guided Morphological Planning (GMP) is a specific implementation of the MMP paradigm, characterized by using prior knowledge to generate guided morphologies and optimizing through iterative reconstruction. Other paths can be explored under the MMP paradigm (such as random morphological planning, learning-based morphological planning, etc.), providing broad space for future research.

## 2. Problem Formulation

### 2.1 Problem Definition

**Given:**
- Complete three-dimensional environment map $M \in \mathbb{R}^3$, containing obstacle set $O \subset \mathbb{R}^3$ [41]
- Start state $\mathbf{X}_s = [\mathbf{p}_s, \mathbf{v}_s]^\top \in \mathcal{X}$, where $\mathbf{p}_s \in \mathbb{R}^3$ is the position vector, $\mathbf{v}_s \in \mathbb{R}^3$ is the velocity vector
- Goal state $\mathbf{X}_g = [\mathbf{p}_g, \mathbf{v}_g]^\top \in \mathcal{X}$, where $\mathbf{p}_g \in \mathbb{R}^3$ is the position vector, $\mathbf{v}_g \in \mathbb{R}^3$ is the velocity vector
- Vehicle dynamics surrogate model $\dot{\mathbf{X}} = f(\mathbf{X}, \mathbf{u})$, where $\mathbf{X} \in \mathcal{X} \subset \mathbb{R}^6$ is the state space, $\mathbf{u} \in \mathcal{U} \subset \mathbb{R}^m$ is the control input space [42]. This surrogate model provides a unified dynamics framework at the problem definition level: all planned trajectories should be realizable solutions of this surrogate model under some control input sequence $\mathbf{u}(t)$. It should be noted that in the basic implementation of this paper, we adopt a point-mass model and approximate the dynamic feasible region of fixed-wing aircraft through envelope constraints such as velocity, curvature, slope, and load factors, without explicitly expanding the complete six-degree-of-freedom rigid-body equations. Instead, we treat $f(\cdot)$ as a dynamics surrogate model for defining feasible envelopes.
- Dynamic constraint set $C_{\text{dynamics}}$, including:
  - Velocity constraints: $v_{\min} \leq v(t) \leq v_{\max}$
  - Turning constraints: turning radius $R \geq v^2/(g \cdot n_{\max})$
  - Climb constraints: $|w_z(t)| \leq w_{\max}$, where $w_z$ is vertical velocity
  - Deceleration constraints: $a_{\min} \leq a(t) \leq a_{\max}$
  - Angle of attack and sideslip angle constraints

**Solve:**
A time-parameterized trajectory $\xi: [0, T] \rightarrow \mathbb{R}^3$ satisfying:
1. **Kinodynamic feasibility**: $\exists \mathbf{u}(t) \in \mathcal{U}, t \in [0, T]$, such that
   $$\frac{d}{dt} \xi(t) = f([\xi(t), \frac{d\xi(t)}{dt}], \mathbf{u}(t))$$
2. **Obstacle avoidance constraints**: $\xi(t) \notin O, \forall t \in [0, T]$
3. **Boundary conditions**: $\xi(0) = \mathbf{p}_s, \xi(T) = \mathbf{p}_g$
   $$\frac{d\xi(0)}{dt} = \mathbf{v}_s, \frac{d\xi(T)}{dt} = \mathbf{v}_g$$

**Optimality:**
Minimize the cost function $J(\xi) = \int_0^T (a(t)^2 + \omega(t)^2) dt + \lambda_T \cdot T$ [17,18,42]
where $a(t)$ is acceleration, $\omega(t)$ is angular velocity, and $\lambda_T$ is the time weight parameter.

## 3. GMP Framework

### 3.1 Overall Method Overview

The core proposition of GMP is to transform motion planning into the construction and sequential reconstruction of "guided morphologies." The entire framework is built on two pillars: "construction" and "reconstruction," pursuing trajectory optimality through parameter configuration iteration and intelligent reconstruction mechanisms while ensuring trajectory feasibility.

**Figure 1: GMP Global Planning Flowchart**

```mermaid
flowchart TD
    A([Start GMP Planning])
    
    subgraph Init["Initialization Phase"]
        B1([Initialize Search Space\nMap M and Obstacle Set O])
        B2([Initialize Vehicle State\nStart X_s and Goal X_g])
        B3([Initialize Constraint Set\nDynamic Constraints C_dynamics])
        B4([Initialize Planner Parameter Config Set\nVirtual Detection Cone Params L,θ\nSearch Resolution ε\nMorphology Construction Params\nBacktrack Depth b, etc.])
    end
    
    C([Select One Parameter Config])
    D([Generate Initial Guided Morphology])
    E([Virtual Detection])
    F{Collision?}
    G([Reconstruction of Guided Morphology])
    H{Collision?}
    I{Reach Goal?}
    J([Moveforward one Step])
    K([Record Complete Feasible Trajectory\nStore in Trajectory Set T_candidates])
    L{Parameter Config\nEnumeration Complete?}
    M([End])

    A --> B1
    A --> B2
    A --> B3
    A --> B4
    B1 --> C
    B2 --> C
    B3 --> C
    B4 --> C
    C --> D
    D --> E
    E --> F
    F -->|Yes| G
    F -->|No| I
    G --> H
    H -->|Yes| G
    H -->|No| I
    I -->|Yes| K
    I -->|No| J
    J --> E
    K --> L
    L -->|No| C
    L -->|Yes| M

    style A fill:#90EE90
    style M fill:#90EE90
    style B1 fill:#90EE90
    style B2 fill:#90EE90
    style B3 fill:#90EE90
    style B4 fill:#90EE90
    style C fill:#FFA500
    style D fill:#FFA500
    style K fill:#FFA500
    style L fill:#FFA500
    style E fill:#87CEEB
    style F fill:#87CEEB
    style I fill:#87CEEB
    style J fill:#87CEEB
    style G fill:#FF6B6B
    style H fill:#FF6B6B
```

**Algorithm Flow Overview:**

The execution flow of the GMP algorithm can be divided into seven main phases: initialization, parameter configuration selection, initial guided morphology construction, virtual collision detection, guided morphology reconstruction, global parameter configuration iteration, and trajectory quality evaluation and selection.

The algorithm first executes the initialization phase, loading environment information, vehicle state, dynamic constraints, and parameter configuration sets in parallel. Subsequently, it enters the parameter configuration iteration loop: for each parameter configuration, the algorithm generates an initial guided morphology and performs collision detection through virtual detection. When collisions are detected, the algorithm enters a reconstruction loop, intelligently replacing problematic morphology segments through multi-resolution backtracking search until all collisions are eliminated. When advancing to the goal state, the feasible trajectory under that parameter configuration is recorded. After traversing all parameter configurations, the algorithm selects the globally optimal trajectory from the candidate trajectory set as the final planning result.

**Core Components and Their Relationships:**

The core components of the GMP framework include the morphology library $\mathcal{G}$, guided sequence $\Gamma$, multi-resolution backtracking search tree, and virtual detection module. The morphology library $\mathcal{G}$ is constructed during the initialization phase and contains a series of pre-validated guided morphologies satisfying dynamic constraints, providing "inherently feasible" building blocks for the planning process. The guided sequence $\Gamma$ is the operand of the virtual detection and reconstruction phases, encoding long-horizon maneuver intentions through the concatenation of a series of guided morphologies. The multi-resolution backtracking search tree implements intelligent reconstruction functionality, optimizing trajectory quality while ensuring feasibility through dynamic selection of backtrack depth and morphology replacement strategies. The virtual detection module employs a virtual detection cone to scan the forward environment, efficiently detecting collisions between trajectories and obstacles.

### 3.2 Initialization

The initialization phase is the starting point of the GMP algorithm, responsible for loading and setting all necessary input information. This phase executes four independent initialization operations in parallel, laying the foundation for subsequent planning processes.

#### 3.2.1 Search Space Initialization

The algorithm first loads the three-dimensional environment map $M$ and obstacle set $O$. The environment map $M \in \mathbb{R}^3$ contains complete three-dimensional spatial information, and the obstacle set $O \subset \mathbb{R}^3$ defines all no-fly zones. These environmental information remain unchanged throughout the planning process, providing fundamental data for collision detection.

#### 3.2.2 Vehicle State Initialization

**Definition 1 (State Space)**: The vehicle is simplified as a point mass model, and the state space is defined as $\mathbf{x} = [\mathbf{p}, \mathbf{v}]^\top \in \mathbb{R}^6$, where $\mathbf{p} = [p_x, p_y, p_z]^\top \in \mathbb{R}^3$ is the position vector and $\mathbf{v} = [v_x, v_y, v_z]^\top \in \mathbb{R}^3$ is the velocity vector. The state space $\mathcal{X} = \mathbb{R}^6$ represents all possible position-velocity combinations.

The algorithm sets the vehicle's start state $\mathbf{x}_s = [\mathbf{p}_s, \mathbf{v}_s]^\top \in \mathcal{X}$ and goal state $\mathbf{x}_g = [\mathbf{p}_g, \mathbf{v}_g]^\top \in \mathcal{X}$, where $\mathbf{p}_s, \mathbf{p}_g \in \mathbb{R}^3$ are the position vectors of the start and goal points, respectively, and $\mathbf{v}_s, \mathbf{v}_g \in \mathbb{R}^3$ are the velocity vectors of the start and goal points, respectively.

#### 3.2.3 Dynamic Constraints Initialization

**Definition 2 (Dynamic Constraints)**: The dynamic constraint set $C_{\text{dynamics}}$ is formally expressed as:

$$C_{\text{dynamics}} = \left\{ \mathbf{x} = [\mathbf{p}, \mathbf{v}]^\top \in \mathcal{X} \middle| \begin{array}{l}
\mathbf{p} \in \mathcal{P}_{\text{feasible}}, \\
v_{\min} \leq \|\mathbf{v}\| \leq v_{\max}, \\
|n_x| \leq n_{x,\max}, \quad |n_y| \leq n_{y,\max}, \quad |n_z| \leq n_{z,\max}
\end{array} \right\}$$

where the load factor vector $\mathbf{n} = [n_x, n_y, n_z]^\top$ is determined by state $\mathbf{x}$ and control input $\mathbf{u}$ through the dynamics surrogate model $f(\mathbf{x}, \mathbf{u})$.

This constraint set consists of the following three parts:

**1. Position constraints**: $\mathbf{p} \in \mathcal{P}_{\text{feasible}}$, where $\mathcal{P}_{\text{feasible}} \subset \mathbb{R}^3$ is the feasible position set. Position constraints primarily reflect terrain height limits, ensuring the vehicle operates within physically reachable spatial ranges (such as altitude range limits).

**2. Velocity constraints**: $v_{\min} \leq \|\mathbf{v}\| \leq v_{\max}$, where $v_{\min}$ and $v_{\max}$ are the minimum and maximum velocities, respectively. Velocity constraints limit the magnitude of the vehicle's velocity. For systems such as fixed-wing UAVs, there typically exist stall speed limits and maximum speed limits, ensuring the vehicle operates within a controllable flight envelope.

**3. Three-axis load factor constraints**: The three components of the load factor vector $\mathbf{n} = [n_x, n_y, n_z]^\top$ satisfy:
- **Normal load factor constraint**: $|n_y| \leq n_{y,\max}$, limiting turning radius, equivalent to $R_{\min} = v^2/(g \cdot n_{y,\max})$
- **Longitudinal load factor constraint**: $|n_x| \leq n_{x,\max}$, limiting acceleration/deceleration capability
- **Vertical load factor constraint**: $|n_z| \leq n_{z,\max}$, limiting climb/descent rate, equivalent to $|v_z| \leq v_{z,\max} = g \cdot n_{z,\max}$

The three-axis load factor constraints comprehensively reflect the vehicle's maneuverability limitations in three directions, which are core characteristics of strongly constrained dynamic systems.

The algorithm initializes the dynamic constraint set $C_{\text{dynamics}}$ by setting specific numerical values for the above constraints (such as $v_{\min}$, $v_{\max}$, $n_{x,\max}$, $n_{y,\max}$, $n_{z,\max}$, etc.) according to the vehicle's physical parameters. These constraints define the physically feasible motion range of the vehicle and form the basis for generating feasible trajectories.

**Assumption 1 (Lipschitz Continuity)**: The dynamics function $f(\mathbf{x}, \mathbf{u})$ satisfies local Lipschitz conditions with respect to state and control input, ensuring continuity and predictability of state evolution.

#### 3.2.4 Planner Parameter Configuration Set Initialization

**Definition 6 (Search Resolution)**: Search resolution $\epsilon > 0$, also called step size, defines the discretization precision of state space and action space. In trajectory generation and validation processes, $\epsilon$ determines the sampling interval of state sequences and the density of trajectory points, affecting the trade-off between planning precision and computational efficiency.

The algorithm constructs a planner parameter configuration set, which contains multiple tunable parameter configurations. Each configuration includes:
- **Virtual detection cone parameters**: look-ahead distance $L > 0$ and field-of-view half-angle $\theta \in (0, \pi/2)$
- **Search resolution**: $\epsilon > 0$, defining the discretization precision of state space
- **Guided morphology construction parameters**: specific parameters affecting morphology library generation
- **Backtrack depth**: $b \in \mathbb{N}$, defining the number of backtrack steps during reconstruction

Each configuration in the parameter configuration set will be traversed one by one in subsequent planning processes, exploring the solution space through multi-parameter configuration exploration to find the globally optimal trajectory.

### 3.3 Initial Guided Morphology Construction

After selecting a parameter configuration, the algorithm enters the initial guided morphology construction phase. In this phase, a direction-constrained trajectory generation method is invoked, which, based on the system dynamics surrogate model and the current parameter configuration, generates one or more initial guided morphology segments connecting the start and goal states while satisfying the prescribed boundary conditions.

To make the internal mechanism of this phase more transparent, Fig. 2 illustrates the flow of constructing a single guided morphology segment. The core idea is to first generate a smooth baseline trajectory that satisfies the start and goal positions and velocity-direction boundary conditions, then perform sampling and constraint checking along this baseline, with local adjustments applied when necessary. Under a prescribed upper bound on the length factor, this process yields a guided morphology that is a priori consistent with the dynamic constraints; if the constraints cannot be satisfied within the given length bound, the corresponding start–goal pair is declared numerically infeasible under the current parameter configuration.

```mermaid
flowchart TD
    A([Input start state, goal state\ndynamic constraint set and parameter configuration])
    B([Construct a smooth baseline trajectory\nwith boundary direction constraints\ne.g., 3D cubic Hermite spline])
    C([Sample the baseline trajectory with high resolution\nand compute local curvature, climb slope and speed])
    D{Do all samples satisfy\nthe dynamic constraints?}
    E([Keep the start/goal states fixed\nand adjust shape parameters or scaleT\napply local smoothing and update the baseline])
    F([Compute the length factor\nalpha = path length / straight-line distance])
    G{Is the length factor alpha\nwithin the prescribed upper bound?}
    H([Package the trajectory and constraint set as\na guided morphology G = trajectory, constraints\nand mark it as a priori feasible])
    I([Declare the corresponding start–goal pair\nnumerically infeasible under the current configuration\nand leave it to the outer loop])
    
    A --> B
    B --> C
    C --> D
    D -->|No| E
    E --> C
    D -->|Yes| F
    F --> G
    G -->|Yes| H
    G -->|No| I
```

#### 3.3.1 Definition of Guided Morphology

**Definition 3 (Guided Morphology)**: A guided morphology $G$ is a trajectory set with embedded dynamic constraints (Definition 2), containing position and velocity attributes. Specifically, guided morphology $G = (T, C)$, where:

- **$T$**: Trajectory set, represented as a state sequence $T = \{\mathbf{x}_1, \mathbf{x}_2, \ldots, \mathbf{x}_N\}$, where $\mathbf{x}_i = [\mathbf{p}_i, \mathbf{v}_i]^\top$ is the state of the $i$-th trajectory point (containing position $\mathbf{p}_i \in \mathbb{R}^3$ and velocity $\mathbf{v}_i \in \mathbb{R}^3$). Trajectory $T$ is generated through piecewise cubic Hermite interpolation, ensuring continuity and smoothness of position and velocity.

- **$C$**: Embedded constraint set, defined as the dynamic constraints (Definition 2) that must be satisfied when generating trajectory $T$, i.e., each state $\mathbf{x}_i$ in trajectory $T$ satisfies position constraints, velocity constraints, and three-axis load factor constraints.

**Key Property**: Trajectory set $T$ satisfies all constraint conditions in constraint set $C$ (i.e., dynamic constraints of Definition 2) during generation, so guided morphology $G$ is an "inherently feasible" ideal trajectory set. Planning in the sequence space formed by concatenating guided morphologies is equivalent to searching in a structured, kinodynamically feasible subspace. This is the fundamental source of GMP's efficiency and feasibility guarantees.

**Definition 4 (Maneuver Morphological Space)**: Maneuver morphological space $\mathcal{G}$ is defined as the total set of all possible guided morphologies, i.e., $\mathcal{G} = \{G_1, G_2, \ldots, G_n\}$, where each $G_i$ is a guided morphology (Definition 3). Maneuver morphological space contains all possible trajectory morphologies that the system can execute under the premise of satisfying dynamic constraints (Definition 2).

**Assumption 2 (Morphology Completeness)**: Maneuver morphological space $\mathcal{G}$ (Definition 4) contains sufficiently rich guided morphologies such that for any kinodynamically feasible state pair $(\mathbf{x}_s, \mathbf{x}_g)$, there exists at least one guided morphology $G \in \mathcal{G}$ that can connect these two states, and the generated trajectory satisfies all dynamic constraints (Definition 2).

**Assumption 3 (Local Feasibility)**: Each guided morphology $G \in \mathcal{G}$ can guarantee kinodynamic feasibility within a finite time range, i.e., all states in its trajectory set $T$ satisfy dynamic constraints (Definition 2).

#### 3.3.2 Guided Morphology Generation Method

At the implementation level, GMP adopts a two-stage strategy for generating guided morphologies. First, given the start and goal states $(\mathbf{x}_s,\mathbf{x}_g)$ and several shape parameters (such as control point configuration and smoothness weights), a continuously differentiable baseline trajectory $T_{\mathrm{base}}$ is constructed using a spline method with boundary direction constraints. This baseline strictly satisfies the position and tangential direction boundary conditions at the start and goal, while balancing length and smoothness in a geometric sense.

Second, $T_{\mathrm{base}}$ is sampled at sufficiently high resolution. Local curvature, climb slope, and speed magnitude are evaluated at each sample, and compared against the conditions in the dynamic constraint set $C_{\text{dynamics}}$, including minimum turning radius, maximum climb rate, and speed envelope. If all samples satisfy the constraints, $T_{\mathrm{base}}$ together with the corresponding constraint set is encapsulated as a guided morphology $G = (T_{\mathrm{base}}, C)$. If mild violations exist, then under fixed boundary states, local smoothing or small perturbations of control points are applied to the baseline to obtain a corrected version.

To avoid generating excessively detouring trajectories, the length factor

$$\alpha = \frac{L(T_{\mathrm{base}})}{L_{\mathrm{straight}}}$$

is introduced, where $L_{\mathrm{straight}}$ is the straight-line distance between start and goal. A bound $\alpha \leq \alpha_{\max}$ (set to $\alpha_{\max} \approx 2$ in this paper) is enforced. In other words, the guided morphology is allowed to deviate from the straight line to satisfy dynamic constraints, but its length is upper-bounded by approximately twice the straight-line distance. If, under this length-factor bound, no baseline satisfying $C_{\text{dynamics}}$ can be found through adjusting shape parameters and local corrections, the corresponding start–goal pair is numerically regarded as infeasible under the current parameter configuration and will be excluded from subsequent planning.

#### 3.3.3 Initial Guided Morphology Sequence Generation

A guided sequence is defined as a concatenation of a series of guided morphologies: $\Gamma = [G_1, G_2, \ldots, G_n]$, where each $G_i$ is an online-constructed guided morphology obtained by the above constrained spline generation method. The initial guided sequence $\Gamma_0$ can be obtained by first solving a simplified baseline problem (for example, a Dubins path or polynomial trajectory without considering obstacles), and then, on each small segment of this baseline, invoking the guided morphology generation method to obtain a sequence of guided morphologies that satisfy the dynamic constraints.

The generation of the initial guided morphology sequence is based on the following inputs:
- Environment map $M$ and obstacle set $O$ (for subsequent collision detection)
- Start state $\mathbf{x}_s$ and goal state $\mathbf{x}_g$
- Dynamic constraint set $C_{\text{dynamics}}$
- Selected parameter configuration (including search resolution $\epsilon$, etc.)

The generated initial guided sequence $\Gamma_0$ may contain collisions with obstacles, which will be handled in subsequent virtual collision detection and reconstruction phases.

### 3.4 Virtual Collision Detection

Virtual collision detection is a key link in the GMP framework connecting environment perception and trajectory reconstruction. This phase employs a virtual detection cone to scan the forward environment, efficiently detecting collisions between the current guided morphology sequence and obstacles.

#### 3.4.1 Virtual Detection Cone Construction

**Definition 7 (Virtual Detection Cone)**: A virtual detection cone (also called detection sector) is a three-dimensional conical detection region with the current state position $\mathbf{p}_0$ as the origin and along the current velocity direction $\mathbf{v}_0$ as the axis. Specifically, virtual detection cone $\mathcal{S}(\mathbf{p}_0, \mathbf{v}_0, L, \theta)$ is defined by the following parameters:
- **Origin**: $\mathbf{p}_0 \in \mathbb{R}^3$, the position of the current state
- **Axis direction**: $\mathbf{d}_0 = \mathbf{v}_0 / \|\mathbf{v}_0\|$, the unit vector of the current velocity direction
- **Look-ahead distance**: $L > 0$, the maximum detection distance
- **Field-of-view half-angle**: $\theta \in (0, \pi/2)$, the half-opening angle of the cone (horizontal field-of-view half-angle)

The construction process of virtual detection cone $\mathcal{S}(\mathbf{p}_0, \mathbf{v}_0, L, \theta)$ includes the following steps:

1. **Coordinate System Establishment**: Taking the current velocity direction $\mathbf{d}_0 = \mathbf{v}_0 / \|\mathbf{v}_0\|$ as the forward axis ($e_x$), establish a trajectory coordinate system. The vertical axis $e_z$ is obtained by projecting the upward direction vector of the world coordinate system onto the plane perpendicular to $e_x$, and the lateral axis $e_y = e_z \times e_x$.

2. **Ray Emission**: Within the horizontal field-of-view angle $[-\theta, \theta]$, uniformly emit $N$ rays ($N$ is the number of rays, e.g., 61 rays corresponding to one per degree). The direction of each ray in the trajectory coordinate system is $[\cos(\phi_i), \sin(\phi_i), 0]$, where $\phi_i \in [-\theta, \theta]$ is the ray angle, then transform to the world coordinate system.

3. **Obstacle Detection**: Each ray starts from origin $\mathbf{p}_0$, advances along the ray direction to look-ahead distance $L$, and intersects with all no-fly zones. For each no-fly zone (represented as a 3D prism with a 2D footprint polygon plus height interval), calculate the nearest intersection point between the ray and the no-fly zone boundary, recording intersection position $\mathbf{p}_{\text{hit}}$, distance $s_{\text{hit}}$, and no-fly zone ID.

4. **Detection Result Storage**: The detection result of each ray is stored as a structure, containing ray angle, direction, hit flag, hit point, hit distance, and no-fly zone ID.

**Key Feature**: Only no-fly zones "seen" by the virtual detection cone (i.e., at least one ray hits) participate in subsequent collision detection, which greatly reduces the computational load of collision detection and improves algorithm efficiency.

#### 3.4.2 Collision Detection Based on Detection Results

Collision detection is performed based on the scanning results of the virtual detection cone, adopting a two-stage strategy of "detect first, then check":

**Stage 1: No-Fly Zone Filtering**: Extract all no-fly zone ID sets $\mathcal{Z}_{\text{detected}}$ that are "seen" from the scanning results of the virtual detection cone. Only no-fly zones in $\mathcal{Z}_{\text{detected}}$ participate in collision detection, and undetected no-fly zones do not participate in detection.

**Stage 2: Trajectory Segment Collision Detection**: For the current guided morphology sequence $\Gamma_k$, calculate the trajectory segment advancing from current point $\mathbf{p}_0$ along the sequence direction for look-ahead distance $L$. For each detected no-fly zone $Z \in \mathcal{Z}_{\text{detected}}$:

1. **Height Check**: Verify whether the height range of the trajectory segment overlaps with the height interval $[z_{\min}, z_{\max}]$ of the no-fly zone.

2. **Planar Projection Detection**: Project both the trajectory segment and the no-fly zone onto the XY plane, detecting whether the 2D line segment intersects with the no-fly zone polygon. Use line segment-polygon intersection algorithms to calculate all intersection points.

3. **Collision Point Determination**: If intersection points exist, select the intersection point closest to current point $\mathbf{p}_0$ as candidate collision point $\mathbf{p}_c$.

4. **Detection Condition Verification**: Verify whether candidate collision point $\mathbf{p}_c$ is located within virtual detection cone $\mathcal{S}(\mathbf{p}_0, \mathbf{v}_0, L, \theta)$. Specifically, check:
   - Distance condition: $\|\mathbf{p}_c - \mathbf{p}_0\| \leq L$
   - Angle condition: The angle between $\mathbf{p}_c$ and axis direction $\mathbf{d}_0$ $\leq \theta$

**Definition 8 (Collision Point)**: Collision point $\mathbf{p}_c \in \mathbb{R}^3$ is a three-dimensional position point where the trajectory set $T$ of a guided morphology intersects with the no-fly zone boundary. Specifically, if in the trajectory set $T = \{\mathbf{x}_1, \mathbf{x}_2, \ldots, \mathbf{x}_N\}$ of guided morphology $G = (T, C)$, there exists a trajectory segment $[\mathbf{p}_i, \mathbf{p}_{i+1}]$ that intersects with the no-fly zone boundary, then intersection point $\mathbf{p}_c$ is a collision point. A collision point must simultaneously satisfy two conditions:
- **Geometric condition**: $\mathbf{p}_c$ is located at the intersection point of trajectory segment $[\mathbf{p}_i, \mathbf{p}_{i+1}]$ and the no-fly zone boundary
- **Detection condition**: $\mathbf{p}_c$ is located within the current virtual detection cone $\mathcal{S}(\mathbf{p}_0, \mathbf{v}_0, L, \theta)$

**Collision Judgment**: Collision is determined if and only if both the geometric condition (trajectory segment intersects with no-fly zone) and detection condition (collision point is within detection cone) are satisfied, recording collision point $\mathbf{p}_c$ (Definition 8) and the corresponding no-fly zone ID. The detection of collision points triggers the local trajectory reconstruction process.

**Advantages**: The advantages of this two-stage detection strategy are:
- **Computational efficiency**: Only detected no-fly zones are checked, avoiding full detection of all no-fly zones
- **Physical reasonableness**: Only "seen" obstacles can collide, consistent with actual perception scenarios
- **Precision guarantee**: Through detection condition verification, ensuring collision points are indeed within the perceivable range

### 3.5 Guided Morphology Reconstruction

When virtual collision detection detects a collision, the algorithm enters the guided morphology reconstruction phase. This phase employs a multi-resolution backtracking search strategy, performing local corrections to the guided sequence through intelligent selection of backtrack depth and morphology replacement strategies, eliminating collisions and optimizing trajectory quality.

#### 3.5.1 Backtrack Depth Selection

**Definition 5 (Backtrack Depth)**: Backtrack depth $b \in \mathbb{N}$ represents the number of historical states traced forward from the current point where a collision is detected, used to determine the starting point of maneuver reconstruction. Specifically, if a collision is detected at state $\mathbf{x}_c$, backtrack depth $b$ means tracing forward $b$ historical states from $\mathbf{x}_c$ to obtain backtrack state $\mathbf{x}_b$, which serves as the starting state for local trajectory reconstruction.

The selection of backtrack depth directly affects reconstruction effectiveness and efficiency. Smaller backtrack depths may lead to insufficient local repair, unable to completely resolve collision problems; larger backtrack depths may find better solutions but increase computational cost. Multi-resolution backtracking search intelligently selects backtrack depth, achieving a balance between efficiency and effectiveness.

#### 3.5.2 Morphology Replacement and Sequence Reconstruction

When collision point $\mathbf{p}_c$ is detected, the algorithm determines backtrack state $\mathbf{x}_b$ ($b$ states before $\mathbf{x}_c$) through backtrack depth $b$. Taking $\mathbf{x}_b$ as the starting state for local correction and $\mathbf{x}_g$ as the goal state, a new morphology sequence $\Gamma_{\text{local}}$ is selected or generated from morphology library $\mathcal{G}$ to replace the part after $\mathbf{x}_b$ in current guided sequence $\Gamma_k$.

The new sequence must maintain state continuity (position, velocity, possibly including acceleration) with the previous sequence at $\mathbf{x}_b$, ensuring smooth transition of the reconstructed trajectory at state connection points.

#### 3.5.3 Multi-Resolution Backtracking Search Tree

The intelligence of reconstruction is reflected in the multi-resolution backtracking search tree, which determines how to select backtrack depth and replacement morphologies.

**Search Space Construction**:

- **State nodes**: $n = (X_n, \Gamma_n, g(n))$, where $X_n$ is the current state, $\Gamma_n$ is the morphology sequence reaching this state, and $g(n)$ is the accumulated cost.

- **Action space**: When a collision occurs, actions are defined by tuple $(b, m)$:
  - $b$: Backtrack depth (integration steps), determining from which historical state to start reconstruction.
  - $m$: Morphology selection strategy, selecting or generating new morphology sequences from morphology library $\mathcal{G}$. Each strategy corresponds to a local morphology combination problem, generating new morphology segments satisfying dynamics.

**Search Algorithm**: Best-first search is adopted. Cost function $f(n) = g(n) + h(n)$.

- **Heuristic function $h(n)$**: Designed as an optimal cost estimate from current state $X_n$ to goal state $X_g$. For UAVs, this can be shortest time (considering maximum velocity) or minimum energy (considering dynamic constraints) estimates. We use costs computed based on simplified models (such as Dubins car model) as admissible heuristics.

- **Pruning**: Utilize cost upper bounds and state dominance relationships for pruning.

**Intelligence of Reconstruction**: The multi-resolution backtracking search tree makes reconstruction not random but intelligent, based on collision information, intelligently selecting backtrack depth and replacement morphologies, achieving local repair and global optimization. This directly addresses the challenge of "long-horizon decision necessity."

**Key Insight**: The reconstruction process transforms the planning problem from a continuous-geometric search problem into a discrete-combinatorial optimization problem (selection and arrangement of morphology sequences), and the latter has inherent advantages in structure and constraint satisfaction.

#### 3.5.4 Iterative Reconstruction Loop

The reconstruction process executes iteratively: use the reconstructed sequence as the new $\Gamma_{k+1}$, and re-perform virtual collision detection. If collisions still exist, enter the reconstruction loop again; if no collision, continue advancing. This process continues until the entire trajectory passes validation, i.e., collision-free from start to goal and satisfying all constraints.

### 3.6 Global Parameter Configuration Iteration

The GMP algorithm adopts a parameter configuration iteration strategy, exploring the solution space by traversing different parameter configurations to find the globally optimal trajectory.

#### 3.6.1 Parameter Configuration Selection

The parameter configuration set constructed in the initialization phase contains multiple tunable parameter configurations, each defining different planning strategies:
- **Virtual detection cone parameters**: Different combinations of look-ahead distance $L$ and field-of-view half-angle $\theta$, affecting environment perception range and collision detection precision
- **Search resolution**: Different $\epsilon$ values, affecting state space discretization precision and computational efficiency
- **Guided morphology construction parameters**: Affecting morphology library generation methods and coverage
- **Backtrack depth**: Different $b$ values, affecting backtrack strategies during reconstruction

The algorithm selects a specific parameter configuration from the parameter configuration set, which will serve as input parameters for the current planning cycle.

#### 3.6.2 Single Planning Cycle

For each selected parameter configuration, the algorithm executes one complete planning cycle:

1. **Generate Initial Guided Morphology**: Based on the selected parameter configuration, generate or select an initial guided morphology sequence from the morphology library
2. **Virtual Collision Detection**: Perform virtual detection and collision detection on the current guided morphology sequence
3. **Guided Morphology Reconstruction**: If collisions are detected, enter the reconstruction loop until all collisions are eliminated
4. **Forward Validation**: If no collision, advance one step along the sequence and continue detection
5. **Goal Reached Judgment**: When advancing to the goal state, record the complete feasible trajectory under that parameter configuration

This planning cycle generates one candidate trajectory, stored in trajectory set $T_{\text{candidates}}$.

#### 3.6.3 Parameter Configuration Traversal

The algorithm traverses all configurations in the parameter configuration set, executing one complete planning cycle for each configuration. When all parameter configurations have been traversed, the algorithm enters the trajectory quality evaluation and selection phase.

The advantages of the parameter configuration iteration strategy are:
- **Solution space exploration**: Exploring a broader solution space through different parameter combinations
- **Robustness improvement**: Different parameter configurations may perform better in different scenarios
- **Global optimization**: Selecting the optimal solution from multiple candidate trajectories

### 3.7 Trajectory Quality Evaluation and Selection

When all parameter configurations have been traversed, the algorithm selects the globally optimal trajectory from trajectory set $T_{\text{candidates}}$ as the final planning result.

#### 3.7.1 Trajectory Quality Evaluation Metrics

The quality of each candidate trajectory is evaluated through a cost function. The cost function $J(\xi)$ is defined as:

$$J(\xi) = \int_0^T (a(t)^2 + \omega(t)^2) dt + \lambda_T \cdot T$$

where:
- $a(t)$ is acceleration, $\omega(t)$ is angular velocity
- $\lambda_T$ is the time weight parameter
- $T$ is the total trajectory time

This cost function comprehensively considers energy consumption (integral of squares of acceleration and angular velocity) and time cost, balancing the two through weight parameter $\lambda_T$.

#### 3.7.2 Global Optimal Trajectory Selection

The algorithm selects the trajectory with minimum cost from trajectory set $T_{\text{candidates}}$ as the globally optimal trajectory:

$$\xi^* = \arg\min_{\xi \in T_{\text{candidates}}} J(\xi)$$

The selected trajectory $\xi^*$ satisfies:
1. **Kinodynamic feasibility**: All states satisfy dynamic constraints (Definition 2)
2. **Obstacle avoidance constraints**: The trajectory does not collide with obstacles
3. **Boundary conditions**: Satisfy state requirements at start and goal points
4. **Optimality**: Minimum cost among all candidate trajectories

#### 3.7.3 Algorithm Termination

After selecting the globally optimal trajectory, the algorithm terminates and outputs the final planning result. This trajectory can be directly used for path tracking control of the vehicle.

