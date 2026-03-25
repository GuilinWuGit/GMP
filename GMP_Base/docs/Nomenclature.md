# Nomenclature

## States and State Space

| Symbol/Term | Meaning |
|------------|---------|
| $\mathbf{x}$, $x$ | State vector of the dynamic system, $\mathbf{x} = [\mathbf{p}, \mathbf{v}]^\top \in \mathcal{X}$ |
| $\mathcal{X}$ | State space, $\mathcal{X} = \mathbb{R}^6$ (position $\mathbb{R}^3$ + velocity $\mathbb{R}^3$) |
| $\mathbf{x}_s$, $x_s$ | Initial (start) state |
| $\mathbf{x}_g$, $x_g$ | Terminal (goal) state |
| $\mathbf{p}$, $p$ | Position vector in 3D space, $\mathbf{p} \in \mathbb{R}^3$ |
| $\mathbf{v}$, $v$ | Velocity vector, $\mathbf{v} \in \mathbb{R}^3$ |
| $v$ | Speed (scalar), $v = \|\mathbf{v}\|$ |

## Trajectories

| Symbol/Term | Meaning |
|------------|---------|
| $\xi$ | State trajectory (time-parameterized), $\xi: [0, T] \rightarrow \mathcal{X}$ |
| $\xi(t)$ | State at time instant $t$, $\xi(t) = [\mathbf{p}(t), \mathbf{v}(t)]^\top$ |
| $\xi_s$ | Trajectory generated with scale factor $s \in \mathcal{S}$ |
| $\xi_{\text{final}}$ | Final complete trajectory synthesized by GMP |
| $\gamma$ | Morphology sequence (concatenation of guided morphologies), $\gamma = G_{s_0} \oplus G_{s_1} \oplus \cdots \oplus G_{s_k}$ |
| $t$ | Time instant, $t \in [0, T]$ |
| $T$ | Trajectory duration (total time) |

## Guided Morphologies

| Symbol/Term | Meaning |
|------------|---------|
| $G$ | Guided morphology, $G = (P, V, C)$ or equivalently $G = (T, C)$ |
| $G_s$ | Guided morphology generated with scale factor $s \in \mathcal{S}$ |
| $P$ | Geometric path (position sequence), $P = \{\mathbf{p}_1, \mathbf{p}_2, \ldots, \mathbf{p}_N\}$ |
| $V$ | Velocity trajectory (velocity sequence), $V = \{\mathbf{v}_1, \mathbf{v}_2, \ldots, \mathbf{v}_N\}$ |
| $T$ | Time-parameterized state trajectory (state sequence), $T = \{\mathbf{x}_1, \mathbf{x}_2, \ldots, \mathbf{x}_N\}$ where $\mathbf{x}_i = [\mathbf{p}_i, \mathbf{v}_i]^\top$ |
| $\mathcal{G}$ | Maneuver morphological space (set of all possible guided morphologies) |
| $\Xi_{\text{feasible}}(\mathcal{S})$ | Feasible morphological space (set of dynamically feasible guided morphologies at resolution $\mathcal{S}$) |
| $\mathcal{M}$ | Morphological search space, $\mathcal{M} = \Xi_{\text{feasible}}(\mathcal{S})$ |
| $\Gamma_{\text{admissible}}$ | Set of admissible trajectories (collision-free, dynamically feasible, representable as morphology sequences) |

## Constraints

| Symbol/Term | Meaning |
|------------|---------|
| $C_{\text{total}}$ | Total constraint set (conjunction of all constraints) |
| $C_{\text{dyn}}$ | Dynamic constraint set (velocity, acceleration, load factor, climb rate, curvature, slope, etc.) |
| $C_{\text{space}}$ | Space constraint set (workspace bounds and obstacle avoidance) |
| $C_{\text{nfz}}$ | Non-fly-zone constraint set |
| $C_{\text{ends}}$ | Endpoint constraint set (boundary conditions) |
| $C$ | Embedded constraint set within a guided morphology $G = (T, C)$ |
| $C_{\text{dynamics}}$ | Alternative notation for $C_{\text{dyn}}$ (used in some sections) |

## Selection Functional

| Symbol/Term | Meaning |
|------------|---------|
| $S(\xi)$ | Selection functional (evaluation function for ranking trajectories), $S(\xi) = \lambda_M S_M(\xi) + \lambda_E S_E(\xi) + \lambda_T S_T(\xi)$ |
| $S_M(\xi)$ | Maneuverability margin term in selection functional |
| $S_E(\xi)$ | Energy cost term in selection functional |
| $S_T(\xi)$ | Time cost term in selection functional (equal to trajectory duration $T$) |
| $\lambda_M$ | Weight for maneuverability margin term |
| $\lambda_E$ | Weight for energy cost term |
| $\lambda_T$ | Weight for time cost term |

## Scale Factors and Resolution

| Symbol/Term | Meaning |
|------------|---------|
| $\mathcal{S}$ | Set of scale factors (morphological resolution), $\mathcal{S} = \{s_1, s_2, \ldots, s_M\}$ |
| $s$ | Scale factor (element of $\mathcal{S}$), e.g., `scaleT` parameter |
| $s^*$ | Optimal scale factor |
| $D$ | Maximum backtracking depth (maximum number of morphology reconstructions) |
| $\texttt{maxBacktrackDepth}$ | Algorithm parameter corresponding to $D$ |

## Dynamics and Control

| Symbol/Term | Meaning |
|------------|---------|
| $f_{\text{dyn}}$ | Dynamics function, $\dot{\xi}(t) = f_{\text{dyn}}(\xi(t), \mathbf{u}(t))$ |
| $\mathbf{u}$, $u$ | Control input vector |
| $U$ | Admissible control set |
| $a(t)$ | Acceleration magnitude at time $t$ |
| $\omega(t)$ | Angular velocity at time $t$ |
| $n_y$, $n_z$ | Load factors (normalized accelerations) along $y$-axis and $z$-axis |

## Workspace and Obstacles

| Symbol/Term | Meaning |
|------------|---------|
| $\mathcal{W}$ | Workspace (feasible position space) |
| $\mathcal{O}$ | Obstacle set (no-fly zones) |
| $Z$ | Individual no-fly zone, $Z \in \mathcal{O}$ |
| $\mathcal{Z}_{\text{detected}}$ | Set of detected no-fly zones |
| $L$ | Look-ahead distance (virtual detection cone parameter) |
| $\theta$ | Detection cone half-angle (virtual detection cone parameter) |

## Algorithm Parameters

| Symbol/Term | Meaning |
|------------|---------|
| $\varepsilon$ | Search resolution parameter |
| $\alpha$ | Length factor, $\alpha = \text{path length} / \text{straight-line distance}$ |
| $\texttt{scaleT}$ | Scale factor parameter (implementation name for $s$) |
| $N$ | Number of discrete samples along a trajectory |
| $N_{\text{recon}}$ | Number of reconstruction events |

## Sets and Spaces

| Symbol/Term | Meaning |
|------------|---------|
| $\varnothing$ | Empty set |
| $\oplus$ | Concatenation operator for morphologies/trajectories |
| $\in$ | Element-of relation |
| $\subset$ | Subset relation |
| $\cap$ | Set intersection |
| $\cup$ | Set union |

## Indices and Subscripts

| Symbol/Term | Meaning |
|------------|---------|
| $i$, $j$, $k$ | General indices |
| $s$ | Index or variable for scale factor |
| $t$ | Time index or variable |
| $\text{ideal}$ | Superscript for ideal (initial) morphology |
| $\text{local}$ | Superscript for locally reconstructed morphology |
| $\text{final}$ | Subscript/superscript for final complete trajectory |

---

## Notes

1. **Trajectory vs. Morphology**: 
   - $\xi$ denotes a **trajectory** (time-parameterized state sequence)
   - $G$ denotes a **guided morphology** (trajectory with embedded constraints)
   - When a trajectory $\xi_s$ is part of a guided morphology, it is equivalent to the $T$ component of $G_s = (T, C)$

2. **Scale Factor Notation**:
   - $\mathcal{S}$ is the **set** of scale factors
   - $s$ is a **single** scale factor (element of $\mathcal{S}$)
   - $\xi_s$ means "trajectory generated with scale factor $s$"
   - $G_s$ means "guided morphology generated with scale factor $s$"

3. **Selection Functional**:
   - $S(\xi)$ is the **value** of the selection functional for trajectory $\xi$
   - Do not confuse with $\mathcal{S}$ (scale factor set) or $\mathcal{M}$ (search space)

4. **Constraint Sets**:
   - $C_{\text{dyn}}$ and $C_{\text{dynamics}}$ are equivalent (different notation in different sections)
   - $C$ (without subscript) refers to the embedded constraint set within a guided morphology $G = (T, C)$

