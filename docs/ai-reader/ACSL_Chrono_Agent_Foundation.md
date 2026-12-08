# ACSL Chrono: foundation for an AI reader

Version 1.7 · Controller portability, 5 December 2026

This document gives an AI agent a starting understanding of **ACSL Chrono Simulator** and a map of the documentation needed to investigate a reader's question. It transfers explicit project knowledge, terminology, and useful distinctions. The receiving agent chooses its own reasoning, tools, level of detail, and working method according to its capabilities and the reader's request.

Use this document with **`ACSL_Chrono_Wiki_Reader_Reference.md`**, the accompanying searchable text of the unified Wiki. Neither file requires a particular AI provider, an agent framework, an API, or a programming environment. An agent with document access can explain the material; an agent with additional authorized tools may also inspect a checkout, analyze supplied logs, or help carry out a requested task.

## Contents

1. [Give these materials to another agent](#give-these-materials-to-another-agent)
2. [Source scope and how to use evidence](#source-scope-and-how-to-use-evidence)
3. [The simulator in one view](#the-simulator-in-one-view)
4. [Find the right documentation](#find-the-right-documentation)
5. [Files and execution](#files-and-execution)
6. [Installation and a first experiment](#installation-and-a-first-experiment)
7. [Platforms, controllers, and missions](#platforms-controllers-and-missions)
8. [Signals, frames, units, and time](#signals-frames-units-and-time)
9. [Reproduce and interpret an experiment](#reproduce-and-interpret-an-experiment)
10. [Adaptive-control and NMPC foundations](#adaptive-control-and-nmpc-foundations)
11. [Work independently from this foundation](#work-independently-from-this-foundation)
12. [Controller transfers](#controller-transfers)

## Give these materials to another agent

Attach both Markdown files to a conversation, place them in a project or reference collection, or make them available in the agent's workspace. Then supply a task. A suitable starting message is:

> Use ACSL_Chrono_Agent_Foundation.md and ACSL_Chrono_Wiki_Reader_Reference.md as project reference material. Help me with the ACSL Chrono Simulator task below. Choose an approach appropriate to your capabilities and my experience. Consult the relevant Wiki sections, distinguish documented facts from your inferences, and tell me what additional information you need when it affects the answer. My task is: …

For an agent with limited context, provide this foundation first and retrieve the relevant pages from the companion as needed. The companion has an index and explicit page markers of the form `BEGIN WIKI PAGE: How-to-Use-the-Simulator`; use exact page titles or filenames to search it. It is not necessary to load every page into one conversation turn.

For a beginner asking for instruction, small steps with expected outcomes are helpful. For an experienced reader asking a focused question, a direct explanation or analysis may be more appropriate. A fixed teaching sequence is not required.

The [AI reader and handover page](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-ai-reader-and-handover) explains the downloadable package. Edition 1.7 of the companion contains all 53 content pages of this upload package.

## Source scope and how to use evidence

| Item | Basis of this edition |
|---|---|
| Project | [andrealaffly/acsl-chrono-simulator](https://github.com/andrealaffly/acsl-chrono-simulator) |
| Public documentation location | [Project Wiki](https://github.com/andrealaffly/acsl-chrono-simulator/wiki) |
| Documentation supplied for this edition | Unified Wiki supplied on 28 November 2026; edition 1.2 adds adaptive-observation/differentiator theory and architecture, renamed Fundamentals and Reading material pages, and updated references in `ACSL_Chrono_GitHub_Upload.zip` |
| Controller-portability additions | Simulator `41dc8b09e2021092e33547b55f7c702fa54ffe35`; receiving flight stack `60493176743d11c6d3ac034a22b61492efa8699e`. The supplied 3 December package is the documentation baseline; other pages retain their own source citations. |
| Source revisions cited by the unified Wiki | Original documentation: `1d7f4ce50a54a3d96b31dcc28fc6da2cecb18b56`. Adaptive backstepping: `d8c90e6`. PID and PD fundamentals and architecture: `a7cf465e78686add91bbebc5457bde4476af0fa6`. |
| Companion coverage | Reader-facing Markdown pages, including workflows, control theory, architecture, and technical references; original source citations are retained |

The supplied unified Wiki is a prepared documentation snapshot. Its packaging note says it had not yet been published. Therefore, a public Wiki page with the same title may contain a different revision. Prefer the supplied companion when discussing this edition; do not assume that the online Wiki and an arbitrary source checkout match it.

Read source references at their pinned revision when an implementation detail matters. If the reader uses a different revision, inspect the relevant current file or request it before giving version-specific directions. Report the scope of the evidence: a documentation statement, a source inspection, a calculation, and an observed execution establish different things.

The companion is a **text** reference. Figure links identify original assets; a figure is not available to an agent merely because its link occurs in the text. Open the figure when accessible, or request the relevant image if the explanation depends on it. Likewise, a citation to a book or manuscript does not imply access to its full contents.

## The simulator in one view

ACSL Chrono is a C++ UAV simulator using Project Chrono for physical dynamics. Python scripts provide installation, a control-panel GUI, repeated-run management, and gain tuning. MATLAB tools prepare selected trajectories and engineering parameters.

An experiment chooses a physical platform, a controller or external control path, a trajectory, physics settings, and output settings. The simulation bridge connects these pieces. A local controller receives the simulated state and a reference, computes commands, and the physical actuator model applies their effect during subsequent physics integration.

Keep these objects distinct:

| Object | Function |
|---|---|
| Physical Chrono plant | Simulates the UAV, actuators, loads, contacts, and environment selected for the experiment. |
| User trajectory | Specifies requested motion; it is evaluated by a trajectory module. |
| MRAC reference model | Defines an internal desired response for the adaptive loop. Its state can differ from the user trajectory. |
| NMPC prediction model | Predicts future motion for optimization using prescribed nominal dynamics. |

A change to a nominal controller mass and a change to the physical vehicle mass are different experiments. A change to the MRAC reference model and a change to the trajectory are also different experiments.

Sources: [Fundamentals](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-fundamentals-of-feedback-control-and-observation), [execution flow](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-simulator-architecture-and-execution-flow), and [UAV control architecture](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-uav-control-system-architecture).

## Find the right documentation

The Wiki has two connected levels: **overviews and workflows** for concepts and tasks, and **Technical Reference** for exact files, formats, and interfaces.

| Reader's question | Start with these pages in the companion |
|---|---|
| Install, build, or launch | `How-to-Install-Chrono`; `How-to-Use-the-Simulator`; `Build-Reference` |
| Choose a platform or controller | `Supported-Platforms-and-Controllers`; `Structure-of-the-UAV-Control-Systems` |
| Save a mission or run repeated experiments | `Configuring-Missions-and-Running-Batches`; `Configuration-Reference`; `Scripts-Reference` |
| Understand a trajectory | `Trajectory-Modules`; `Assets-Reference`; `MATLAB-Tools-Reference` |
| Interpret position, attitude, thrust, or timestamps | `Coordinate-Frames-Units-and-Timing`; `Simulation-Logs-Reference` |
| Compare controllers or preserve results | `Reading-and-Preserving-Simulation-Results` |
| Tune gains | `Controller-Parameters-and-Gain-Tuning`; `Python-Gain-Tuning-Reference` |
| Tune standalone QRBP feedback | [PID and PD control](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-pid-and-pd-control); standalone QRBP architecture and run logs |
| Understand adaptive control | `Fundamentals-of-Feedback-Control-and-Observation`; the appropriate method module; `Reading-Material` |
| Understand command differentiation | `Fixed-and-Adaptive-Differentiators`; `Differentiators-in-the-Control-Architecture`; `Reading-Material` |
| Follow translational and rotational control | `UAV-Control-System-Architecture`; `MRAC-Outer-Loop`; `MRAC-Inner-Loop`; `NMPC-Control-Architecture` |
| Understand external control | `SIL-and-HIL-Simulations`; `Libraries-and-Lockstep-Reference` |
| Find a source interface or understand an extension | `Technical-Reference`; `Repository-Folder-Map`; `Cpp-Headers-Reference`; `Cpp-Source-Reference`; the relevant extension tutorial |
| Resolve an observed setup or usage error | `Troubleshooting` and the documentation for the operation that produced it |

The [companion index](ACSL_Chrono_Wiki_Reader_Reference.md#page-index) lists every included page. For an exact command, field, equation, or interface, consult the corresponding page rather than treating this overview as a substitute.

## Files and execution

| Location | Role |
|---|---|
| `config/` | Active YAML configuration and named mission snapshots. |
| `chrono-assets/` | Vehicle models, meshes, trajectories, gains, and physical/calibration parameters. |
| `scripts/` | Installer, control-panel GUI, batch wrapper, and related launch tools. |
| `build/` | Application build products, including `acsl_sim`; working directory used by the shipped launchers. |
| `sim-log/` | Simulation output organized by platform and run. |
| `include/` | C++ interfaces and headers. |
| `src/` | C++ implementations corresponding to the headers and modules. |
| `python-modules/` | Python support, including the gain-tuning implementation and log reader. |
| `matlab-scripts/` | Offline engineering and trajectory-generation tools. |
| `libraries/` | Project Chrono, custom interfaces, and other dependencies. |

The controller registry is `include/sim-uav/sim-platforms/sim-controllers.hpp`. Platform implementations use paired trees under `include/sim-uav/sim-platforms/` and `src/sim-uav/sim-platforms/`. The bridge is the connection between configuration, physical model, selected controller, reference, and execution mode.

Ordinary YAML, gains, and trajectory changes are inputs to the next launch. Changes to compiled C++ or the build definition require rebuilding. The GUI is launched from the repository root with `python3 scripts/gui.py`. The executable is normally run from `build/`; launching it from an unrelated working directory can change resolution of relative asset and configuration paths.

Sources: [repository map](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-repository-folder-map), [build reference](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-build-reference), and [execution flow](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-simulator-architecture-and-execution-flow).

## Installation and a first experiment

The documented installer supports **Ubuntu 22.04 LTS and Ubuntu 24.04 LTS**, with 24.04 recommended in this snapshot. The installation guide discusses Windows through WSL2 and macOS through an Ubuntu virtual machine. Initial WSL2/Ubuntu installation and detailed UTM setup are outside that guide. Do not assume a newcomer already has either environment or that a suggested virtual machine has been verified on their hardware.

The documented sequence is: obtain the repository and submodules; download Git LFS assets; use `scripts/installer.py` for dependencies and Chrono; launch the control panel; build the application; select and run a documented mission. The installer changes the system and uses administrative privileges. Explain the relevant operation and follow the user's authorization and the host agent's normal execution rules.

Shell and working directory matter. Windows PowerShell setup commands and Ubuntu shell commands run in different places. The `.wslconfig` memory and processor values shown in the Wiki are examples to adapt to the host, not universal requirements. Use the exact relevant installation section when providing instructions.

For a first local experiment, the `Default` mission provides a documented QUADM NMPC case in MIL. The Configuration Reference also describes a **5 s** run as a short setup check. The documented full Default mission has a nominal **41.8 s of simulated time**. These are different experiments. A short successful run does not establish completion of the full trajectory.

Use a beginner's first result to establish what actually happened: the build outcome, selected mission, console output, run directory, and simulation-time coverage. An agent can choose to guide interactively, inspect available files, or explain the procedure, depending on the request and tools.

Sources: [installation](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-how-to-install-chrono), [GUI](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-how-to-use-the-simulator), and [configuration](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-configuration-reference).

## Platforms, controllers, and missions

Select a platform and a controller registered for that platform. The same controller-family name on two platforms does not establish identical parameters or implementation.

| Platform | Airframe | Documented controller keys |
|---|---|---|
| `qrbp` | Quadrotor biplane | `pid_omega`, `mrac_omega`, `mrac_observer`, `mrac_long_lat`, `pid_quaternion`, `pid_geometric`, `mrac_geometric` |
| `tailsitter` | Tailsitter VTOL | `mrac_geometric`, `mrac_hybrid` |
| `quadm` | Medium quadcopter | `mrac_omega`, `mrac_geometric`, `mrac_geometric_na_ebci`, `nmpc`, `nmpc_hybrid`, `backstepping_geometric` |
| `x8` | Coaxial octocopter | `mrac_omega`, `mrac_geometric` |

| Mission | Documented purpose |
|---|---|
| `Default` | QUADM NMPC in MIL on the bean trajectory; starting point for the documented comparison. |
| `Tailsitter_Hybrid` | Tailsitter hybrid MRAC with the mission's specified initial condition. |
| `x8_MRAC_Geometric` | X8 geometric MRAC, unsteady payload, and rollercoaster trajectory. |
| `GA_template` | X8 geometric MRAC tuning setup in MIL on the bean trajectory. |
| `SIL_HIL Default` | External flight-stack control setup. |

Loading a mission replaces active YAML settings. Preserve a reader's current setup before loading another. A mission snapshot stores configuration files; reproducibility also depends on the selected gains, trajectory, relevant physical assets, and source revision.

The `poly` trajectory module reads JSON under `chrono-assets/trajectories/minjerkpoly/`; `interp` reads CSV under `chrono-assets/trajectories/interpolation/`. Select exactly one. Match the reference signals supplied by the module to the signals used by the controller. A controller requiring attitude and body-rate references needs a suitable asset; a translational trajectory alone does not establish that those channels are meaningful.

Sources: [supported selections](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-supported-platforms-and-controllers), [missions](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-configuring-missions-and-running-batches), and [trajectory modules](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-trajectory-modules).

## Signals, frames, units, and time

These conventions are especially useful when another agent interprets a log or explains an equation:

| Item | Convention in the documented simulator |
|---|---|
| Chrono world axes | `+X` north, `+Y` up, `+Z` east. |
| Navigation coordinates | North, east, down (NED). A negative NED z coordinate is above the origin. |
| World/NED conversion | `(xW,yW,zW) = (xN,-zN,yN)`; inverse `(xN,yN,zN) = (xW,zW,-yW)`. |
| Ordinary multirotor body | Forward, right, down; positive collective thrust acts along negative body z. |
| Quaternion interface | Scalar first: `(w,x,y,z)`. Identify both frames before composing rotations. |
| Controller/log angles | Radians; the terminal displays Euler angles in degrees. |
| Body angular rates | Local angular-velocity components in rad/s; generally different from Euler-angle derivatives. |
| Position versus velocity | Reported chassis position refers to the auxiliary reference point; linear velocity refers to the center of mass. Both use NED. |
| Actuator quantities | Desired force/moments, allocated rotor thrust in N, dimensionless motor commands, and realized physical loads are distinct. |
| Time | Simulation time, wall-clock elapsed time, prediction-model spacing, and controller/physics update intervals are distinct. |

For example, 2 m north, 1 m east, and 3 m above the origin is NED `(2,1,-3)` and Chrono world `(2,3,1)`.

In the documented ordinary MIL loop, physics advances first, then the controller receives the resulting state and computes inputs for the next physics step. The Default physics step is 0.005 s. The NMPC prediction-model spacing documented for this case is 0.030 s; it does not set the physics step or by itself establish how often the controller is called.

The biplane representation changes supplied attitude and angular-rate coordinates. It does not change the NED convention for position and linear velocity. Match the selection to the platform/controller interface described in the Wiki.

Source: [Coordinate Frames, Units, and Timing](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-coordinate-frames-units-and-timing).

## Reproduce and interpret an experiment

Identify the run actually being analyzed. Preserve its source revision, selected platform/controller, active configuration, gains, trajectory, relevant asset changes, and output directory. Use the run directory printed by the program when available. A folder with the newest timestamp is not sufficient evidence that it belongs to the intended experiment.

Read actual log headers. `physics.log` is produced when physics logging is enabled; controller diagnostics depend on the selected controller. Controller logs may use a logging prefix rather than being a plain CSV. The Wiki documents the built-in Python controller-log reader and the corresponding output schemas. Do not assume all controllers expose identical columns.

Before computing a comparison, establish finite samples, simulation-time coverage, the intended scoring interval, and compatibility of reference, frames, units, and physical points. The timing and numerical constants in a worked example are specific to that example.

Use the reader's experimental question to choose metrics. Useful distinctions include:

- Plant-to-user tracking versus plant-to-MRAC-reference tracking.
- Transient error versus an ultimate neighborhood.
- Limited rotor-thrust requests versus normalized commands and realized physical loads.
- Nominal NMPC feasibility versus behavior of the full adaptive, saturated physical closed loop.
- A finite successful simulation versus a mathematical guarantee under stated assumptions.

For controller comparisons, hold the plant, trajectory, initial conditions, disturbances, actuator limits, and numerical settings fixed except for the feature being compared. For gain tuning, first establish a meaningful baseline, then use the documented tuning setup and independently evaluate a selected candidate. Passing configuration preflight is different from demonstrating trajectory completion.

Sources: [reading results](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-reading-and-preserving-simulation-results), [log reference](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-simulation-logs-reference), and [gain tuning](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-controller-parameters-and-gain-tuning).

## Adaptive-control and NMPC foundations

The Wiki contains the mathematical explanations; use the appropriate module for its equations, assumptions, and derivation. Preserve these distinctions when interpreting them:

- **QUADM adaptive backstepping.** Translational MRAC supplies the force. The inner-loop virtual rate defines the backstepping error. The gains flag selects ordinary or barrier-weighted adaptation. See the [architecture](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-quadm-adaptive-backstepping-architecture) and [theory and book reading](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-adaptive-backstepping).
- **PID and PD feedback.** All three standalone QRBP controllers track user position with PID. The Omega selection has rotational PID, while the quaternion and geometric selections use rotational PD. Several MRAC controllers use fixed-gain baselines tracking reference-model states. In QUADM NMPC the integral disturbance estimate enters the prediction. [UAV control architecture](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-uav-control-system-architecture--standalone-pid-and-pd-controllers-on-the-qrbp).
- **Classical MRAC:** the controlled plant tracks a designed reference model under the relevant matching and stability assumptions.
- **Robust MRAC:** dead-zone, leakage, error-dependent modification, and projection have different roles and guarantees. A parameter bound alone does not establish an actuator bound or a tracking-error envelope.
- **Two-layer MRAC:** an additional model shapes error transients. The two layers are different from a UAV's translational outer loop and rotational inner loop.
- **Constrained MRAC:** an all-time tracking-error envelope is different from an ultimate bound. Consult feasibility and initial-condition assumptions.
- **Hybrid Formulation 1:** the 2023-paper construction, associated here with the tailsitter `mrac_hybrid`, uses accumulated energy quantities and a convergent-series reset construction.
- **Hybrid Formulation 2:** the book-based construction used in the NMPC–MRAC material uses contraction-based reference resets. Physical plant-mode events and scheduled NMPC updates are distinct events.
- **Full-vehicle NMPC versus NMPC–MRAC:** QUADM `nmpc` and `nmpc_hybrid` have different architectures. The latter uses predictive baselines and adaptive augmentation; the name alone does not mean they share the same optimization problem.
- **Command differentiation:** distinguish fixed linear differentiators from the tailsitter two-layer variable-structure adaptive differentiator. In this snapshot, tailsitter `mrac_geometric` selects its adaptive derivative after 4 s; tailsitter `mrac_hybrid` ships with the fixed filter selected. QUADM geometric/omega paths use fixed filters. The NMPC–MRAC command generator uses a filtered force and its consistent derivative. See the two dedicated differentiator pages before interpreting a setting or claiming an estimation guarantee.
- **Theory versus selectable implementation:** the new QUADM `mrac_geometric_2l` selection is verified at `41dc8b09e2021092e33547b55f7c702fa54ffe35`; its second layer is translational. Constrained MRAC retains its separately stated applicability. Read the controller table and each method's pinned implementation before claiming a capability.

With the Wiki's convention `e = x - x_ref`, plant-to-user error decomposes as

$$
x-x_{\mathrm{user}}=(x-x_{\mathrm{ref}})+(x_{\mathrm{ref}}-x_{\mathrm{user}}).
$$

A reset can reduce the first term by moving the internal reference while the physical plant state remains continuous. Interpret reset plots and controller comparisons accordingly. Adaptive parameter estimates need not identify the corresponding physical coefficients merely because tracking is good.

The book citation in the supplied Wiki is **Andrea L'Afflitto, _Robust Adaptive Systems: MRAC, Backstepping, Variable Structure, Passivity-Based, and Observation Techniques_, Springer, London, 2027**. Preserve the edition/scope given there; chapter numbers are manuscript-based, and publication page numbers should not be invented.

| Topic | Book location identified by the Wiki |
|---|---|
| Direct MRAC and baseline augmentation | Chapter 3. Cost §3.7, tuning §3.9. |
| Two-layer MRAC | Chapter 7. Cost §7.9, tuning §7.10. |
| Tracking-error constraints | Chapter 6; related variable-structure material in Chapter 10. Cost §6.6, tuning §6.7. |
| Robust direct MRAC | Chapter 4. Cost §4.9, tuning §4.10. |
| Adaptive observation and differentiation | Chapter 8, especially Sections 8.3–8.6.2 and 8.9. Cost §8.8, tuning §8.9. |
| Hybrid systems and Formulation 2 | Chapter 9. Cost §9.10, tuning §9.11. |

Formulation 1 is tied to A. L'Afflitto, “Model reference adaptive control for nonlinear time-varying hybrid dynamical systems,” 2023, [DOI 10.1002/acs.3631](https://doi.org/10.1002/acs.3631), particularly Section 5. The NMPC–MRAC interconnection also draws on the manuscript under review by G. M. Kumar, X. E. Casanova Pabon, and A. L'Afflitto, _Nonlinear MPC and Hybrid MRAC with Applications to Multi-Rotor UAVs_. Chapter 8, “Model Reference Adaptive Observers,” especially Sections 8.3–8.6.2 and 8.9, supports the differentiator material. The companion preserves the Wiki's chapter and manuscript-section map; these underlying manuscripts are not bundled here.

Sources: [Fundamentals](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-fundamentals-of-feedback-control-and-observation), [Hybrid MRAC](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-hybrid-mrac), [NMPC architecture](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-nmpc-control-architecture), and [bibliography](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-reading-material).

## Work independently from this foundation

Treat the receiving agent as a reader of the project documentation. Choose the relevant evidence and an appropriate approach for the reader's actual task. These materials do not prescribe a model, toolchain, autonomous execution policy, or fixed response format.

When facts are missing, identify the smallest useful additional input: for example the operating system, source revision, selected mission, actual error output, or a log header. Use available authorized tools where they can resolve the question. Do not describe a file as inspected or a simulation as executed without that evidence.

Cite the relevant Wiki page and section for consequential project-specific directions. State reasonable inferences as inferences. If a reader's artifacts differ from this snapshot, explain the relevant difference and investigate it rather than silently combining incompatible versions.

For a new conversation or another agent, a short task-specific handoff can preserve continuity. It may include the goal, source revision, selected configuration, inputs examined, results actually observed, remaining question, and relevant page names. Keep credentials and unrelated personal material out. This is an optional communication aid, not a required schema or an automatic transfer of memory.

The foundation provides a starting point. The receiving agent remains responsible for selecting evidence, reasoning about the task, and working within its own capabilities and the reader's authorization.

## Controller transfers

The controller-independent workflow is in [How to Add a Controller](ACSL_Chrono_Wiki_Reader_Reference.md#wiki-how-to-add-a-controller). It separates native platform ports from export to the flight stack and uses ordinary QUADM geometric MRAC, already present on both sides, as the example. The receiving flight-stack guide owns target adapters. Keep method equations, state dimensions and tuning on their method pages. In particular, the new two-layer implementation map is distinct from this general workflow. Preserve physical reference points, state/reference timestamps, initialized memory, effective parameters and actuator stages in a comparison. A shared key or accepted handshake does not establish identical algorithms. No new runtime result is claimed; the two-layer sign correction remains deferred. Companion wiki URLs are intended publication addresses.
