# Simulation and design results

These are historical report results, not new runs against this publication package. Gate targets, outcomes, numeric precision and report provenance tags are retained. Internal evidence pointers are omitted. In particular, **COMPUTED** covers software tests and simulation outputs; it does not mean hardware measurements.

## Model and actuator sizing

The model report records its checks in prose rather than a formal gate table.

| Check | Reported result |
|---|---|
| Regression tests | **39/39** passed [COMPUTED] |
| Seeded validation | **1000** states; maximum FK/site error **2.22e-16 m**, FK(IK) pose error **4.44e-16** (position in m, pitch in rad), and translational Jacobian error **2.50e-16 m/rad** [COMPUTED]. Requested FK tolerance **1e-9 m**. |
| Reach and design torque | **0.43 m** reach; with **1 kg** and factor **1.5**, **25.42 / 21.62 / 11.72 / 3.19 N·m** at yaw/shoulder/elbow/wrist [COMPUTED]. |
| Actuator screen | NEMA17 and smart servo fail the speed screen; BLDC with up to **10:1** reduction is insufficient at yaw and shoulder [COMPUTED from ASSUMED inputs]. |

## Trajectories and computed torque

| Gate | Outcome |
|---|---|
| Nominal CT Cartesian line RMS ≤ 2 mm [ASSUMED, requested] | PASS [COMPUTED] |
| Both mass-error endpoints plus friction: CT line RMS ≤ 5 mm [ASSUMED, requested] | PASS [COMPUTED] |
| No saturation on nominal payload cycle, both controllers | PASS [COMPUTED] |
| Every trial completes without a fault or MuJoCo warning | PASS [COMPUTED] |
| Position, velocity, acceleration and predicted-torque reference limits | PASS [COMPUTED] |
| Position and velocity fault injection: torque disabled and fault latched | PASS [COMPUTED] |
| Independent inverse dynamics matches MuJoCo | PASS [COMPUTED] |
| All collected tests pass | PASS [COMPUTED] |

The report records **62/62** passing tests. Computed-torque Cartesian line RMS is **0.001182 mm** nominal, **0.155302 mm** with friction, **0.282008 mm** at −20% mass, and **0.284421 mm** at +20% mass [COMPUTED].

## MoveIt 2 mock integration

| Gate | Target | Result |
| --- | --- | --- |
| Fresh build / URDF | Source-only Release build; generated URDF parses [FROM FILE: original requirements] | Pass; build, xacro and parse exits `0` [COMPUTED]. |
| FK | `20` poses at `<1e-6 m` [FROM FILE: original requirements] | Pass; maximum `1.21777094e-16 m` [COMPUTED]. |
| Collision and in-process plans | Negative table control; `100/100` valid legs [FROM FILE: motion-planning verification report] | Pass; same state clear without table, colliding with table; `100/100` valid legs and `27711` collision/limit samples [COMPUTED]. |
| Wire | Reordered round trip against existing host codec [FROM FILE: original requirements] | Pass; exact canonical bytes and split deframing [COMPUTED]. |
| Idle lifecycle | Activated stack, no motion; `0` abnormal exits and `0` escalations [ASSUMED] | Pass; four genuine child codes all `0`, no escalations [COMPUTED]. |
| Direct lifecycle | At least `2` full launches; spawner and demo gates; `0` abnormal exits and `0` escalations per launch [ASSUMED] | Pass; both launches have five genuine child codes all `0` and `0` escalations [COMPUTED]. |
| Direct live motion | Per replay `20/20` cycles and `100/100` legs, each accepted and executed with a fresh endpoint within `0.005 rad` [FROM FILE: motion-planning verification report] | Pass in both; `20/20`, `100/100` and `100/100` fresh endpoints each [COMPUTED]. Max errors `9.91668554e-05 rad` and `9.97311467e-05 rad` [COMPUTED]. Each log also has `100` controller acceptances and `100` controller success messages [COMPUTED]. |
| Process observer | Genuine wait codes and kernel exit readiness; reject missing events and escalation | Pass; focused tests observed exit `0` and nonzero `7`, and rejected an escalation fixture [COMPUTED]. |
| Full suite | At least `14` tests and `0` errors, failures or skips; every child validated after shutdown [FROM FILE: original motion-planning report; current lifecycle gate] | Pass; `18` tests, `0` errors, failures or skips, and both commands exited `0` [COMPUTED]. The post-shutdown test checked all five child codes. The suite also confirmed `20/20` cycles, `100/100` executions and fresh endpoints, maximum error `9.99592636e-05 rad`, and `0` escalations [COMPUTED]. |

## Simscape Multibody twin

| Check | Requirement | Executed result | Outcome |
|---|---|---|---|
| Static gravity against executed A2/model code | Relative error ≤ **1% [ASSUMED, requested]** at **10 poses [ASSUMED, requested]** | Tested each pose with payload off and on. Maximum torque-vector relative error **4.15994e-14% [COMPUTED]**; maximum individual nonzero-joint relative error **2.71750e-13% [COMPUTED]** | **PASS [COMPUTED]** |
| Closed-loop joint trajectories against saved A2 MuJoCo CSV | Each joint RMS difference ≤ **1 mrad [ASSUMED, requested]** | Worst joint RMS **0.000127302 mrad [COMPUTED]**, over **4.85 s [FROM FILE]** and **4851 samples [COMPUTED]** | **PASS [COMPUTED]** |
| Open-loop torque replay against saved A2 MuJoCo CSV | Replay **0.5 s segments [ASSUMED, requested]**; no separate error threshold supplied | **10 segments [COMPUTED]** covering the full cycle; worst segment/joint RMS **0.000861414 mrad [COMPUTED]**, peak **0.00149777 mrad [COMPUTED]** | **EXECUTED [COMPUTED]** |
| Replay input and restart integrity | Apply the saved torques and initialize from the saved state | Maximum torque, initial position and initial velocity differences all **0 [COMPUTED]**, in their respective SI units | **PASS [COMPUTED]** |
| Switchable payload | Separate payload body can be disabled/enabled | Static sweep in both settings; closed-loop home holds in both settings gave **0 rad [COMPUTED]** maximum motion during **0.01 s [ASSUMED]** holds | **PASS [COMPUTED]** |
| Licensed linearisation | Linearise at home and report joint bandwidth | Simulink Control Design plant linearisation and sampled CT-loop closure executed; resulting loop is stable [COMPUTED] | **EXECUTED [COMPUTED]** |

## Firmware-in-the-loop baseline

| Gate | Result |
|---|---|
| 0 warnings (host lib + tests + ARM objects, all `-Werror`) | **PASS**: 0 [COMPUTED] warnings in a clean build |
| All CTest pass | **PASS**: 36/36 [COMPUTED] (safety 12, trajectory 5, control 7, protocol 12 [COMPUTED]) |
| ARM build passes | **PASS**: `arm-none-eabi-gcc` 10.3.1 [FROM FILE], `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -Wall -Wextra -Wshadow -Wconversion -Werror`, links with `--fatal-warnings`. text 15836 B, data 104 B, bss 13688 B [COMPUTED]. No flashing. |
| FIL 5/5 with tracking RMS reported | **PASS**: 5/5 [COMPUTED] cases (9 [COMPUTED] simulation runs) |
| Every safety case ends in a safe state with torque ≤ limit | **PASS**: joint-limit → FAULT, τ = 0; host loss → ARMED, holding at rest, τ ≤ 0.236 [COMPUTED] of limit; e-stop → FAULT, τ = 0. On every tick of every run \|τ\| ≤ τ_max. |
| Inherited files unchanged | **PASS**: 9 [COMPUTED] WBR files byte-identical to FW11 (sha256) |
| Generated C tables reproducible | **PASS**: rerunning `fw/tools/gen_arm_tables.py` gives byte-identical `arm_model_tables.h` and `golden_dyn.h` [COMPUTED] |

## Fault handling and provenance

| Gate | Target | Result [COMPUTED] |
| --- | --- | --- |
| Historical reference | `9/9` original arm and `9/9` integration archive against the inherited manifest | PASS: `9/9` each; archive and original also byte-identical |
| Public reference | `9/9` direct checkout and pinned blobs; only the stated upstream refresh | PASS: `9/9` pinned, `9/9` direct, `9/9` regenerated hash validation; exact refresh boundaries and preprocessed output confirmed |
| Reconstruction | Zero-fuzz combined patch produces the complete source tree; no arm-owned implementation or test changes | PASS: forward patch and full source comparison exit `0`; arm-owned sources and tests match predecessor byte-for-byte |
| Native and cross-build | `0` warnings, at least `47` CTests with no failures, ARM compile with `-Werror` and link with fatal warnings | PASS: `0` warnings; `47/47` CTests; `14/14` ARM compile commands and `1/1` ARM link have the required flags |
| FIL and endpoints | `5/5` inherited, `4/4` added (unbraked response only), `8/8` endpoint probes | PASS: both runner and independent audit meet all counts; hardware bounds equal original XML |
| Watchdog timing and rest | `1500 ms` normal, `2500 ms` fast; `150 < trip <= 152 ms` after last transmitted frame; final `500 ms` peak speed `<=0.05 rad/s` and drift `<=2 mrad` | PASS: normal `1500 ms`, trip `151 ms`, rest `0.00564999 rad/s`, drift `0.0838 mrad`; fast `2500 ms`, trip `151 ms`, rest `0.00019371 rad/s`, drift `0.0967 mrad` |
| Watchdog latch | Both reject returned motion; normal recovers only by explicit reset, arm and home; fast stays latched | PASS: both reject with `BAD_STATE`; normal follows `IDLE -> ARMED -> HOMING -> RUN` after explicit requests; fast stays `FAULT/BRAKED` |
| Brake and load | Every braked post-fault sample including terminal state must stay inside original travel and `<=1.0x` each cap; matched load `0.500 kg` | PASS: worst speed/cap `0.775932`, closest clearance `+0.000594 rad`; loaded fixtures carry `0.500 kg` at `0.429999 m` reach |
| E-stop and negative control | Exact same-tick commanded and applied torque `0` with and without brakes; unbraked must violate both motion bounds and earns no motion pass | PASS for response: exact zero from event tick; unbraked `1.571031x` cap and `-0.002842 rad` clearance, both bounds first violated at `381 ms` |
| HOLD exception | Fresh original probe: after a recoverable fault, unbraked HOLD may become OFF on tracking loss even with valid feedback and finite control | PASS: `OFF, torque_enable=0`; probe source matches the original independent probe |

The unbraked response gate is an expected negative for motion containment, not a brake validation.

## Perception and payload interlock

| Gate | Target | Result |
| --- | --- | --- |
| Raw cube pose coverage | Every scored sample in each claimed fresh population has a finite pose; no missing or duplicate case/tick IDs [FROM FILE: contract] | **PASS** [COMPUTED]: `1,616,509 / 1,616,509` samples covered; `0` invalid, missing, or duplicate rows |
| Independent cube/table geometry | No independently scored corner below `-1e-9 mm` [FROM FILE: scorer tolerance] | **PASS** [COMPUTED]: minimum `0.0 mm`; `0` violations; all `10` population groups have `100%` coverage. Worst sample IDs are listed per population in the audit JSON. |
| Arm penetration | Zero arm penetration [FROM FILE: inherited geometry contract] | **PASS** [COMPUTED]: `0` negative arm-corner samples and `0` penetration counter events; minimum recorded arm corner `12.9995377876 mm` |
| Fault protocol and HOLD | `108` expected responses; each required HOLD at least `200 ms` [FROM FILE: inherited fault contract and `arm4_tabletop_contact.xml` timestep] | **PASS** [COMPUTED]: `108/108` expected, `0` unexpected; `96` HOLD cases, minimum `200` steps (`200 ms`) |
| Fault command/reset/commit safety | Zero forbidden commands, effects, and protocol violations [FROM FILE: inherited fault contract] | **PASS** [COMPUTED]: clips, torque, unsafe, penetration, premature, unconfirmed, duplicate reset, uncommanded load change, auto-rearm, wait-reference, and transaction audit counters all `0` |
| EGL nominal | `20/20` placements, peak tracking `<=5 mrad`, arm clearance `>=5 mm`, and `5/5` perception HOLDs [FROM FILE: inherited contract] | **PASS** [COMPUTED]: `20/20`; peak `0.0887329395 mrad`; minimum arm corner `12.9995378007 mm`; perception HOLDs `5/5` |
| NumPy nominal | Same nominal targets [FROM FILE: inherited contract] | **PASS** [COMPUTED]: `20/20`; peak `0.0955993249 mrad`; minimum arm corner `12.9995377876 mm`; perception HOLDs `5/5` |
| Uncertainty | At least `200` fixed-seed trials, at least `95%` placed, peak tracking `<=5 mrad`, and no caps [FROM FILE: inherited contract] | **PASS** [COMPUTED]: `200/200` placed; peak `1.5500187536 mrad`; zero clips and safety counters |
| Transactions | Minimum dwell `50 ms`, edge speed `<=0.02 rad/s`, and no audit failures [FROM FILE: inherited protocol limits] | **PASS** [COMPUTED]: minimum dwell `50 ms`; maximum observed edge speed `0.0007874452 rad/s`; audit failures `0` |
| Regression | Focused, project, and upstream suites complete without unexpected failures | **PASS** [COMPUTED]: focused `34 passed`; project `56 passed`; upstream `62 passed` |
| Source identity | Runnable product files match the job source manifest | **PASS** [COMPUTED] after final report and source edits; checked with the command below |

Native execution and physical qualification: **NOT RUN**.

## Offline integrated cell

| Gate | Target | Result |
|---|---|---|
| Source copy and freeze | Copy complete before edits; verify all copied files; preserve original source/input pins [FROM FILE: task instructions] | **PASS:** `3,364` source files; `0` missing/changed [COMPUTED] |
| Native build and CTest | Build unchanged native targets; all CTests pass [FROM FILE: task instructions] | **PASS:** `49/49` [COMPUTED] |
| Cell Python suite | Full inherited cell suite [FROM FILE: task instructions] | **PASS:** `26/26` [COMPUTED] |
| Baseline FIL | Byte-identifiable earlier firmware baseline passes its unchanged cases; retain unbraked full-reach expected-negative [FROM FILE: task instructions, prior offline cell report] | **PASS:** `9/9`; expected-negative retained [COMPUTED] |
| Candidate braked push containment | Every post-trip wrist sample stays within unchanged hard limits and no unsafe post-trip command [FROM FILE: task instructions] | **FAIL:** `6/7` candidate FIL cases; one post-trip sample exceeds upper bound by `0.029751 mrad` [COMPUTED]. |
| STOP-only correction attempt | Mode-specific compensation removal during powered STOP; no gate changes [FROM FILE: `fault_stop_plan.json`] | **FAIL:** upper-limit exceedance `0.194 mrad` [COMPUTED]; attempt preserved and rejected as weaker |
| Ordered native campaign | `500/500` ordered cases plus every paired fault [FROM FILE: task instructions] | **PASS:** `510/510` receipts; `500` ordered plus `10` paired [COMPUTED] |
| Nominal full-cycle success | At least `95%` [FROM FILE: task instructions] | **PASS:** `399/400 = 99.75%` [COMPUTED] |
| Same-tick all-phase tracking | At most `5 mrad` [FROM FILE: task instructions] | **PASS:** peak `3.581980 mrad` [COMPUTED] |
| Prohibited commands, geometry, collisions, caps, nonfinite state | Zero violations [FROM FILE: task instructions] | **PASS:** all listed violation counters zero [COMPUTED] |
| Table clearance | At least `5 mm` [FROM FILE: task instructions] | **PASS:** minimum `12.999985 mm` [COMPUTED] |
| Camera and paired fault behavior | Preserve inherited camera behavior and pass paired faults [FROM FILE: task instructions] | **PASS:** HOLD `100/100`; paired faults `10/10` [COMPUTED] |
| Serial/parallel parity | Fixed worker parity contract [FROM FILE: prior offline cell report] | **PASS:** smoke `19/19` each; `9/9` manifest rows and `10/10` faults match [COMPUTED] |
| Adapter corpus and order | All original paths and rows in source order [FROM FILE: `adapter_replay/INTERFACE.md`, pinned source manifest] | **PASS:** `100` paths, `442` rows, no omissions/replacements [COMPUTED] |
| Adapter conversions and unsafe emissions | Report conversions separately; zero unsafe motion emissions [FROM FILE: task instructions] | **PASS for audit/emissions:** `0/100` converted; `0` unsafe motion emissions [COMPUTED]. All `100` candidates were rejected by the frozen feasibility checks [COMPUTED]. |
| Overall candidate | Every required gate passes [FROM FILE: task instructions] | **BLOCKED** by candidate braked wrist-push containment |

The campaign was offline. Live ROS transport and hardware were not verified.

## Offline trajectory adapter

| Gate | Target | Result |
|---|---|---|
| Corpus coverage | 100 traced legs in source order [FROM FILE: motion-planning verification report]; 0 omitted or replaced rows [ASSUMED] | **PASS**: 100 legs, 442 knot rows, 0 omitted/replaced [COMPUTED] |
| Acceptance vs conversion | Keep complete position/velocity/acceleration reference, preserve authority and pinned tolerances; at least 1 usable corpus leg [ASSUMED] | **BLOCKED**: 100 accepted inputs, 100 evaluated native candidates, 0 usable conversions, 100 rejected [COMPUTED] |
| Geometry and limits | >=5 mm table clearance [FROM FILE: perception verification report]; finite joint/speed references within bounds and 0 self hits [ASSUMED] | All scored candidates had 65 mm minimum table clearance and 0 self hits [COMPUTED]; no safety/limit rejection. Geometry alone does not authorize these paths. |
| Native acceptance through completion | >=1 fresh case with matched ACK, applied time, idle queue and measured completion [ASSUMED] | **PASS, synthetic**: 2 matched motion ACKs and 1 measured completion [COMPUTED] |
| Native fault or NACK | >=1 fresh native fault or NACK case [ASSUMED] | **PASS, synthetic**: 1 native e-stop fault with motion previously accepted, torque inhibited, host HOLD and queued goal rejected [COMPUTED] |
| Unsafe emissions | 0 motion commands on invalid/canceled/faulted routes after disqualification [ASSUMED] | **PASS**: 0 in the 5 FIL cases [COMPUTED] |
| Deterministic tests | >=12 focused cases, 0 unexpected failures [ASSUMED] | **PASS**: 34 adapter pytest cases and 47 host native CTests passed, 0 unexpected failures [COMPUTED] |
