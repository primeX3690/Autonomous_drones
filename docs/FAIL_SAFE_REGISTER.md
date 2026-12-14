# Fail-safe register — 15 executable software policies

## Implementation status

All 15 policies have unique descriptors and deterministic evaluators in `src/failure_modes/safety_registry.cpp`. The `SafetySupervisor` aggregates asserted faults, derives a one-level simulated propagation mask, detects differing policy actions, verifies state invariants, and records decisions in a bounded 128-event log. A latched reset requires maintenance authorization, a caller clearance assertion, and no active/propagated fault or invalid input in the latest evaluation.

All responses are confined to the software research process. The project has no physical bus switch, engine controller, actuator driver, payload release path, flight guidance output, or automatic in-flight recovery interface.

| ID | Test ID | Fault | Software response | Severity behavior |
|---:|---|---|---|---|
| 1 | FS-01 | Processor heartbeat timeout | Recommend safe hold | Latch safe hold |
| 2 | FS-02 | Primary bus integrity failure | Isolate logical data source | Latch safe hold |
| 3 | FS-03 | Scheduler deadline overrun | Invalidate timing status | Latch safe hold |
| 4 | FS-04 | All primary sensors stale | Invalidate state estimate | Latch safe hold |
| 5 | FS-05 | Power bus undervoltage | Shed simulated load | Latch safe hold |
| 6 | FS-06 | Actuator feedback disagreement | Inhibit simulated output | Latch safe hold |
| 7 | FS-07 | Unrecoverable structural-health flag | Stop simulation | Latch simulation stopped |
| 8 | FS-08 | Invalid numeric input / NaN | Reject input | Invalid inputs fail closed; caller must review |
| 9 | FS-09 | Telemetry age exceeded | Mark telemetry stale | Latch safe hold |
| 10 | FS-10 | Clock synchronization loss | Invalidate time-dependent fusion | Latch safe hold |
| 11 | FS-11 | Authentication failure | Reject unauthenticated packet | Caller must review; no packet is accepted by this policy |
| 12 | FS-12 | Memory/resource threshold exceeded | Apply software backpressure | Caller must review; no new workload is admitted by policy |
| 13 | FS-13 | Configuration/version mismatch | Refuse startup | Latch startup inhibited |
| 14 | FS-14 | Thermal limit exceeded | Recommend safe hold | Latch safe hold |
| 15 | FS-15 | Watchdog self-test failure | Require maintenance review | Latch startup inhibited |

## Supervisor behavior

- `ReadyForSimulation`: no fault and no prior latch.
- `SafeHoldLatched`: a fault requires the research process to remain in a safe state.
- `SimulationStopped`: critical structural-health flag (ID 7).
- `StartupInhibited`: invalid safety input, configuration/version mismatch, or watchdog self-test failure.
- A latched state remains latched after the fault bit clears. `acknowledge_reset()` succeeds only when the caller supplies both `maintenance_authorized=true` and `all_faults_cleared=true`.
- Policy interactions are reported in `policy_conflict_mask`; the supervisor preserves its deterministic precedence: invalid input/startup inhibit, then structural stop, then safe hold.
- `propagated_fault_mask` records modelled downstream policy implications separately from directly asserted `active_fault_mask`. Propagated conditions are simulation diagnostics, not measured hardware faults.
- Each returned `SafetyDecision` carries `safe_state_verified`; `verify_safe_state()` checks the result against its fault masks and required latch state.

These boolean authorization inputs are a software demonstration interface, not an identity/access-management system. A production system would require authenticated roles, independent safety architecture, durable audit logging, secure boot, verified watchdog hardware, and safety review.

## Verification

`tests/sil/test_fail_safe_supervisor.cpp` tests all 15 IDs for clear, asserted, and invalid-input states, then verifies each simulated transition, propagation, conflict reporting, safe-state verification, event logging, reset denial while faults remain, authorized recovery, and simulation-stop behavior.

| Sequence test ID | Injected policy inputs | Expected verification |
|---|---|---|
| MF-01 | FS-01 + FS-05 + FS-11 | Combined active/propagated masks, action conflict, verified safe-hold state |
| MF-02 | FS-07 + FS-13 + invalid monitor input | Startup-inhibit precedence, conflict report, verified state |
| REC-01 | Clear fault, then request reset with/without authorization | Reset denied while unsafe; accepted only after observed clear and authorization |

## Parachute trigger

The parachute trigger is raised only while armed.
