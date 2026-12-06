# Safety verification traceability — research demonstrator

## Scope and safety boundary

This package contains an independent software cross-check for generic sensor samples, deterministic edge/fail-safe registries, and a localhost synthetic dashboard. It is a software-in-the-loop (SIL) research aid only. It is not an aircraft safety case, certified monitor, flight-control law, actuator interlock, or hardware watchdog. No output is connected to an aircraft, propulsion controller, or physical actuator.

The eight named sensor checks are separately indexed and individually exposed in `docs/SENSOR_CHECK_REGISTER.md`.

## Independent sensor monitor checks

| Test ID | Check | Injected condition | Expected result | SIL test |
|---|---|---|---|---|
| SC-01 | NaN / Infinity rejection | NaN, then infinity | Reject | `test_independent_sensor_monitor` |
| SC-02 | Range validation | out-of-range value; invalid/reversed configuration | Reject | same |
| SC-03 | Stale-data rejection | age exceeds maximum | Reject | same |
| SC-04 | Future-timestamp rejection | sample timestamp later than `now_ms` | Reject | same |
| SC-05 | Duplicate-sequence detection | duplicate and decreasing sequence | Reject | same |
| SC-06 | Timestamp-rollback detection | earlier timestamp | Reject | same |
| SC-07 | Authentication requirement | required authentication absent | Reject | same |
| SC-08 | Sensor-source identity validation | zero or unexpected configured source ID | Reject | same |
| REC-01 | State preservation and reset | rejected sample followed by valid sample; explicit source reset | Reject, then accept | same |

The monitor keeps per-source sequence and timestamp state. A rejected sample does not advance that state. The caller remains responsible for logging, fault escalation, and deciding whether the simulation may continue.

## Traceability to existing registers

| Requirement group | Source of truth | Verification IDs | Coverage / limit |
|---|---|---|---|
| EC-01…EC-34 thresholds and response tokens | `src/research/edge_case_monitor.cpp` | `edge_cases`, per-entity EC-01…EC-34 in `test_edge_cases.cpp` | Policy thresholds consume normalized test risk scores, not physical sensor streams |
| EC-01…EC-34 adapter registration, domains, batch escalation and bounded events | `src/edge_handlers/registry.cpp` | `edge_handler_adapters`, EC-01…EC-34 | Exact 34-entry software registry; not 34 independent physical detectors |
| FS-01…FS-15 descriptors and policy evaluation | `src/failure_modes/safety_registry.cpp` | `fail_safe_adapters`, FS-01…FS-15 | Exact 15-entry software registry |
| Fault propagation, conflicts, supervisor state, event log and recovery gate | `src/failure_modes/safety_registry.cpp` | `fail_safe_supervisor`, FS-01…FS-15, MF-01 | One-level deterministic propagation model; reset remains a demo boolean authorization |
| SC-01…SC-08 independent sensor checks | `src/safety_independent/independent_monitor.cpp` | `independent_sensor_monitor`, SC-01…SC-08 | Generic validation only, not calibrated sensor algorithms |
| C++ dashboard snapshot serialization | `dashboard_visualizer/telemetry_streamer.cpp` | `dashboard_streamer` | In-memory JSON only; engine/network connection is deliberately absent |
| Local dashboard schema, control paths and 50 Hz WebSocket | `dashboard_visualizer/server.py` | pytest `DashboardTests` | Python-generated synthetic data, loopback only |
| Mission / flight simulation | mission and 6-DOF modules | corresponding SIL tests | No aircraft-level or combat autonomy validation |

## Fault-injection campaign status

The tests deterministically inject each of the 34 edge IDs, all 15 fail-safe IDs, each of the eight independent sensor-check failures, simultaneous faults, sensor-state recovery, and reset denial while faults remain. The Python dashboard also accepts scenario presets and individual edge, fail-safe, and sensor faults; all are applied to synthetic in-memory state. These are software unit-level injections, not hardware-in-the-loop tests, RF tests, sensor-bus tests, environmental qualification, or flight tests.

## Required next verification stages

1. Add property-based and fuzz tests for parsers, timestamp arithmetic, configuration loading, and public input structures.
2. Measure the aggregate loop on additional supported compilers/hosts; the current test gates mean and p99, while the observed maximum exceeded 200 µs.
3. If a hardware program is later approved, define signal-specific units/calibration, hazard analysis, independence requirements, and independent verification before considering any physical integration.

## Acceptance criteria for this increment

- C++20 Release build succeeds with the expanded in-memory dashboard serializer.
- CTest: 17/17 passed; Python pytest: 14 passed for this increment.
- Exactly 34 edge handlers, 15 fail-safe policies, and eight individually reported sensor checks are registered/tested.
- Dashboard browser check rendered all three registries and exercised simultaneous injection and clear-all locally.
- No physical I/O, HIL, or C++ engine connection is claimed.
