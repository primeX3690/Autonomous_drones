# Automated test record — Follow-up audited package

Run date: 2026-11-15 (Asia/Kolkata session).
Validation environment: Linux x86_64, GCC 14.2.0, CMake, OpenSSL 3.5.7, Python 3.13.5.

| Check | Result |
|---|---|
| CMake configure | PASS |
| Full C++ source build | PASS |
| CTest total | 11/11 PASS |
| `research` | PASS |
| `crypto` (ML-KEM-768 local loopback + AES-256-GCM) | PASS |
| `decision_engine` | PASS |
| `edge_cases` (34 IDs; exact advisory/warning/critical boundaries, invalid and stale data) | PASS |
| `edge_handler_adapters` (34 registered diagnostic adapters) | PASS |
| `fail_safe_adapters` (15 registered policy adapters) | PASS |
| `fail_safe_supervisor` (15 policies, latching/reset, multi-fault aggregation, invalid-input inhibit) | PASS |
| `state_matrix` | PASS |
| `latency_5khz` functional iteration test | PASS; not a real-time performance test |
| `mission_execution` (preflight, geofence, energy reserve, communications loss, abort and safe hold) | PASS |
| Independent sensor integrity register (8 grouped checks) | PASS |
| Dashboard Python unit tests | 4/4 PASS |
| Airframe sizing Python unit tests | 2/2 PASS |
| `aerospace_demo` | PASS; reports simulated adapter, 34 policies, 15 fail-safe policies and local crypto demo |
| `mission_demo` SAR | PASS; ENROUTE → ON_STATION → RETURN_TO_BASE → LANDED |
| `maritime_patrol_demo` | PASS; ENROUTE → ON_STATION → RETURN_TO_BASE → LANDED |

## Scope of evidence
The 34 edge-case entries are policy descriptors and generic diagnostic adapters driven by normalized risk scores. They are not 34 independent raw-sensor detection algorithms. The eight sensor checks are generic input-integrity validation groups, not eight calibrated physical sensor algorithms. The 15 fail-safe entries are software policies and a software latch, not a certified independent safety system.

## Not performed
Windows/MSVC build, physical hardware integration, HIL, RF testing, sensor calibration, environmental testing, flight testing, airworthiness certification, military acceptance, and partner-led safety review were not performed. The 5 kHz test verifies a functional iteration count only. CAD is an outer-envelope concept and was not revalidated as a flightworthy structure.

## SIL intelligence and sizing increment — 2026-12-04

- The changed `decision_engine`, `health_intelligence`, and `sensor_diagnostics` test binaries compiled and passed with the available Windows GNU C++20 compiler using `-Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror`.
- Windows/MSVC CMake configure and Release build: PASS with OpenSSL 3.5+ absent; CMake selected the fail-closed crypto-disabled implementation.
- CTest: 13/13 PASS; the crypto test verifies disabled operations reject requests and clear output buffers. This is not a cryptography test.
- Dashboard Python tests: 7/7 PASS.
- Expanded airframe sizing Python tests: 5/5 PASS; example JSON and calculator run PASS.
- OpenSSL-backed ML-KEM/AES-GCM operations were not exercised because OpenSSL Crypto 3.5+ is not installed locally.
- No HIL or physical aircraft behavior was tested.

## Offline SIL flight/navigation increment

Validation environment: Windows/MSVC, CMake Release configuration.

| Check | Result |
|---|---|
| CMake build | PASS |
| CTest total | 16/16 PASS |
| `flight_control` | PASS; PID/LQR virtual allocation and closed-loop 6-DOF response with wind-driven aerodynamic disturbances |
| `navigation_ekf` | PASS; inertial prediction plus GNSS, barometric and terrain-elevation updates |
| `mission_execution` | PASS; mission/geofence behavior, including altitude-aware diversion paths |
| `telemetry_packet` | PASS; in-memory 28-byte serialization, CRC and malformed-frame checks |
| OpenSSL-backed crypto | NOT EXERCISED; OpenSSL 3.5+ unavailable, fail-closed behavior verified by the `crypto` test |
| Physical I/O / HIL / flight behavior | NOT TESTED |

The telemetry packet is a custom simulation-only format, not MAVLink or a transport protocol. The 6-DOF coefficients and controller gains are research inputs and have not been validated for an aircraft. The route planner's segment checks use 25 m sampling, so narrower geofence features may be missed.

## Safety, edge-case and fault-management increment

- Windows/MSVC Release rebuild: PASS.
- Targeted CTest for edge cases, handler registry, fail-safe adapters/supervisor and independent sensor monitor: 5/5 PASS.
- Full CTest suite at that increment: 16/16 PASS.
- Registry checks verify exactly 34 unique edge-case IDs with domain metadata and 15 unique fail-safe policies.
- Edge-case tests cover individual critical handlers, deterministic multi-case escalation and 256-event log bounds.
- Fail-safe tests cover all 15 policy transitions, one-level propagation, conflicting actions, safe-state verification, reset gating and bounded event logging.
- Independent sensor tests individually exercise the eight exposed checks and confirm rejected input does not advance source history.
- All behavior is in-memory simulation/state-machine logic; physical I/O, HIL and flight behavior were not tested.

## Final dashboard, testing and verification increment

Run date: 2026-12-04. Validation environment: Windows/MSVC Release; local Python 3.14; localhost browser.

| Check | Result |
|---|---|
| CMake configure/build | PASS |
| Full CTest suite | 17/17 PASS |
| `dashboard_streamer` | PASS; validates simulation-only C++ JSON snapshot schema/counts and rejects invalid/non-finite data |
| `latency_5khz` aggregate loop | PASS; two probes: mean 7.87/8.57 µs and p99 12.8/12.7 µs; both metrics below 200 µs |
| Observed aggregate-loop maxima | 348.4/91.3 µs across the two probes; one exceeded 200 µs, so no per-cycle worst-case guarantee is established |
| Python `pytest -q` | 14 passed |
| Dashboard browser validation | PASS; rendered 34 edge-case, 15 fail-safe and 8 sensor-check rows; simultaneous injections updated synthetic states and clear-all reset them |
| External CDN / C++ engine / hardware link | NONE |

The latency fixture times the decision engine, all 34 registered edge cases, all 15 fail-safe policies and the eight-check independent monitor in one aggregate loop. It gates mean and p99 only; it is an empirical host-SIL benchmark, not a hard real-time or 5 kHz certification. Dashboard telemetry is Python-generated synthetic data and is not sourced from the C++ engine. PQC is displayed as not connected/provider unavailable, not as a live cryptographic link. No HIL or physical I/O was tested.
