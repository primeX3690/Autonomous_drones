# IISc / iDEX Technical Demonstrator Brief

## Project
**Indigenous Autonomous Aerospace Research Platform — Non-Kinetic Research Demonstrator**

## What can be demonstrated today
1. A configurable 6-DOF rigid-body software research simulator.
2. A 34-entry edge-case diagnostic policy catalogue with severity thresholds, sample-age/authentication gates and non-actuating responses.
3. A 15-policy software fail-safe supervisor with safe-state latching, reset gating and multi-fault test coverage.
4. Eight grouped independent sensor-input integrity checks.
5. GNSS-denied inertial dead-reckoning baseline with explicit uncertainty growth.
6. Passive sensor-quality evaluation and communication-link health scoring.
7. Geofence- and energy-preflight-validated software mission management for SAR and maritime-patrol examples.
8. Local ML-KEM-768 / HKDF-SHA256 / AES-256-GCM cryptographic primitive demonstration.
9. Parametric large-UAV outer-envelope concept CAD and preliminary sizing arithmetic.
10. Localhost-only telemetry dashboard using simulated data.

## Demonstration sequence
- Build the C++ project and run CTest.
- Run `aerospace_demo` to show simulator, edge-case/fail-safe inventory and crypto-provider status.
- Run `mission_demo` for a search-and-rescue software mission.
- Run `maritime_patrol_demo` for a maritime-patrol software mission.
- Run dashboard unit tests and launch the local dashboard.
- Review the edge-case, fail-safe, sensor-integrity and fault-injection registers.

## What is not claimed
This is not a flight-ready aircraft or certified flight-control system. It has no physical aircraft interface, weapon interface, autonomous target selection, attack guidance, weapon release, fire control, electronic attack, or lethal engagement function. It does not detect or classify an adversary for engagement. Passive warning and environmental observations are diagnostic-only.

The 34 entries are normalized-risk policy evaluators, not 34 raw sensor algorithms. The eight checks validate generic sample integrity, not calibrated physical sensor performance. The 15 fail-safe rules are software-only and are not independent certified hardware protection.

## Proposed joint work with IISc / authorised defence partner
- Agree on a non-kinetic research problem statement and safety boundary.
- Define sensor data formats, units, calibration evidence and bench test fixtures.
- Conduct partner-supervised sensor fault injection and multi-fault testing.
- Review the 6-DOF model, inertial drift assumptions and energy model against approved reference data.
- Define independent safety architecture, hazard analysis, access control, audit logging and test acceptance criteria.
- Only after institutional review and approvals, plan any isolated bench/HIL work. No flight or operational integration is implied by this package.

## Reproducibility
See `docs/TEST_RESULTS.md`, `docs/ENGINEERING_AUDIT_REPORT.md`, `docs/EDGE_CASE_REGISTER.md`, `docs/FAIL_SAFE_REGISTER.md`, `docs/SENSOR_CHECK_REGISTER.md` and `docs/verification/TRACEABILITY_AND_FAULT_INJECTION.md`.
