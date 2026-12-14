# Autonomous Aerospace Research Platform — Updated Research Baseline

**Purpose:** large-UAV-oriented aerospace software research, software-in-the-loop dynamics, avionics health monitoring, GNSS-degraded navigation research, passive sensor-quality evaluation, communication resilience, secure-telemetry primitives, and fail-safe policy validation.

**Not flight software. Not certified. Not connected to aircraft hardware. Not a combat or weapon-control system.**

## What is included

- **6-DOF rigid-body research simulator:** translational/rotational state, quaternion attitude, full symmetric inertia tensor with Ixz product, gravity in NED coordinates, finite-value checks, and bounded integration step. Configuration is required before dynamics update.
- **Research health-state decision engine:** classifies ready, degraded, safe-hold and abort-review states from health inputs, resource pressure and state uncertainty; retains a bounded structured decision trace and does not generate flight commands.
- **Health intelligence:** deterministic propulsion, power, battery, structural-strain and component-service indicators. Thresholds are caller-supplied research values; service margin is not a remaining-useful-life prediction.
- **Sensor diagnostics:** bounded multi-sensor robust aggregation, confidence estimation, pairwise agreement and outlier reporting. It does not provide a navigation solution or aircraft guidance.
- **Avionics health monitor:** stale sensor, actuator-feedback disagreement and power-health diagnostics.
- **GNSS-denied navigation baseline:** fixed-size six-state position/velocity EKF with GNSS position, barometric altitude and terrain-elevation updates; uncertainty growth and model limitations remain explicit.
- **Virtual flight control:** configurable PID/LQR attitude math and normalized virtual surface allocation, coupled in SIL tests to a wind-aware 6-DOF simulator with aerodynamic force and moment models. Gains and coefficients are research inputs, not flight-validated.
- **Passive sensor-quality fusion:** confidence/quality-weighted observations; no target designation or weapon-quality track output.
- **Communication resilience monitor:** SNR, packet loss, latency and authentication health scoring. It does not transmit or jam RF.
- **Exactly 34 registered edge-case policies:** distinct domain metadata, risk-score thresholds, sample-age/authentication gates, deterministic response recommendations, multi-case escalation and a bounded event log. These are policy adapters, not 34 raw-sensor detectors.
- **Exactly 15 fail-safe policies:** deterministic fault evaluation, simulated propagation and conflict reporting, verified/latching software-safe states, bounded event logging and gated recovery.
- **Secure telemetry primitive demo:** OpenSSL ML-KEM-768 KEM, HKDF-SHA256 and AES-256-GCM local loopback example when OpenSSL 3.5+ provider support is available. The crypto API fails closed when it is not; no substitute crypto is used.
- **Exactly 8 separately exposed independent sensor checks:** NaN/infinity, range/configuration, stale data, future timestamp, duplicate/non-increasing sequence, timestamp rollback, authentication and source identity. See `docs/SENSOR_CHECK_REGISTER.md`.
- **Host hardware abstraction:** deterministic simulated telemetry. BSP is inert; no hard-coded MMIO or physical I/O.
- **Local SIL dashboard:** offline-capable Python standard-library HTTP/WebSocket server bound to `127.0.0.1`, streaming synthetic 50 Hz flight, sensor, system, communications/PQC, 34-edge and 15-policy status. Virtual fault injection updates only the dashboard's in-memory simulation state; it does not connect to the C++ engine or hardware.
- **Dashboard telemetry snapshot:** C++ `TelemetryStreamer` validates and serializes complete SIL snapshot metrics to in-memory JSON; it has no network or hardware I/O.
- **Large-UAV concept geometry:** parametric 8 m-span-class high-wing twin-boom outer-envelope CAD (`.scad` + exported `.stl`) plus a separate concept profile. This is not a structural or flight-validated airframe.
- **Mission autonomy demonstrator:** geofence-aware route validation with altitude bounds and virtual boundary-diversion waypoints, energy-reserve preflight, waypoint progression, on-station events, simulated return-to-base/landed states, and safe-hold gating for SAR and maritime-patrol scenarios. No flight-control outputs are generated.
- **In-memory telemetry codec:** fixed 28-byte simulation-only frame encoding/decoding with sequence, timestamp, float fields and CRC32; not MAVLink and not connected to a physical port.
- **Preliminary sizing tool:** planform metrics plus optional point-mass CG/inertia, payload fit, assumed parabolic drag polar, idealized static load, and constant-cruise energy/range estimates from declared assumptions; not a validated flight envelope, structure, or propulsion design.

## Motor-loss fault tolerance (SITL)

`core_ai/flight_dynamics/fault_tolerant_quad.hpp` detects one failed motor from ESC feedback (8 ms) and lands on the other three using a weighted pseudo-inverse allocator (roll/pitch 1.0, yaw 0.02). All randomised runs land with tilt below 75 deg. Tilt stays at or below 45 deg in 900/900 runs **only when motor lag is 20 ms or less**; with 10-30 ms lag the worst case is about 52 deg. Measure real motor lag before relying on this. See `docs/FAULT_TOLERANCE_REPORT.md`.

## Airframe profiles and fixed-wing UAV (SITL)

`airframe_demo quad` or `airframe_demo fixed-wing` selects a profile. The 1,500 kg civilian cargo/survey model (500-3000 m), surface reallocation, air-data dead reckoning and engine-out glide with flare are in `fixed_wing_uav.hpp`. Results: `docs/FIXED_WING_SITL_REPORT_101.md` and `_501.md`. All aerodynamic and engine values are assumed. Landing is on flat ground with no site selection.

## Windows and HITL status

`run_all.bat` builds, runs CTest and the Python tests. The code was checked by cross-compiling with MinGW; it has not been compiled with MSVC here. No hardware-in-the-loop run has been done, and the new fault-tolerant and fixed-wing controllers are not connected to the MAVLink HIL bridge for actuator feedback.

## 6-DOF correction

Earlier versions turned the velocity vector with the body during rotation. This is fixed and covered by a regression check in `test_flight_control`; results produced before the fix should not be relied on.

Multirotor users of `NavigationEkf` should set `gravity_tilt_alignment = false`.

## Important interpretation of the 34 edge cases

The 34 IDs each have their own descriptor, advisory/warning/critical policy values, sample-age limit, authentication requirement where applicable, and response classification. The evaluator currently consumes a normalized risk score supplied by an upstream scenario-specific monitor. It does not yet include 34 raw sensor adapters or airframe-calibrated physical detection algorithms. The included risk-score values are software policy test values, not operational flight thresholds. See `docs/EDGE_CASE_REGISTER.md`.

## Fail-safe behavior

The 15 policies are executable software rules. The supervisor can latch `SafeHoldLatched`, `SimulationStopped`, or `StartupInhibited` states and only release a latch when the caller confirms both maintenance authorization and clearance of all faults. This is not an independent certified safety monitor; the authorization flags are demo inputs, not a production access-control system. See `docs/FAIL_SAFE_REGISTER.md`.

## Important count reconciliation

The archive has 34 edge-case IDs (1–34), not 32. Automated tests cover all 34 registered policy IDs and their severity/data-quality paths. There are 15 fail-safe policies. The separate independent sensor monitor groups eight input-integrity checks; these are generic validation checks, not physical sensor algorithms.

## Build on Windows (VS Code / PowerShell)

### Required tools

- Visual Studio 2022 Build Tools with **Desktop development with C++**, MSVC v143 and Windows 10/11 SDK.
- CMake 3.22+.
- Git.
- Python 3.10+ for dashboard tests.
- Optional: OpenSSL 3.5+ with the ML-KEM-768 provider enabled for the local cryptographic demo. Without it, CMake builds the crypto-disabled implementation and crypto operations reject requests.

Install CMake and Git with:

```powershell
winget install --id Kitware.CMake -e
winget install --id Git.Git -e
```

In Visual Studio Installer, select **Desktop development with C++**. Open **Developer PowerShell for VS 2022**.

### Optional OpenSSL using vcpkg

```powershell
Set-Location $HOME
if (-not (Test-Path .\vcpkg)) {
    git clone https://github.com/microsoft/vcpkg.git
}
Set-Location .\vcpkg
.\bootstrap-vcpkg.bat
.\vcpkg.exe install openssl:x64-windows
$env:VCPKG_ROOT = (Get-Location).Path
```

### Configure, build, test and run

Extract this ZIP, then update the project path if needed:

```powershell
Set-Location "$HOME\Desktop\Autonomous-System-main"
cmake --version
cl
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DBUILD_TESTING=ON
cmake --build build --config Release --parallel 2
ctest --test-dir build -C Release --output-on-failure
.\build\Release\aerospace_demo.exe
.\build\Release\mission_demo.exe
.\build\Release\maritime_patrol_demo.exe
```

### Run the dashboard

Open a second terminal:

```powershell
Set-Location "$HOME\Desktop\Autonomous-System-main\dashboard_visualizer"
py -3 -m unittest -v test_server.py
py -3 server.py
```

Open `http://127.0.0.1:5000`. The dashboard is local-only and simulated. Press Ctrl+C to stop.

## Test suites

The configured CTest suite currently contains 17 tests. The follow-up audit and subsequent SIL increments added the independent sensor monitor, health/sensor diagnostics, virtual flight control, navigation EKF, telemetry codec and dashboard snapshot serializer suites.

- `research`: 6-DOF configuration guard, Kalman filter, avionics health, communication quality, inertial dead-reckoning and passive sensor checks.
- `decision_engine`: research health-state classification, caller-reported runtime pressure/uncertainty, mission-priority review flag, and bounded decision trace; no flight guidance.
- `health_intelligence`: threshold-based propulsion, power, battery, structural-strain and component-service indicators; not a remaining-useful-life model.
- `sensor_diagnostics`: robust scalar aggregation, confidence, pairwise agreement and outlier detection.
- `flight_control`: PID/LQR and allocation math, plus a closed-loop virtual attitude response to wind-driven aerodynamic disturbances.
- `navigation_ekf`: inertial prediction and GNSS, barometric-altitude and terrain-elevation updates with covariance checks.
- `telemetry_packet`: in-memory 28-byte frame round-trip, CRC and malformed-frame checks.
- `dashboard_streamer`: validated in-memory JSON snapshot serialization for the dashboard's fixed panel counts; no I/O.
- `crypto`: exercises OpenSSL-backed ML-KEM/AES-GCM when supported; when OpenSSL 3.5+ is unavailable, verifies fail-closed rejection and output clearing. No XOR or homemade fallback is used.
- `edge_cases`: all 34 descriptors, severity boundaries, stale/invalid data and authentication gates.
- `edge_handler_adapters`: all 34 legacy source paths registered to the matching diagnostic policy.
- `fail_safe_adapters`: all 15 fail-safe source adapters registered to their policy evaluator.
- `fail_safe_supervisor`: all 15 policies, latched safe state, reset gating and stop/inhibit outcomes.
- `state_matrix`: research-state transition checks.
- `latency_5khz`: measures an aggregate SIL cycle including decision, all 34 edge handlers, all 15 fail-safe policies and the independent sensor monitor; checks mean and p99 against 200 µs. It does **not** prove hard real-time performance.
- `mission_execution`: preflight, geofence, route-energy estimate, waypoint progression, communications loss, abort and safe-hold paths.
- `tests/sil/test_airframe_sizing.py`: planform, point-mass CG/inertia, payload fit, assumed drag polar, idealized static load, energy estimates and input validation.

## Historical baseline validation (2026-11-15)

Validation environment: Linux, GCC 14.2, CMake 3.31.6 and OpenSSL 3.5.7.

- CMake configure: PASS.
- Full C++ build: PASS.
- CTest: 11/11 suites PASS for the then-current baseline.
- Python dashboard tests: 4/4 PASS.
- Airframe sizing Python tests: 2/2 PASS for the then-current sizing utility.
- `mission_demo` and `maritime_patrol_demo`: both completed their simulated return-to-base and landed states.
- OpenSCAD STL export: PASS; mesh checked as watertight (4,800 triangles).
- ML-KEM-768/AES-256-GCM test: see test output; provider absence is reported as skipped, not substituted.
- Physical hardware, HIL and aircraft flight tests: NOT RUN.

## SIL intelligence and sizing increment validation (2026-12-04)

- The three changed C++ test binaries (`decision_engine`, `health_intelligence`, and `sensor_diagnostics`) compiled and passed with the available Windows GNU C++20 compiler and `-Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror`.
- Windows/MSVC CMake configure and Release build: PASS with OpenSSL 3.5+ absent; the CMake build selects the fail-closed crypto-disabled implementation.
- CTest: 13/13 PASS; the `crypto` test verifies the disabled implementation rejects operations and clears output buffers. This is not a cryptography test.
- Dashboard Python tests: 7/7 PASS.
- Expanded airframe sizing Python tests: 5/5 PASS; sizing fixture JSON validation and example calculation PASS.
- Pylance diagnostics for `tools/airframe_sizing.py`: none.
- OpenSSL-backed ML-KEM/AES-GCM operations were not exercised because OpenSSL Crypto 3.5+ is not installed locally.
- No physical hardware, HIL, or aircraft flight behavior was tested.

## Offline SIL flight/navigation increment

- Windows/MSVC Release CMake build: PASS.
- CTest: 16/16 PASS, including the closed-loop virtual flight-control test, navigation EKF and in-memory telemetry codec.
- The flight-control check exercises wind-relative aerodynamic forces and moments through virtual PID/LQR allocation and the 6-DOF integrator. It does not validate real-vehicle gains or flight stability.
- The telemetry frame is a custom simulation-only 28-byte format; it is not MAVLink and does not perform serial, UDP or hardware I/O.
- OpenSSL 3.5+ was unavailable for this build; the passing crypto test confirms fail-closed behavior only, not cryptographic correctness.
- No HIL or physical aircraft behavior was tested.

## Final dashboard, testing and verification increment

- Windows/MSVC Release build: PASS.
- CTest: 17/17 PASS.
- Python: `python -m pytest -q` — 14 passed.
- Dashboard browser check: 34 edge-case rows, 15 fail-safe rows and 8 sensor-check rows rendered; simultaneous edge/fail-safe/sensor injections updated synthetic states and clear-all reset them.
- Aggregate 5 kHz SIL loop (decision engine + 34 edge cases + 15 fail-safe policies + 8 sensor checks): two probes measured mean 7.87/8.57 µs and p99 12.8/12.7 µs; observed maxima were 348.4/91.3 µs. One maximum exceeded 200 µs. The test gates mean and p99, not worst-case latency; this is not a hard real-time guarantee.
- Dashboard and C++ JSON snapshot remain offline and in-memory/localhost-only; no C++ engine connection, external CDN, physical I/O or HIL was used.

## What is still not implemented / not claimed

- No physical large-UAV airframe has been built. Included CAD/STL is an outer-envelope concept only; structural design, validated mass/inertia, aerodynamic coefficients, propulsion model, payload integration, endurance, flutter, stability and control engineering remain unimplemented.
- The new mission manager is a bounded software-in-the-loop demonstrator, not autonomous aircraft flight: no aircraft guidance/control laws, certified sense-and-avoid, terrain clearance, real-time vehicle state estimation or physical navigation interface.
- Operational combat functions are not implemented.
- No target tracking, weapon release, attack guidance, electronic attack/jamming, or combat maneuvering.
- No 34 raw sensor adapters: each edge-case policy currently consumes an upstream normalized risk score. Airframe-specific signal processing and threshold calibration remain partner work.
- No validated production INS/EKF or terrain-aided navigation.
- No actual sensor or radio hardware integration.
- No production secure communications protocol. The ML-KEM/AES code is a local loopback primitive demo; peer identity, signatures, replay defence, key lifecycle, secure storage and external review remain outstanding.
- No named MCU/SoC board port, HSM, secure boot, physical I/O, HIL, certification or flight approval.

Run `mission_demo` for the SAR sequence and `maritime_patrol_demo` for a Navy-facing maritime patrol sequence. Both are software-in-the-loop only. Open `cad/large_uav_utility_concept.scad` in OpenSCAD to inspect the 3D outer-envelope concept or export a new STL.

The calculator/test command is `py -3 tools/airframe_sizing.py --input config/airframe_sizing_example.json --output airframe_sizing_result.json` followed by `py -3 -m unittest discover -s tests/sil -p test_airframe_sizing.py -v`. The added mass properties treat components as point masses and omit intrinsic inertia; the aerodynamic, structural and energy outputs are explicitly idealized estimates. OpenSCAD is needed only to edit/export the CAD; the STL is already included.

For an IISc/IIT collaboration, start with `docs/NIIO_RESEARCH_DEMONSTRATOR_SCOPE.md`, `docs/UNIVERSITY_COLLABORATION_VALIDATION_PLAN.md` and `docs/LARGE_UAV_PLATFORM_PROFILE_TEMPLATE.md`.

## Added in the mission/airframe concept update

- `cad/large_uav_utility_concept.scad` and `.stl`: 8 m-class high-wing twin-boom utility UAV outer-envelope concept model. Presentation geometry only, not manufacturing or flight release data.
- `config/large_uav_concept_profile.json`: explicit concept geometry and required-but-unpopulated partner engineering data.
- `tools/airframe_sizing.py`: preliminary wing geometry/wing-loading/idealized stall estimate calculator; not a flight-envelope analysis.
- `src/mission/`: geofence-aware route validation, energy-reserve preflight, waypoint progression, mission-state logging, return-to-base and safe-hold simulation.
- `examples/mission_demo.cpp`: end-to-end search-and-rescue software-in-the-loop walkthrough.
- `tests/sil/test_mission_execution.cpp`: geofence, energy, waypoint, abort, comms-loss and safe-hold tests.

The package now demonstrates **simulated autonomous mission management** for maritime patrol, SAR, inspection, logistics and communications-relay concepts. It still does not command a physical aircraft or implement operational weapon/attack functions. The CAD is a concept model; a real airframe needs university-led structural, aerodynamic, propulsion, stability, controls and safety engineering.

### One-command Windows demo runner

After installing the build prerequisites, run from PowerShell. OpenSSL/vcpkg is optional:

```powershell
Set-ExecutionPolicy -Scope Process Bypass
.\tools\run_research_demos.ps1
```

This builds the project, runs CTest and both Python test groups, calculates the illustrative airframe sizing metrics, then launches the aerospace, SAR and maritime-patrol software demos.

### Cross-platform SIL dashboard preview

With the C++ build prerequisites installed, run:

```text
python tools/run_demo.py
```

The script configures/builds the CMake project, runs CTest and the Python unit tests, starts the localhost dashboard, and runs the existing software demos. The dashboard remains available for five minutes by default; use `--duration-seconds N` to change the preview length. Stop early with Ctrl+C. Its telemetry is generated by the Python dashboard process, not streamed from the C++ engine. Fault buttons change only display indicators; there is no fault injection into the mission executor, sensor fusion, actuators, or radio. This preview does not demonstrate autonomous recovery, HIL, or flight behavior.

## Independent sensor-integrity register

Eight generic sensor-input check groups are documented in `docs/SENSOR_CHECK_REGISTER.md` and exercised by `test_independent_sensor_monitor`. The checks reject malformed, stale, unauthenticated, out-of-range, future-dated, replayed, or misconfigured samples. They remain software-only validation and do not constitute eight calibrated sensor detectors.

## Safety verification increment 01

A software-only independent sensor-input monitor and deterministic fault-injection test are included under `src/safety_independent/` and `tests/sil/test_independent_sensor_monitor.cpp`. See `docs/verification/TRACEABILITY_AND_FAULT_INJECTION.md` and `docs/verification/INCREMENT_01_CHANGELOG.md` for scope and reproducible build evidence. This addition is not a certified aircraft safety system and has no physical flight-control outputs.
