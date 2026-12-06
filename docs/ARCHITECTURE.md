# Autonomous Aerospace Research Platform — Architecture

## Research modules

1. **6-DOF rigid-body simulator:** body forces/moments, quaternion attitude, inertia tensor, NED gravity and bounded integration. Optional wind-relative aerodynamic force and configured sideslip/angle-of-attack moments feed the virtual dynamics; coefficients are research inputs.
2. **Virtual flight control:** configurable Euler-angle PID and 3x6 LQR feedback with bounded output and virtual elevon/rudder allocation. This is mathematical SIL logic only; no physical control surfaces are driven.
3. **Research health-state decision engine:** classifies nominal, degraded, safe-hold and abort-review conditions from health inputs, uncertainty and caller-reported runtime pressure. A bounded trace records structured decision outcomes; no flight command is generated.
4. **Health intelligence:** deterministic propulsion, power, battery, structural-strain and component-service indicators. Configured thresholds are research values, and service margin is not an RUL prediction.
5. **Communication resilience:** SNR, packet loss, latency and authentication health scoring; no RF transmission or jamming.
6. **Navigation EKF:** fixed-size six-state position/velocity estimate with inertial prediction and GNSS, barometric altitude and terrain-elevation measurement updates. It is a linear research estimator, not a validated aircraft INS.
7. **Sensor diagnostics:** bounded robust aggregation, confidence estimation, pairwise agreement and outlier reporting for scalar observations. It is separate from the navigation solution and does not provide aircraft guidance.
8. **Edge-case framework:** 34 per-ID descriptors, thresholds, sample-age/authentication gates, result severities and response tokens. Individual source adapters are registered in `src/edge_handlers/`.
9. **Fail-safe framework:** 15 policy descriptors and source adapters, plus a state-latching software supervisor requiring maintenance authorization and fault clearance before reset.
10. **Secure telemetry primitive:** OpenSSL 3.5 ML-KEM-768 KEM, HKDF-SHA256 and AES-256-GCM local loopback demo when provider support is available. The crypto API fails closed when unavailable; it is not a deployed peer protocol.
11. **Mission management demonstrator:** local ENU polygon geofence/route validation with altitude bounds and virtual diversion waypoints, energy-reserve preflight, waypoint progression, observation events, return-to-base/landed states, and safe-hold conditions. It generates no aircraft guidance or actuator commands.
12. **In-memory telemetry codec:** fixed 28-byte simulation-only frame serialization with sequence, timestamp, float fields and CRC32. It is not MAVLink and has no serial, UDP or hardware I/O.
13. **Large-UAV concept CAD:** an 8 m-class high-wing twin-boom outer-envelope concept in OpenSCAD and STL, plus a parameter-driven geometry calculator. It is not structural or aerodynamic release data.
14. **Dashboard:** offline-capable local synthetic 50 Hz telemetry over Python standard-library HTTP/WebSocket, with flight, sensor, system, communication/PQC, 34-edge, and 15-policy panels. Virtual faults can be injected singly or concurrently into the Python simulation state only; no C++ engine or hardware is connected. The C++ `TelemetryStreamer` also provides validated in-memory JSON serialization for a full SIL snapshot and performs no I/O.
15. **Preliminary airframe sizing:** optional point-mass CG/inertia, payload fit, assumed parabolic drag polar, idealized static load, and constant-cruise energy/range estimates. These omit intrinsic component inertia and validated aerodynamic, structural, propulsion and environmental models.

## Mission-management demonstration

`Mission::RoutePlanner` validates a local-coordinate polygon geofence, sampled route segments, altitude limits and a simple energy/reserve model. `Mission::MissionExecutor` advances simulated waypoints, evaluates 3D boundary proximity and can generate a virtual inward diversion waypoint; it also records observation, return-to-base, landed and safe-hold states. Route segment validation samples at 25 m intervals and can miss narrower features. These are bounded SIL behaviours, not a validated autopilot, flight guidance law, obstacle-avoidance function or physical fail-safe. The SAR and maritime patrol examples contain illustrative, non-aircraft energy inputs.

## Software safety boundary

The edge-case and fail-safe layers can reject observations, classify severity, mark software health degraded, latch a software safe state, stop the simulation or request human review. They do not control aircraft actuators, payloads, engines, radios or flight paths. They do not implement autonomous targeting, weapon release, attack guidance, electronic attack/jamming or lethal engagement.

## Hardware abstraction

`Platform::HardwareAdapter` is the interface. `HostHardwareAdapter` supplies deterministic simulated telemetry. The BSP is inert and no MMIO is accessed. A real board port requires a selected processor/SoC, approved interfaces, board documentation, a controlled linker/memory map, electrical integration and bench/HIL validation.

## Coordinate conventions

- Position and velocity output frame: local NED (x north, y east, z down).
- Body axes: x forward, y right, z down.
- Quaternion: body-to-NED, scalar-first `(w,x,y,z)`.
- Angular rates and moments: body frame.
- Forces: body frame; gravity is NED `(0,0,+9.80665) m/s²`.
- Integration: fixed-step explicit Euler for angular states and trapezoidal position update. This is a research baseline, not a high-fidelity correlated solver.

## Large-UAV profile

`cad/large_uav_utility_concept.scad` and `.stl` describe only a presentation outer-envelope concept; `config/large_uav_concept_profile.json` labels its 8 m-class geometry as unvalidated. `config/large_uav_profile.template.json` remains the controlled engineering-data template. Do not use the generic simulator fixture (25 kg default mass) as a platform specification. A qualified partner must supply and validate mass properties, loads, structure, aerodynamics, propulsion, sensors, communications and safety data. The sizing utility computes only preliminary planform indicators.

## Security boundaries

- ML-KEM-768 is used for local demo key encapsulation. HKDF-SHA256 derives a 256-bit session key; AES-256-GCM protects demo payloads.
- The sample runs a local loopback encapsulate/decapsulate test.
- Production use still requires peer identity, signatures/certificates, replay protection, key rotation, secure storage, protocol review and independent cryptographic validation.
- `HardwareEnclave` is a host simulation; no actual HSM or secure boot is claimed.

## In-memory frame contract

The simulation telemetry codec encodes and decodes a fixed 28-byte little-endian frame in memory. The frame contains a two-byte magic value, version/flags, sequence, millisecond timestamp, three float32 values and CRC32. It is intended for deterministic framing tests only and is not an externally compatible transport protocol.

## Validation status

See `docs/TEST_RESULTS.md` for the latest Windows/MSVC Release build, 17/17 CTest result, Python pytest result, and measured aggregate-loop timing. Windows/MSVC software validation has been performed; no physical board, HIL, aircraft flight test, certification or authority acceptance has been performed.
