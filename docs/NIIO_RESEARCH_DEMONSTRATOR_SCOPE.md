# NIIO / TDAC Research Demonstrator — Scope and Evidence

## Proposed programme statement

**Indigenous Large-UAV Aerospace Software and Safety Research Platform** — a modular research stack for large unmanned-aircraft engineering, simulation, avionics health monitoring, communication resilience, passive sensor-quality evaluation, and software fail-safe validation.

This is a proposal for joint maturation with a qualified academic and aerospace engineering partner. The software archive is not an operational Navy aircraft system, a certified flight computer, or a finished large-UAV airframe.

## Navy-relevant research areas

| Research area | Potential naval research context | Current software evidence | Partner work still required |
|---|---|---|---|
| Large-UAV system engineering | Maritime UAS concept and subsystem integration | Parametric 8 m-class concept CAD/STL and geometry calculator | Physical airframe, loads, propulsion, mass properties, payload and endurance substantiation |
| 6-DOF simulation | Aircraft dynamics research and simulation | Rigid-body equations with quaternion attitude and inertia tensor | Validated aerodynamics, propulsion, actuator dynamics, environmental model and correlation data |
| Avionics health | Maintainability and equipment health research | Baseline sensor, power, timing and feedback monitors | Sensor-specific adapters, calibrated thresholds, fault injection bench and fleet data |
| Navigation resilience | GNSS-degraded navigation research | Inertial dead-reckoning baseline with uncertainty growth | Validated sensor models, independent truth data, drift characterization and approved safety case |
| Communication resilience | Maritime link availability and telemetry health | SNR/loss/latency/authentication scoring | Actual radio integration, antenna/link budget, spectrum approvals and lab measurements |
| Passive sensor quality | Observation integrity research | Confidence/quality-weighted passive fusion | Actual sensor pipeline, calibration, environmental testing and false-alarm analysis |
| Fault/edge-case framework | Software safety and resilience testing | 34 rule descriptors and tested severity/action classification | Upstream sensor-specific detection, airframe-specific thresholds and independent verification |
| Mission management | Maritime patrol, SAR, logistics and communications relay research | Geofence/route and energy preflight; waypoint, on-station, RTL, landed and safe-hold SIL state machine | Aircraft guidance/control laws, real navigation, sense-and-avoid, wind/terrain/loiter models, physical integration and safety validation |
| Fail-safe framework | Software safe-state demonstrations | 15 policies plus latched software supervisor | Safety architecture, independent channels, verified hardware watchdog, HIL and authority approval |
| Secure telemetry | Secure data handling research | Local ML-KEM-768 loopback + AES-256-GCM demonstration | Peer protocol, identity/signatures, replay protection, key lifecycle, secure storage and crypto review |

## Recommended demonstrator stages

1. **Stage A — Desktop SIL:** reproducible simulator, 34 edge-case test campaign, 15 fail-safe policy tests, SAR and maritime-patrol mission demonstrations, concept CAD review and traceable test logs.
2. **Stage B — University lab bench:** selected sensors and compute board on an isolated bench; no airframe actuators or flight connection. Measure latency, dropped samples, fault detection and safe-state latching.
3. **Stage C — HIL on an approved rig:** partner-defined interfaces, physical interlocks, independent emergency stop, calibrated instruments and approved test procedure. This stage is not included in the present ZIP.
4. **Stage D — Airframe integration review:** only after airframe data, hazard analysis, independent safety review, authority approvals, and partner acceptance. This package does not authorize flight testing.

## How to describe autonomy honestly

The archive now demonstrates a bounded software-in-the-loop mission manager end-to-end: route/geofence/energy preflight, simulated waypoint progression, observation events, return-to-base, landed state and safe-hold gates. It does not demonstrate autonomous control of a physical aircraft, validated flight guidance, certified sense-and-avoid or operational combat functions. The CAD is a concept outer-envelope model, not a physically validated airframe. Label those later capabilities as **proposed research**, not implemented software.

## Claim discipline for the meeting

Use: “34 edge-case policies and 15 fail-safe policies are implemented and software-tested in this research baseline.”

Do not use: “34 fully autonomous recovery algorithms”, “military-grade”, “fighter-jet equivalent”, “combat-ready”, “certified”, or “flight proven”. Those statements are not supported by the archive or the tests performed.
