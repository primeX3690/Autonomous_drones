# Edge-case register — 34 software diagnostic scenarios

## Implementation status

All 34 IDs (1–34) have distinct descriptors, signal descriptions, advisory/warning/critical score thresholds, sample-age limits, optional authentication requirements, severity classification, and a software response token in `src/research/edge_case_monitor.cpp`. The 34-entry `EdgeHandlers` registry binds each ID to its individual adapter and domain metadata. Automated tests exercise every ID at nominal and critical levels, and the policy suite covers advisory, warning, invalid, stale, and unauthenticated conditions where applicable.

**Important limit:** the evaluator consumes a normalized 0–100 risk score from an upstream signal-specific monitor. It is not a raw sensor driver and it does not itself derive the score from aircraft-specific physical measurements. The score thresholds are software test-policy values, not calibrated flight limits. A partner lab must implement and validate sensor-specific preprocessing and threshold calibration for its airframe.

## Response semantics

- `RejectObservation`: mark the current input invalid for the research pipeline.
- `MarkSubsystemDegraded`: publish a degraded-health state.
- `SuppressInvalidSensorData`: prevent invalid observations from being treated as valid input.
- `InhibitSimulatedOutput`: inhibit the software demonstration output only; no hardware output exists.
- `RecommendSafeHold`: request the software safety supervisor to hold the research state.
- `InterlockPayloadInterface`: set a software interlock status; no payload release or jettison API exists.
- `RequireHumanReview`: flag the event for an authorized operator/engineering review.
- `RateLimitSimulatedIngress`: response token for a future bounded software gateway; no network rate limiter or radio control is connected by this evaluator.
- `DisableSecureTelemetry`: response token; no radio link is controlled by this evaluator.
- `ObserveOnly`: retain the event as passive diagnostic data.

No entry controls weapons, performs targeting, guides an attack, triggers an electronic attack, or sends flight-control commands.

## Batch interaction and event log

`EdgeCaseRuntime` evaluates caller-provided scenario activations deterministically. It combines risk as the maximum valid input score plus five points for each additional distinct active edge case, capped at 100. Multiple distinct advisory/warning cases escalate the aggregate severity by one level; escalation to critical recommends software safe hold. The strongest registered response determines the recovery recommendation. Per-case results, domain, and monotonically increasing event sequence are retained in a bounded 256-event log. This is diagnostic/simulation state only; it does not run physical recovery actions.

## Scenario matrix

| ID | Test ID | Scenario | Signal consumed | Critical response token |
|---:|---|---|---|---|
| 1 | EC-01 | Communication blackout | Link availability / heartbeat | RecommendSafeHold |
| 2 | EC-02 | GNSS integrity anomaly | Navigation integrity residual | RejectObservation |
| 3 | EC-03 | RF interference / low SNR | Link quality degradation score | MarkSubsystemDegraded |
| 4 | EC-04 | Optical link misalignment | Optical link quality residual | SuppressInvalidSensorData |
| 5 | EC-05 | Primary inertial sensor unavailable | IMU availability and self-test | RecommendSafeHold |
| 6 | EC-06 | Sensor timestamp discontinuity | Timestamp monotonicity residual | RejectObservation |
| 7 | EC-07 | Cabin pressure anomaly | Pressure-system health residual | RequireHumanReview |
| 8 | EC-08 | Excessive acceleration measurement | Acceleration envelope residual | RequireHumanReview |
| 9 | EC-09 | Thermal sensor excursion | Thermal sensor health residual | RecommendSafeHold |
| 10 | EC-10 | Barometric altitude disagreement | Barometric cross-check residual | RejectObservation |
| 11 | EC-11 | Auxiliary bus undervoltage | Power-bus health residual | RecommendSafeHold |
| 12 | EC-12 | Optical attenuation / fog | Optical channel attenuation score | SuppressInvalidSensorData |
| 13 | EC-13 | Actuator feedback stutter | Command/feedback consistency residual | InhibitSimulatedOutput |
| 14 | EC-14 | Fuel-flow sensor anomaly | Fuel-flow sensor plausibility residual | RequireHumanReview |
| 15 | EC-15 | Payload latch / safety anomaly | Payload-interface interlock health | InterlockPayloadInterface |
| 16 | EC-16 | Airframe strain / trim sensor anomaly | Strain-sensor plausibility residual | RequireHumanReview |
| 17 | EC-17 | Propulsion vibration / stall indicator | Propulsion vibration health residual | RecommendSafeHold |
| 18 | EC-18 | External radar warning input | External warning input confidence | RequireHumanReview |
| 19 | EC-19 | RF environment anomaly | Passive RF environment measurement | ObserveOnly |
| 20 | EC-20 | Passive optical observation loss | Optical observation confidence | MarkSubsystemDegraded |
| 21 | EC-21 | Surface icing sensor indication | Icing sensor confidence | RequireHumanReview |
| 22 | EC-22 | Identification transponder health | Transponder telemetry health | MarkSubsystemDegraded |
| 23 | EC-23 | Engine inlet pressure transient | Inlet pressure plausibility residual | RequireHumanReview |
| 24 | EC-24 | Electrical transient / lightning indication | Electrical transient health score | RecommendSafeHold |
| 25 | EC-25 | Control-surface position disagreement | Surface position feedback disagreement | InhibitSimulatedOutput |
| 26 | EC-26 | Wind-gust measurement excursion | Wind measurement envelope residual | RequireHumanReview |
| 27 | EC-27 | Gyroscope drift estimate | Gyro bias / drift confidence score | MarkSubsystemDegraded |
| 28 | EC-28 | Telemetry packet flood | Ingress rate / queue pressure score | RateLimitSimulatedIngress |
| 29 | EC-29 | Optical irradiance saturation | Optical sensor saturation score | SuppressInvalidSensorData |
| 30 | EC-30 | Hydraulic pressure sensor anomaly | Hydraulic sensor plausibility residual | InhibitSimulatedOutput |
| 31 | EC-31 | Relative separation safety threshold | Relative-separation risk score | RequireHumanReview |
| 32 | EC-32 | Runway surface anomaly | Runway inspection confidence score | RequireHumanReview |
| 33 | EC-33 | Energy reserve depleted | Energy reserve risk score | RecommendSafeHold |
| 34 | EC-34 | Cryptographic operation latency | Cryptographic service latency score | DisableSecureTelemetry |

## Test evidence

`tests/sil/test_edge_cases.cpp` verifies the descriptor sequence, ordered thresholds, every severity boundary, invalid numeric values, stale samples, authentication requirements, and unknown IDs. `test_edge_handler_adapters.cpp` additionally verifies all 34 registry bindings, domains, individual critical responses, cross-case escalation, and bounded event logging. Passing these tests verifies software policy behavior only; it does not validate aircraft-specific detection accuracy.

| Sequence test ID | Injected entity IDs | Expected verification |
|---|---|---|
| INT-01 | EC-03 + EC-20 | Two simultaneous warning-level cases escalate to aggregate critical and software safe-hold recommendation |
| LOG-01 | Repeated nominal EC-01 evaluations | Event log remains bounded to 256 entries with chronological sequence IDs |
