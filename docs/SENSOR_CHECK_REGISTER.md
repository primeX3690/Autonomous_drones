# Independent Sensor Integrity Register — 8 Separate Checks

## Scope

`SafetyIndependent::IndependentSensorMonitor` performs exactly eight independent, software-in-the-loop checks before accepting a sample. `MonitorResult::checks` exposes a pass/fail entry for each `SensorCheck`, and `failed_check` identifies the first rejected condition in register order.

| ID | Test ID | Check | Enforced condition | Reject condition |
|---:|---|---|---|---|
| SC-01 | SC-01 | NaN / Infinity rejection | Sensor value is finite | NaN or infinity |
| SC-02 | SC-02 | Range validation | Sample is marked valid; configured bounds are finite/ordered; value is within bounds | Invalid sample/configuration or out-of-range value |
| SC-03 | SC-03 | Stale-data rejection | Sample age does not exceed `maximum_age_ms` | Sample is too old |
| SC-04 | SC-04 | Future-timestamp rejection | Sample timestamp is not later than `now_ms` | Future timestamp |
| SC-05 | SC-05 | Duplicate-sequence detection | Sequence is strictly greater than the last accepted sequence | Duplicate or decreasing sequence |
| SC-06 | SC-06 | Timestamp-rollback detection | Timestamp is strictly greater than the last accepted timestamp | Duplicate or earlier timestamp |
| SC-07 | SC-07 | Authentication requirement | Authentication is present when required by policy | Required authentication missing |
| SC-08 | SC-08 | Sensor-source identity validation | Source ID is non-zero and matches configured `expected_source_id` when set | Zero or unexpected source ID |

Range configuration integrity is included in SC-02 rather than counted as an additional independent check. `expected_source_id == 0` permits any non-zero source; set it to bind a monitor input to a particular simulated source.

## Additional behavior

- Every call reports all eight check statuses, even when multiple checks fail. The first failing check in the table order supplies the rejection reason.
- A rejected sample does not advance per-source sequence or timestamp state.
- `reset_source()` explicitly clears one source's history; callers must only use it during controlled test/reinitialization.
- The monitor returns a diagnostic verdict and hold recommendation only. It has no actuator, flight-control, payload-release, targeting, or weapon interface.
- The monitor is independent of the 34 edge-case policy evaluator and 15-policy supervisor, but all three remain software-only.

## Verification

`tests/sil/test_independent_sensor_monitor.cpp` injects a distinct failure for all eight checks, confirms check-status reporting, verifies a decreasing sequence is rejected, and tests invalid range configuration plus state preservation after rejection. This does not prove physical sensor accuracy, aircraft safety, HIL performance, or certification.
