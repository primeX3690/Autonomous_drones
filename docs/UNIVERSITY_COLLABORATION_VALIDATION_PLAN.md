# University Collaboration and Validation Plan

## Objective

Convert the current software research baseline into an airframe-specific, evidence-backed aerospace engineering demonstrator with an IISc/IIT or other qualified partner. The scope is software safety, simulation fidelity, avionics diagnostics, passive sensing, resilient telemetry, and lab validation.

## Work packages

### WP1 — Requirements and configuration control
- Freeze the demonstrator use cases and intended operating domain.
- Establish interface-control documents, units, coordinate frames, time bases, data provenance and versioning.
- Populate `config/large_uav_profile.template.json` only from controlled partner documents.
- Define measurable acceptance criteria before changing thresholds.

**Deliverables:** system requirements baseline, interface-control document, airframe profile, traceability matrix.

### WP2 — Simulation model correlation
- Obtain approved airframe geometry, mass properties, inertias and propulsion data.
- Add partner-reviewed aerodynamic and propulsion models.
- Compare simulated outputs with independent analytical, wind-tunnel, test-cell or approved flight-test data.
- Document model uncertainty and the envelope where results are valid.

**Deliverables:** model report, correlation dataset, uncertainty budget, reproducible simulation tests.

### WP3 — Sensor and avionics validation
- Define sensor interfaces, sample rates, time synchronization and calibration references.
- Implement signal-specific diagnostics upstream of the 34-scenario risk-score evaluator.
- Validate missed-detection and false-alarm rates using labelled fault-injection datasets.
- Keep all output connections disconnected from physical flight controls during this phase.

**Deliverables:** sensor adapter specifications, fault-injection dataset, diagnostic performance report.

### WP4 — Fail-safe and software assurance
- Review each of the 15 fail-safe policies against a partner-owned hazard analysis.
- Establish independent safety monitoring and reset authorization requirements.
- Add unit, integration, property-based, boundary, stress and fault-injection tests.
- Perform code review, static analysis, dependency review and reproducible-build checks.

**Deliverables:** safety requirements traceability, hazard log, verification report, software bill of materials.

### WP5 — Secure telemetry research
- Define peer identity and authentication before exchanging session keys.
- Add replay protection, sequence handling, key rotation, certificate/signature policy and authenticated metadata.
- Conduct independent cryptographic implementation review.
- Keep the current local ML-KEM loopback demo clearly separated from any operational radio network.

**Deliverables:** protocol specification, threat model, cryptographic review and interoperability tests.

### WP6 — SIL and HIL campaign
- SIL: run all 34 edge-case tests and 15 fail-safe tests in continuous integration.
- Bench: test selected sensors and compute hardware with current-limited isolated supplies.
- HIL: define a partner-owned rig, physical separation, emergency stop and independent oversight.
- Never use this archive as flight software or connect the demo output to flight actuators.

**Deliverables:** SIL logs, bench report, HIL plan/results, defect register and sign-off records.

## Suggested partner roles

| Partner function | Contribution |
|---|---|
| Aerospace dynamics group | Aerodynamic/propulsion model, mass-property validation, simulation correlation |
| Avionics/embedded group | Sensor interfaces, timing analysis, compute-board evaluation, HIL architecture |
| Controls/safety group | Hazard analysis, independent safety monitor, system safety and verification strategy |
| Cybersecurity/cryptography group | Secure protocol, key management, implementation audit and threat model |
| UAV laboratory / industry partner | Airframe data, bench facilities, test instrumentation and airworthiness guidance |

## Entry criteria before any HIL work

- Specific hardware/board selected and its reference documentation controlled.
- Interface-control documents and signal units approved.
- Risk assessment and test hazard analysis signed by the responsible lab.
- Physical output interfaces isolated and independent emergency stop verified.
- Test range and power/propulsion sources controlled by the test authority.
- Named test director, safety observer and rollback procedure.

## Evidence package to bring to a first technical meeting

1. Source ZIP and commit/version identifier.
2. Build transcript and complete automated test output.
3. Edge-case and fail-safe registers.
4. Platform parameter template showing what data is still required.
5. This collaboration plan and a short list of questions for the lab.

The first meeting should seek technical mentorship, data/interface review and a scoped lab collaboration—not immediate aircraft deployment or a claim of military certification.
