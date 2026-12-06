# Large-UAV Airframe Integration Template

## Why this file exists

The package includes a parametric 8 m-class outer-envelope concept model (`cad/large_uav_utility_concept.scad` and `.stl`) to support discussion. It is not a specified or validated aircraft design. Verified mass properties, aerodynamic database, propulsion map, structural model, payload definition and flight envelope are not included. The `config/large_uav_profile.template.json` file remains intentionally unpopulated so a university/airframe partner can supply controlled engineering data.

## Required partner data

| Data group | Required information | Validation evidence |
|---|---|---|
| Mass properties | Empty/gross/payload mass, centre of gravity, full inertia tensor | Weighing and mass-properties report |
| Geometry | Reference area/span/chord, control-surface geometry | Controlled CAD and configuration drawing |
| Aerodynamics | Lift/drag/moment coefficients across approved envelope | Wind-tunnel or flight-test report; uncertainty bounds |
| Propulsion | Motor/engine map, power/fuel limits, response dynamics | Test-cell data and independent review |
| Structure | Load limits, strain-gauge locations, fatigue assumptions | Structural substantiation report |
| Actuation | Feedback units, update rates, fault flags, interface definition | Bench verification; no direct control integration in this package |
| Energy | Battery/fuel model, reserve model, thermal constraints | Cell/engine test data and energy budget |
| Sensors | Model, calibration, update rate, noise/bias model, time source | Calibration certificates and interface-control documents |
| Communications | Radio/antenna model, link budget, environmental assumptions | Approved link-budget and lab measurements |
| Safety | Hazard analysis, safe-state definition, independence and reset rules | Independent safety assessment |

## Integration rule

Do not infer platform values from the simulator's generic default `mass_kg = 25.0`. That value is only a software test fixture so the existing unit tests are deterministic. It is not an assertion about the user's airframe or a large UAV configuration.

Do not enable any physical output because a JSON profile parses. A profile is research metadata until its values, provenance, units, coordinate frames, limits, and validation reports have been checked and approved by the responsible engineering authority.
