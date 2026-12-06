# Large UAV Concept Airframe and Autonomous Mission Demonstrator

## What has been added

This package now includes a **parametric 3D concept model** for an 8 m-class high-wing, twin-boom utility UAV, a preliminary geometry calculator, and a software-in-the-loop mission state machine. It supports demonstration scenarios for:

- Maritime patrol route simulation
- Search-and-rescue waypoint/observation simulation
- Infrastructure inspection
- Logistics transfer
- Communications relay

The CAD source is `cad/large_uav_utility_concept.scad`; the exported mesh is `cad/large_uav_utility_concept.stl`. `config/large_uav_concept_profile.json` records the concept geometry and explicitly marks unvalidated engineering inputs. `tools/airframe_sizing.py` computes planform area, aspect ratio, wing loading, and an idealized stall-speed estimate from editable assumptions.

## Mission autonomy demonstration

The C++ `MissionExecutor` and `RoutePlanner` implement a bounded software-in-the-loop state machine. It validates a polygon geofence, checks route segments, estimates route energy against a configured reserve, gates start on health inputs, advances simulated waypoints, and records return-to-base / landed / safe-hold outcomes.

Safe responses demonstrated:

- Lost authenticated command link: return-to-base state on the prevalidated route
- Low energy reserve: return-to-base state
- Invalid navigation, sensor, obstacle-clearance or structural/power health: safe hold for human review
- Operator abort request: return-to-base state
- Outside-geofence waypoint or insufficient energy: reject mission during preflight

These are software mission-state outcomes, not aircraft control outputs. The code has no actuator command, motor mixing, flight-control, payload release, weapon, target engagement, or physical hardware interface.

## What the 3D model does and does not mean

The OpenSCAD file is a visual outer-envelope concept to support a systems-engineering conversation. It is **not** a structurally sized or aerodynamically validated airframe, and the STL is not manufacturing-ready. Before a physical prototype, the university/industry team must establish mass properties, structural load paths, materials, fatigue, flutter, aeroelasticity, aerodynamic coefficients, propulsion, power/thermal design, controls, marine corrosion/icing, landing loads, redundancy, recovery concept and a safety case.

The sizing script is a preliminary arithmetic aid. Its idealized stall-speed result is not an approved flight-envelope value. No MTOW, payload, range, endurance or operating ceiling is asserted by this package.

## Defence relevance without offensive autonomy

A Navy-facing research discussion can include maritime domain awareness support, long-endurance patrol simulation, ship/shore logistics, SAR, communications relay, degraded-link behaviour, sensor-health assurance and fault-tolerant mission management. It can be framed as an uncrewed aviation technology demonstrator with defence and civil applications. It does not implement autonomous attack, target engagement, weapon release, fire-control or electronic attack.

## Build and run

From the project root:

```powershell
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build --config Release --parallel 2
ctest --test-dir build -C Release --output-on-failure
.\build\Release\mission_demo.exe
```

On a single-configuration generator, the demo may be at `build/mission_demo` or `build/mission_demo.exe`.

Airframe calculator:

```powershell
py -3 tools/airframe_sizing.py --input config/airframe_sizing_example.json --output airframe_sizing_result.json
py -3 -m unittest -v tests/sil/test_airframe_sizing.py
```

Open the CAD source in OpenSCAD to inspect or export an STL. Do not use it as manufacturing or flight release data.
