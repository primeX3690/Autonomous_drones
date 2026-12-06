#!/usr/bin/env python3
"""Preliminary, non-flight sizing arithmetic for a generic fixed-wing UAV concept.

This script calculates geometry-derived indicators only. It does not size or
certify a real aircraft, propulsion system, structure, controls or flight envelope.
"""
import argparse
import json
import math
from pathlib import Path


def _finite_number(value, name, minimum=None, maximum=None):
    try:
        number = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError("%s must be a finite number" % name) from error
    if not math.isfinite(number):
        raise ValueError("%s must be finite" % name)
    if minimum is not None and number < minimum:
        raise ValueError("%s must be at least %s" % (name, minimum))
    if maximum is not None and number > maximum:
        raise ValueError("%s must be at most %s" % (name, maximum))
    return number


def _mass_properties(data, concept_mass):
    components = data.get("mass_components")
    if components is None:
        return {"status": "NOT_PROVIDED"}
    if not isinstance(components, list) or not components:
        raise ValueError("mass_components must be a non-empty list")

    parsed = []
    total_mass = 0.0
    weighted_position = [0.0, 0.0, 0.0]
    for index, component in enumerate(components):
        if not isinstance(component, dict):
            raise ValueError("mass_components[%d] must be an object" % index)
        name = str(component.get("name", "component-%d" % index))
        mass = _finite_number(component.get("mass_kg"), name + ".mass_kg", 0.0)
        if mass == 0.0:
            raise ValueError(name + ".mass_kg must be greater than zero")
        position = component.get("position_body_m")
        if not isinstance(position, list) or len(position) != 3:
            raise ValueError(name + ".position_body_m must contain x, y, z")
        coordinates = [
            _finite_number(value, name + ".position_body_m[%d]" % axis)
            for axis, value in enumerate(position)
        ]
        parsed.append((mass, coordinates))
        total_mass += mass
        for axis in range(3):
            weighted_position[axis] += mass * coordinates[axis]

    if not math.isclose(total_mass, concept_mass, rel_tol=1e-3, abs_tol=1e-3):
        raise ValueError("mass_components total must match concept_mass_kg")
    center = [coordinate / total_mass for coordinate in weighted_position]
    ixx = iyy = izz = ixz = 0.0
    for mass, position in parsed:
        x, y, z = (position[axis] - center[axis] for axis in range(3))
        ixx += mass * (y * y + z * z)
        iyy += mass * (x * x + z * z)
        izz += mass * (x * x + y * y)
        ixz -= mass * x * z
    return {
        "status": "POINT_MASS_ESTIMATE_NOT_VALIDATED",
        "total_mass_kg": round(total_mass, 4),
        "center_of_gravity_body_m": [round(value, 6) for value in center],
        "inertia_tensor_body_kg_m2": {
            "ixx": round(ixx, 6),
            "iyy": round(iyy, 6),
            "izz": round(izz, 6),
            "ixz": round(ixz, 6),
        },
        "assumption": "Components are point masses; component intrinsic inertia is excluded",
    }


def _payload_integration(data):
    bay = data.get("payload_bay")
    payload = data.get("payload")
    if bay is None and payload is None:
        return {"status": "NOT_PROVIDED"}
    if not isinstance(bay, dict) or not isinstance(payload, dict):
        raise ValueError("payload_bay and payload must both be objects")
    axes = ("length_m", "width_m", "height_m")
    bay_dimensions = {
        axis: _finite_number(bay.get(axis), "payload_bay." + axis, 0.0)
        for axis in axes
    }
    payload_dimensions = {
        axis: _finite_number(payload.get(axis), "payload." + axis, 0.0)
        for axis in axes
    }
    if any(value == 0.0 for value in bay_dimensions.values()):
        raise ValueError("Payload bay dimensions must be greater than zero")
    if any(value == 0.0 for value in payload_dimensions.values()):
        raise ValueError("Payload dimensions must be greater than zero")
    fit_by_axis = {
        axis: payload_dimensions[axis] <= bay_dimensions[axis]
        for axis in axes
    }
    mass_limit = bay.get("mass_limit_kg")
    payload_mass = payload.get("mass_kg")
    if mass_limit is not None or payload_mass is not None:
        if mass_limit is None or payload_mass is None:
            raise ValueError("Payload mass and bay mass limit must be supplied together")
        mass_limit = _finite_number(mass_limit, "payload_bay.mass_limit_kg", 0.0)
        payload_mass = _finite_number(payload_mass, "payload.mass_kg", 0.0)
        if mass_limit == 0.0:
            raise ValueError("payload_bay.mass_limit_kg must be greater than zero")
        fit_by_axis["mass"] = payload_mass <= mass_limit
    return {
        "status": "ILLUSTRATIVE_GEOMETRIC_CHECK",
        "fits": all(fit_by_axis.values()),
        "checks": fit_by_axis,
        "bay_volume_m3": round(math.prod(bay_dimensions.values()), 6),
        "payload_volume_m3": round(math.prod(payload_dimensions.values()), 6),
    }


def _aerodynamic_metrics(data, aspect_ratio):
    model = data.get("aerodynamic_model")
    if model is None:
        return {"status": "NOT_PROVIDED"}
    if not isinstance(model, dict):
        raise ValueError("aerodynamic_model must be an object")
    cd0 = _finite_number(model.get("zero_lift_drag_coefficient"), "zero_lift_drag_coefficient", 0.0)
    efficiency = _finite_number(model.get("oswald_efficiency"), "oswald_efficiency", 0.0, 1.0)
    lift_coefficient = _finite_number(model.get("cruise_lift_coefficient"), "cruise_lift_coefficient", 0.0)
    if cd0 == 0.0 or efficiency == 0.0:
        raise ValueError("Drag coefficient and Oswald efficiency must be greater than zero")
    induced_drag = lift_coefficient ** 2 / (math.pi * efficiency * aspect_ratio)
    total_drag = cd0 + induced_drag
    return {
        "status": "ASSUMED_PARABOLIC_POLAR_NOT_VALIDATED",
        "zero_lift_drag_coefficient": cd0,
        "induced_drag_coefficient": round(induced_drag, 6),
        "total_drag_coefficient": round(total_drag, 6),
        "cruise_lift_coefficient": lift_coefficient,
        "lift_to_drag_ratio": round(lift_coefficient / total_drag, 4) if total_drag > 0.0 else None,
        "assumption": "CD = CD0 + CL^2 / (pi * Oswald_efficiency * aspect_ratio)",
    }


def _structural_loads(data, mass, span):
    model = data.get("structural_model")
    if model is None:
        return {"status": "NOT_PROVIDED"}
    if not isinstance(model, dict):
        raise ValueError("structural_model must be an object")
    limit_factor = _finite_number(model.get("limit_load_factor"), "limit_load_factor", 0.0)
    ultimate_factor = _finite_number(model.get("ultimate_factor", 1.5), "ultimate_factor", 1.0)
    if limit_factor == 0.0:
        raise ValueError("limit_load_factor must be greater than zero")
    weight_n = mass * 9.80665
    limit_load_n = weight_n * limit_factor
    return {
        "status": "IDEALIZED_STATIC_LOAD_ESTIMATE_NOT_STRUCTURAL_SUBSTANTIATION",
        "limit_load_factor": limit_factor,
        "ultimate_factor": ultimate_factor,
        "limit_load_n": round(limit_load_n, 3),
        "ultimate_load_n": round(limit_load_n * ultimate_factor, 3),
        "uniform_lift_wing_root_bending_moment_nm": round(limit_load_n * span / 8.0, 3),
        "assumption": "Symmetric load with uniform spanwise lift; no dynamic, local, fatigue, or aeroelastic effects",
    }


def _propulsion_energy(data, area, density, aerodynamic_metrics):
    model = data.get("propulsion_model")
    if model is None:
        return {"status": "NOT_PROVIDED"}
    if not isinstance(model, dict):
        raise ValueError("propulsion_model must be an object")
    speed = _finite_number(model.get("cruise_speed_m_s"), "cruise_speed_m_s", 0.0)
    battery_energy = _finite_number(
        model.get("usable_battery_energy_wh"), "usable_battery_energy_wh", 0.0
    )
    fuel_mass = _finite_number(model.get("fuel_mass_kg", 0.0), "fuel_mass_kg", 0.0)
    fuel_specific_energy = _finite_number(
        model.get("fuel_specific_energy_wh_kg", 0.0), "fuel_specific_energy_wh_kg", 0.0
    )
    efficiency = _finite_number(
        model.get("overall_propulsive_efficiency"), "overall_propulsive_efficiency", 0.0, 1.0
    )
    reserve = _finite_number(model.get("reserve_fraction", 0.0), "reserve_fraction", 0.0, 0.95)
    if speed == 0.0 or efficiency == 0.0:
        raise ValueError("Cruise speed and propulsive efficiency must be greater than zero")
    if fuel_mass > 0.0 and fuel_specific_energy == 0.0:
        raise ValueError("Positive fuel mass requires positive fuel-specific energy")
    if aerodynamic_metrics.get("status") == "NOT_PROVIDED":
        return {
            "status": "INCOMPLETE_MODEL",
            "reason": "An aerodynamic_model is required to estimate drag power",
        }
    energy_wh = battery_energy + fuel_mass * fuel_specific_energy
    cd = aerodynamic_metrics["total_drag_coefficient"]
    dynamic_pressure_pa = 0.5 * density * speed * speed
    drag_n = dynamic_pressure_pa * area * cd
    required_power_w = drag_n * speed / efficiency
    usable_energy_wh = energy_wh * (1.0 - reserve)
    endurance_h = usable_energy_wh / required_power_w if required_power_w > 0.0 else None
    return {
        "status": "IDEALIZED_ENERGY_ESTIMATE_NOT_VALIDATED",
        "total_stored_energy_wh": round(energy_wh, 3),
        "reserve_fraction": reserve,
        "estimated_drag_n": round(drag_n, 3),
        "estimated_required_power_w": round(required_power_w, 3),
        "estimated_endurance_h": round(endurance_h, 4) if endurance_h is not None else None,
        "estimated_range_km": round(endurance_h * 3600.0 * speed / 1000.0, 3) if endurance_h is not None else None,
        "assumption": "Steady level cruise; constant density, drag polar, speed, and efficiency",
    }


def calculate(data: dict) -> dict:
    span = float(data["wingspan_m"])
    root = float(data["root_chord_m"])
    tip = float(data["tip_chord_m"])
    mass = float(data["concept_mass_kg"])
    cl_max = float(data.get("assumed_cl_max", 1.2))
    rho = float(data.get("air_density_kg_m3", 1.225))
    if not all(math.isfinite(v) and v > 0 for v in (span, root, tip, mass, cl_max, rho)):
        raise ValueError("All sizing inputs must be finite and greater than zero")
    area = span * (root + tip) / 2.0
    aspect_ratio = span * span / area
    wing_loading = mass * 9.80665 / area
    stall_speed = math.sqrt(2.0 * mass * 9.80665 / (rho * area * cl_max))
    aerodynamic_metrics = _aerodynamic_metrics(data, aspect_ratio)
    result = {
        "status": "ILLUSTRATIVE_PRELIMINARY_CALCULATION_NOT_A_FLIGHT_ENVELOPE",
        "wing_planform_area_m2": round(area, 4),
        "aspect_ratio": round(aspect_ratio, 4),
        "wing_loading_n_m2": round(wing_loading, 4),
        "idealized_stall_speed_m_s": round(stall_speed, 4),
        "assumptions": {
            "wing_area": "trapezoidal planform, no fuselage/fillet correction",
            "lift_coefficient_max": cl_max,
            "air_density_kg_m3": rho,
            "stall_speed": "ideal lift-equilibrium estimate; not validated"
        },
        "excluded": [
            "aerodynamic coefficient validation", "Reynolds/Mach effects",
            "propeller slipstream", "ground effect", "gust response",
            "structural margins", "flutter", "control authority",
            "validated propulsion sizing", "wind/climb/loiter energy effects",
            "takeoff/landing distance"
        ],
        "mass_properties": _mass_properties(data, mass),
        "payload_integration": _payload_integration(data),
        "aerodynamic_model": aerodynamic_metrics,
        "structural_loads": _structural_loads(data, mass, span),
        "propulsion_energy": _propulsion_energy(data, area, rho, aerodynamic_metrics),
    }
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", default="config/airframe_sizing_example.json")
    parser.add_argument("--output", default="airframe_sizing_result.json")
    args = parser.parse_args()
    source = Path(args.input)
    result = calculate(json.loads(source.read_text(encoding="utf-8")))
    Path(args.output).write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
