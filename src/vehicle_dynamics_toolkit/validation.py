"""Legacy scalar summaries. Only aligned, externally measured traces can score a car."""

from .lateral_dynamics import calc_understeer_gradient
from .verification.physical_validation import physics_report
from .vehicle import Vehicle, calc_braking_distance, simulate_acceleration

PUBLISHED_SPECIFICATIONS = {
    "Volkswagen Tiguan Allspace 1.5 TSI 110 kW 6-speed manual (2021)": {
        "mass_kg_min": 1571,
        "power_kw": 110,
        "max_torque_nm": 250,
        "accel_0_100_s": 10.3,
        "source_url": "https://www.volkswagen-newsroom.com/en/the-new-tiguan-allspace-test-drives-7543/technical-data-7556",
        "publication_date": "2021-10-11",
        "checked_date": "2026-10-04",
        "evidence": "manufacturer_specification",
        "conditions": "Manufacturer figure; minimum kerb weight, payload/test environment not specified here",
        "missing_model_parameters": [
            "gear ratios",
            "final drive",
            "torque curve",
            "drag area",
            "tire stiffness",
        ],
    },
}


def _summary(metric: str, value: float, complete: bool = True) -> dict:
    # A model name alone cannot establish comparable test conditions.
    return {
        "model_" + metric: value,
        "benchmark_" + metric: None,
        "error_pct": None,
        "verdict": "UNVERIFIED (no matched measurement)"
        if complete
        else "INCOMPLETE (target not reached)",
    }


def validate_acceleration(vehicle: Vehicle, target_kmh: float = 100) -> dict:
    result = simulate_acceleration(vehicle, target_speed_kmh=target_kmh)
    return _summary("time_s", result["elapsed_s"], result["reached_target"])


def validate_braking(speed_kmh: float = 100, friction_coeff: float = 0.90) -> dict:
    _, distance, _ = calc_braking_distance(speed_kmh, friction_coeff=friction_coeff)
    return _summary("dist_m", round(distance, 1))


def validate_lateral(vehicle: Vehicle) -> dict:
    _, kus = calc_understeer_gradient(vehicle)
    return _summary("kus_deg_per_g", round(kus, 2))


def print_validation_report() -> None:
    report = physics_report()
    print(f"Analytical checks: {report['checks']} (passed={report['passed']})")
    print(f"Full vehicle accuracy: {report['real_vehicle_accuracy']}")
    for name, spec in PUBLISHED_SPECIFICATIONS.items():
        print(f"{name} (specification only): {spec['source_url']}")


def explain_discrepancy(category: str) -> str:
    return {
        "acceleration": "Engine torque, shift thresholds and launch behavior are simplified.",
        "braking": "Constant friction stopping distance excludes ABS, fade and load transfer.",
        "lateral": "Axle stiffness and yaw inertia are assumed. The bicycle model omits roll.",
    }.get(category, "Choose acceleration, braking or lateral.")
