"""Public VDT API. Import a subsystem only on first use."""

from importlib import import_module
from typing import TYPE_CHECKING, Any

__version__ = "3.0.0"

if TYPE_CHECKING:
    from .vehicle import (
        Vehicle,
        G,
        RHO_AIR,
        KMH_TO_MS,
        MS_TO_KMH,
        DEFAULT_ROLLING_COEFF,
        SECONDS_PER_HOUR,
        SECONDS_PER_MINUTE,
        DEFAULT_CG_FRONT_RATIO,
        car_sedan,
        car_suv,
        car_truck,
        get_default_vehicles,
        get_engine_torque,
        calc_resistance,
        calc_wheel_force,
        calc_acceleration,
        simulate_acceleration,
        calc_braking_distance,
        calc_braking_table,
        calc_grade_power,
        calc_power_to_weight,
        calc_aero_drag_power,
        calc_power_breakdown,
        rolling_coeff_dynamic,
        idm_acceleration,
        car_following_simulation,
        acc_simulation,
    )

    # ── Lateral Dynamics ──
    from .lateral_dynamics import (
        calc_slip_angles,
        calc_cornering_forces,
        calc_pacejka_lateral_force,
        calc_pacejka_cornering_forces,
        calc_understeer_gradient,
        calc_characteristic_speed,
        calc_critical_speed,
        calc_steady_state_cornering,
        simulate_step_steer,
        analyze_lateral,
        calc_steady_cornering_table,
        calc_step_steer_response,
    )

    # ── ECU core ──
    from .diagnostics.ecu import CoreECU, DynamicsECU
    from .network.can_bus import CANBus, CANFrame
    from .diagnostics.diagnostic_tester import DiagnosticTester
    from .diagnostics.uds_can import CANDiagnosticTester, VirtualECUNode
    from .fmu import build_fmu, model_description

    # ── CAN ──
    from .can_demo import (
        CAN_MESSAGES,
        encode_signal,
        decode_signal,
        build_can_frame,
        parse_can_frame,
        VehicleECU,
        generate_dbc,
        simulate_dtc_check,
        simulate_can_bus,
        simulate_can_bus_advanced,
    )

    from .can_bus_load_demo import (
        ECUS,
        frame_bits,
        simulate,
        print_simulation_result,
    )

    # ── UDS ──
    from .diagnostics.uds import (
        UDSSID,
        NRC,
        DTCStatusMask,
        DTC_DATABASE,
        dtc_status_byte,
        decode_dtc_status,
        DiagnosticSession,
        ECUDiagnosticServer,
        run_diagnostic_session,
        print_diagnostic_session,
    )

    # ── ISO-TP (ISO 15765-2) ──
    from .network.iso_tp import (
        FrameType,
        FlowControlFlag,
        IsoTPFrame,
        parse_frame,
        build_single_frame,
        build_first_frame,
        build_consecutive_frame,
        build_flow_control,
        segment_payload,
        IsoTPReceiver,
        simulate_transfer,
        encode_vin,
        decode_vin,
    )

    from .timing import SimulationClock
    from .diagnostics.signal_model import SignalModel
    from .simulation import DynamicsModel, DynamicsState, DriverInput
    from .diagnostics.uds import DIDDefinition

_EXPORTS = {
    "vehicle": (
        "Vehicle G RHO_AIR KMH_TO_MS MS_TO_KMH DEFAULT_ROLLING_COEFF SECONDS_PER_HOUR "
        "SECONDS_PER_MINUTE DEFAULT_CG_FRONT_RATIO car_sedan car_suv car_truck "
        "get_default_vehicles get_engine_torque calc_resistance calc_wheel_force "
        "calc_acceleration simulate_acceleration calc_braking_distance calc_braking_table "
        "calc_grade_power calc_power_to_weight calc_aero_drag_power calc_power_breakdown "
        "rolling_coeff_dynamic idm_acceleration car_following_simulation acc_simulation "
    ).split(),
    "lateral_dynamics": (
        "calc_slip_angles calc_cornering_forces calc_pacejka_lateral_force "
        "calc_pacejka_cornering_forces calc_understeer_gradient calc_characteristic_speed "
        "calc_critical_speed calc_steady_state_cornering simulate_step_steer "
        "analyze_lateral calc_steady_cornering_table calc_step_steer_response "
    ).split(),
    "diagnostics.ecu": ("CoreECU DynamicsECU").split(),
    "network.can_bus": ("CANBus CANFrame").split(),
    "diagnostics.diagnostic_tester": ("DiagnosticTester").split(),
    "diagnostics.uds_can": ("CANDiagnosticTester VirtualECUNode").split(),
    "fmu": ("build_fmu model_description").split(),
    "network.can_codec": (
        "CAN_MESSAGES encode_signal decode_signal build_can_frame parse_can_frame "
    ).split(),
    "network.dbc": ("generate_dbc").split(),
    "can_demo": (
        "VehicleECU simulate_dtc_check simulate_can_bus simulate_can_bus_advanced "
    ).split(),
    "can_bus_load_demo": ("ECUS frame_bits simulate print_simulation_result").split(),
    "diagnostics.uds": (
        "UDSSID NRC DTCStatusMask DTC_DATABASE dtc_status_byte decode_dtc_status "
        "DiagnosticSession ECUDiagnosticServer run_diagnostic_session "
        "print_diagnostic_session DIDDefinition "
    ).split(),
    "network.iso_tp": (
        "FrameType FlowControlFlag IsoTPFrame parse_frame build_single_frame "
        "build_first_frame build_consecutive_frame build_flow_control segment_payload "
        "IsoTPReceiver simulate_transfer encode_vin decode_vin "
    ).split(),
    "timing": ("SimulationClock").split(),
    "diagnostics.signal_model": ("SignalModel").split(),
    "simulation": ("DynamicsModel DynamicsState DriverInput").split(),
}
_OWNER = {name: module for module, names in _EXPORTS.items() for name in names}
_LEGACY_MODULES = {
    "can_bus", "can_bus_load_demo", "can_codec", "can_demo", "diagnostic_tester",
    "ecu", "fmu", "following", "iso_tp", "kinematics", "lateral_dynamics",
    "signal_model", "simulation", "timing", "uds", "uds_can", "vehicle",
}
__all__ = [*_OWNER, *sorted(_LEGACY_MODULES)]


def __getattr__(name: str) -> Any:
    # The original package also exposed these submodules after a plain import.
    if name in _LEGACY_MODULES:
        return import_module(f".{name}", __name__)
    module = _OWNER.get(name)
    if module is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    value = getattr(import_module(f".{module}", __name__), name)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    return sorted(set(globals()) | set(__all__) | _LEGACY_MODULES)
