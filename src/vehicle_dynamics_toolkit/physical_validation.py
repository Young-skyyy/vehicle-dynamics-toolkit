"""Compatibility exports. New code can use vehicle_dynamics_toolkit.verification.physical_validation."""

from .verification.physical_validation import (
    CheckResult as CheckResult,
    DynamicsModel as DynamicsModel,
    analytical_checks as analytical_checks,
    physics_report as physics_report,
    reference_vehicle as reference_vehicle,
)
