"""Format the two modes using the same metrics as the Python API."""

from ..control.closed_loop import AY_SCREEN_G, metrics
from ..control.experiment import Traces
from ..lateral_dynamics import SLIP_SCREEN_DEG


def print_comparison(results: dict[str, Traces], length: float, *, planar: bool = False) -> None:
    if planar:
        print("Planar dynamics: initial speed only, friction circle enabled.")
    for mode, traces in results.items():
        print(f"\n{mode:8}   controller            bend RMSE    peak steer    settle")
        for name, trace in traces.items():
            stats = metrics(trace, length)
            assert (
                stats["bend_rmse_m"] is not None and stats["steer_peak_deg"] is not None
            )
            settle = stats["after_bend_settle_s"]
            peak_g = stats["peak_abs_ay_g"]
            peak_slip = stats["peak_abs_slip_deg"]
            label = "unsettled" if settle is None else f"{settle:.2f} s"
            print(
                f"           {name:20} {100 * stats['bend_rmse_m']:7.2f} cm"
                f"  {stats['steer_peak_deg']:8.2f} deg  {label:>9}"
            )
            if stats["linear_range_warning"]:
                print(
                    f"             Linear tire warning: peak |ay| {peak_g:.3f} g, "
                    f"peak |slip| {peak_slip:.2f} deg "
                    f"(screen: >{AY_SCREEN_G:g} g or >{SLIP_SCREEN_DEG:g} deg). "
                    + ("Friction circle enabled." if planar else "Forces are unsaturated.")
                )
