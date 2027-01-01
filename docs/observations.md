# Audit the EngineData capture

The showcase compares a physical state sampled every 10 ms with frames actually delivered on the virtual CAN bus. The audit can be repeated against the saved traffic, without running the plant or trusting the old pass flag.

```bash
python -m vehicle_dynamics_toolkit.showcase --no-plot --output build/showcase
python -m vehicle_dynamics_toolkit.observations build/showcase
```

The second command reads `states.csv` and `can.asc`, prints JSON, and returns a nonzero status on failure. A clean run checks **1,999 frames** over **2,000 physical samples**. Slot 900 (9.00 s) is the one planned loss. That row must retain empty CAN values. A dropped frame at the wrong time fails even if the total count matches.

## What to inspect

- `report.json → can_trace.failure_counts` tallies all violations by check. `first_failures` retains up to 20 examples with one-based slots, expected times and received times. Missing frames have only the scheduled time.
- A valid slot has one 8-byte frame with ID `0x0C9`, within 1 µs of its scheduled time. The tolerance accounts for the precision of the exported timestamps. The auditor checks order, duplicates, missing data, unexpected delivery, timing offsets and bus errors separately. One event can cause multiple violations.
- The verifier decodes RPM from bytes 1–2 (big-endian, 0.25 RPM/count) and speed from bytes 4–5 (little-endian, 0.01 km/h/count). Byte indices start at zero. It uses the fixture's truncation rule and compares raw counts exactly. This independent wire layout catches a shared encoder/decoder mistake.
- `can_observation` means the bytes disagree with the expected physical sample. `can_decoded_value` means the stored observation disagrees with the wire. `max_abs_error` shows the largest difference between decoded and physical values, including ordinary quantization.

## Reproduce a fault

This example delays one captured frame by 2 ms without changing any files. The frame still arrives before the next nominal slot, so a frame-count test alone would miss it.

```python
import csv
from dataclasses import replace
from pathlib import Path
from vehicle_dynamics_toolkit.observations import (
    DROP_SLOT, ENGINE_ID, audit_engine_data, read_capture,
)

root = Path("build/showcase")
with (root / "states.csv").open(encoding="utf-8", newline="") as stream:
    states = list(csv.DictReader(stream))
frames = list(read_capture(root / "can.asc"))
i = next(i for i, f in enumerate(frames) if f.can_id == ENGINE_ID)
frames[i] = replace(frames[i], timestamp_s=frames[i].timestamp_s + 0.002)
audit = audit_engine_data(states, frames, expected_drop_slots=[DROP_SLOT])
assert audit["failure_counts"] == {"can_timing": 1}
print(audit["first_failures"][0])
```

## Scope

The reader accepts the showcase's classic CAN Rx records and its error-frame comments. The timing contract assumes a shared deterministic simulation clock. EngineData lacks a sequence counter, so a full-period delay can look like a missing frame followed by a duplicate. The audit reports observable violations and does not assign an unobservable root cause.

Only the showcase itself checks UDS transactions, fault clearing, physics parity and optional FMU parity. Replaying this audit alone cannot certify those checks or real-vehicle accuracy.
