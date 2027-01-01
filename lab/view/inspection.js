// Display evidence produced by the Python auditor. No browser-side pass criteria.
const mutations = {
  original: ["As captured", "One planned drop at 9.00 s. The 8.00 s sample should match."],
  bit_flip: ["Flip one bit", "XOR byte 4 with 0x40. The arrival time and frame count stay unchanged."],
  delay: ["Delay 3 ms", "Move one frame to 8.003 s. Its speed bytes still match the plant."],
  duplicate: ["Duplicate", "Deliver the same payload twice in the 8.00 s slot."],
  missing: ["Drop", "Remove the 8.00 s frame in addition to the scheduled loss at 9.00 s."],
};
const eventNames = {
  periodic_frame_dropped: "Planned loss",
  can_gap_detected: "Gap detected",
  read_injected_dtc: "Read P0301",
  clear_dtc: "Clear faults",
  read_cleared_dtc: "Verify clear",
};
function inspection(key) {
  stop();
  const { cases, test_time_s: when, physical_kmh: speed, events, engine_id } = data.inspection;
  const { frames, audit } = cases[key];
  const failure = audit.first_failures[0];
  const original = cases.original.frames.find((f) => f.time === when);
  const rows = frames.map((f) => {
    const bytes = f.hex.split(" ");
    const wire = parseInt(bytes[5] + bytes[4], 16) / 100;
    const cells = bytes.map((v, i) =>
      v === original.hex.split(" ")[i] || Math.abs(f.time - when) > 0.005 ? v : "<mark>" + v + "</mark>",
    );
    return [f.time.toFixed(3), "<code>" + cells.join(" ") + "</code>", F(wire)];
  });
  if (key === "missing") rows.splice(2, 0, [when.toFixed(3), "<mark>No frame</mark>", "—"]);
  const log = events.map((e) => [
    F(e.t),
    eventNames[e.event],
    e.request_hex || "—",
    e.response_hex || (e.gap_s ? Math.round(e.gap_s * 1000) + " ms" : "—"),
  ]);
  const detail = !failure
    ? "Each received sample matches the expected slot and signal counts."
    : failure.check === "can_observation"
      ? "Expected " +
        failure.expected_raw +
        " counts, received " +
        failure.raw +
        ". Change on the wire " +
        ((failure.raw - failure.expected_raw) / 100).toFixed(2) +
        " km/h. Absolute error vs. the plant " +
        failure.error.toFixed(3) +
        " km/h."
      : "Expected " +
        failure.expected_t.toFixed(3) +
        " s" +
        (failure.offset_s ? " · received " + failure.t.toFixed(3) + " s" : "") +
        ".";
  $("inspector").innerHTML =
    '<div class="cases">' +
    Object.entries(mutations)
      .map(
        ([id, [name]]) =>
          '<button data-case="' + id + '" aria-pressed="' + (key === id) + '">' + name + "</button>",
      )
      .join("") +
    "</div>" +
    '<div class="evidence"><section><h2>EngineData · ' +
    engine_id +
    " <small>Physical speed at 8 s = " +
    speed.toFixed(3) +
    " km/h</small></h2>" +
    table(["Time (s)", "Payload (hex)", "Speed (km/h)"], rows) +
    "<p>Speed uses bytes 4 and 5 in little-endian order, at 0.01 km/h per count.</p></section>" +
    "<section><h2>Trace audit</h2><p>" +
    mutations[key][1] +
    '</p><strong class="' +
    (failure ? "a" : "b") +
    '">' +
    (failure
      ? "Detected · " + failure.check + " · slot " + failure.slot
      : "Passed · scheduled loss only") +
    "</strong><p>" +
    detail +
    "</p><p>" +
    audit.checked_frames +
    " frames checked against a 10 ms schedule. Maximum timestamp offset " +
    (1000 * audit.max_offset_s).toFixed(3) +
    " ms.</p></section></div>" +
    "<h2>Original capture <small>CAN and UDS event log</small></h2>" +
    table(["Time (s)", "Event", "Request", "Response or interval"], log) +
    "<p>Each fault above changes one copy of the captured traffic. The plant and diagnostic session stay fixed. P0301 changes diagnostic status only.</p>";
  $("inspector").dataset.selected = key;
  $("source").textContent = "Reference vehicle / Virtual CAN / UDS over ISO-TP";
}
