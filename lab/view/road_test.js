// Render the Python report directly. Only the per-recording, all-sample
// checks carry a test verdict. The pooled values and horizons are descriptive.
const roadSignals = [
  ["vx", "Speed", "m/s"],
  ["yaw_rate", "Yaw rate", "rad/s"],
  ["ax", "Longitudinal acceleration", "m/s²"],
  ["ay", "Lateral acceleration", "m/s²"],
];

function roadTest(requested) {
  const { calibration, limits, results } = data.road_test;
  const runs = Object.keys(results)
    .filter((id) => id !== "pooled")
    .sort();
  const recording = $("recording");
  recording.replaceChildren(
    new Option("Pooled recordings", "pooled"),
    ...runs.map((id, i) => new Option(`Run ${i + 1} · ${id}`, id)),
  );
  recording.value = runs.includes(requested) ? requested : "pooled";
  const times = Object.keys(results.pooled.horizons).sort((a, b) => a - b);
  let horizon = times[0];
  $("horizons").innerHTML = times.map((s) => `<button data-horizon="${s}">${s} s</button>`).join("");
  $("source").textContent = "Audi A2D2 / Vehicle bus measurements / 50 Hz";
  $("road-protocol").textContent =
    `The pedal map uses recording ${calibration} for calibration. Each window starts from measured speed and yaw rate, assuming no rear-axle slip. The model then replays accelerator, brake and steering inputs for 250 steps without further state resets.`;

  function drawScores() {
    const selected = recording.value;
    const report = results[selected];
    const checked = selected === "pooled" ? runs : [selected];
    $("road-counts").textContent =
      `${report.windows.toLocaleString("en-US")} windows · ${report.samples.toLocaleString("en-US")} samples per signal · 50 Hz nominal`;
    $("road-scores").innerHTML = table(
      ["Signal", "RMSE", "Peak", ...checked.map((id) => "Run " + (runs.indexOf(id) + 1))],
      roadSignals.map(([key, name, unit]) => {
        const metric = report.metrics[key];
        const errorCell = (field) =>
          metric[field].toFixed(3) + "<small>≤ " + limits[key][field] + "</small>";
        return [
          name + "<small>" + unit + "</small>",
          errorCell("rmse"),
          errorCell("max_abs_error"),
          ...checked.map((id) =>
            results[id].metrics[key].passed ? '<b class="b">Pass</b>' : '<b class="a">Fail</b>',
          ),
        ];
      }),
    );
    $("road-checks").textContent =
      "Project limits appear below each error. Each run is checked separately against both limits over all samples." +
      (selected === "pooled" ? " Pooled errors give each sample equal weight." : "");
    const speed = report.horizons;
    $("road-finding").textContent =
      `Speed RMSE grows from ${speed["1"].vx.rmse.toFixed(3)} m/s at 1 s to ${speed["5"].vx.rmse.toFixed(3)} m/s at 5 s. ` +
      (selected === runs[0]
        ? "The largest speed error occurs in window 181, which starts from rest."
        : "In run 2, window 113, the model barely moves during a launch from rest.");
    drawHorizon();
  }

  function drawHorizon() {
    const horizons = results[recording.value].horizons;
    const stats = horizons[horizon];
    for (const button of $("horizons").children)
      button.setAttribute("aria-pressed", button.dataset.horizon === horizon);
    $("road-chart").innerHTML = roadSignals
      .map(([key, name, unit]) => {
        const { rmse, persistence_rmse: baseline } = stats[key];
        // Keep the scale fixed when switching horizons within a recording.
        const max = Math.max(
          ...times.flatMap((s) => [horizons[s][key].rmse, horizons[s][key].persistence_rmse]),
        );
        const bar = (label, value) => `
          <div class="road-bar">
            <span>${label}</span>
            <i aria-hidden="true" style="width:${max ? (100 * value) / max : 0}%"></i>
            <strong>${value.toFixed(3)}</strong>
          </div>`;
        return `<div class="road-signal">
          <strong>${name}</strong> (${unit})
          ${bar("Model", rmse)}
          ${bar("Baseline", baseline)}
        </div>`;
      })
      .join("");
  }

  recording.onchange = drawScores;
  $("horizons").onclick = (e) => {
    if (e.target.dataset.horizon) {
      horizon = e.target.dataset.horizon;
      drawHorizon();
    }
  };
  drawScores();
}
