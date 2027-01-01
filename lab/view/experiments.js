// Build tables and replay series from the same scenario. Keep episode IDs stable
// when switching between the default and out-of-fold IDM predictions.
function selector(key, label, options, value) {
  return (
    '<div><label for="' +
    key +
    '">' +
    label +
    '</label><select id="' +
    key +
    '">' +
    options
      .map(
        ([id, name]) =>
          '<option value="' + id + '" ' + (id === value ? "selected" : "") + ">" + name + "</option>",
      )
      .join("") +
    "</select></div>"
  );
}
function group(id, name, opts) {
  return (
    "<div><label>" +
    name +
    '</label><div class="seg ' +
    id +
    '">' +
    opts
      .map(
        (n) =>
          '<button aria-pressed="' +
          (cfg[id] === n) +
          '" class="' +
          (cfg[id] === n ? "on" : "") +
          '" data-key="' +
          id +
          '" data-value="' +
          n +
          '">' +
          n +
          "</button>",
      )
      .join("") +
    "</div></div>"
  );
}
function steeringView() {
  const active = cfg.steering === "limited" ? data.constrained : data.tracks;
  const picks = [cfg.a, cfg.b];
  const keys = picks.map((n) => [cfg.v, cfg.len, n].join("-"));
  const selected = keys.map((key) => active[key]);
  $("controls").innerHTML =
    selector(
      "steering",
      "Steering",
      [
        ["ideal", "Ideal"],
        ["limited", "With actuator"],
      ],
      cfg.steering,
    ) +
    group("v", "Speed (m/s)", [6, 8, 12]) +
    group("len", "Length (m)", [24, 30, 42]) +
    group("a", '<span class="a">A</span> Lookahead (m)', [4, 6, 8]) +
    group("b", '<span class="b">B</span> Lookahead (m)', [4, 6, 8]);
  $("heading").textContent = "Lane change results";
  $("summary").innerHTML = table(
    ["Lookahead", "Bend RMSE (cm)", "Bend peak (cm)", "Peak steer (°)", "Settling (s)"],
    selected.map((x, i) => [
      '<b class="' + (i ? "b" : "a") + '">' + (i ? "B" : "A") + " " + x.lookahead_m + " m</b>",
      F(x.bend_rmse_m * 100),
      F(x.bend_peak_m * 100),
      F(x.steer_peak_deg),
      x.after_bend_settle_s == null ? "—" : F(x.after_bend_settle_s),
    ]),
  );
  $("explore").innerHTML = "Lateral RMSE <small>A / B in cm · Select a run</small>";
  $("matrix").innerHTML = table(
    ["Speed", "24 m", "30 m", "42 m"],
    [6, 8, 12].map((v) => [
      v + " m/s",
      ...[24, 30, 42].map((l) => {
        const [x, y] = picks.map((d) => active[[v, l, d].join("-")].bend_rmse_m * 100);
        return (
          '<button data-v="' +
          v +
          '" data-l="' +
          l +
          '" class="' +
          (cfg.v === v && cfg.len === l ? "current" : "") +
          '" style="background:rgba(37,85,97,' +
          Math.min(0.38, 0.04 + Math.max(x, y) * 0.01) +
          ')">' +
          x.toFixed(1) +
          " / " +
          y.toFixed(1) +
          "</button>"
        );
      }),
    ]),
  );
  const [a, b] = selected;
  const best = a.bend_rmse_m < b.bend_rmse_m ? a : b;
  const diff = Math.abs(a.bend_rmse_m - b.bend_rmse_m) * 100;
  $("verdict").textContent =
    best.lookahead_m +
    " m lookahead gives " +
    F(diff) +
    " cm less tracking RMSE in this run. " +
    (diff < 0.5 ? "The difference is under half a centimeter." : "");
  const limits = data.limits;
  $("analysis").innerHTML =
    "<h2>Effect of steering dynamics <small>Same maneuver, two independent closed loops</small></h2>" +
    table(
      ["Lookahead", "Ideal RMSE (cm)", "Actuator RMSE (cm)", "Change (cm)"],
      keys.map((key, i) => {
        const u = data.tracks[key].bend_rmse_m * 100,
          v = data.constrained[key].bend_rmse_m * 100;
        return [picks[i] + " m", F(u), F(v), (v > u ? "+" : "") + F(v - u)];
      }),
    ) +
    "<p>The actuator adds " +
    Math.round(limits.delay_s * 1000) +
    " ms delay and " +
    Math.round(limits.lag_s * 1000) +
    " ms first-order lag. The front wheels are limited to ±" +
    Math.round((limits.max_angle_rad * 180) / Math.PI) +
    "° and " +
    Math.round((limits.max_rate_rad_s * 180) / Math.PI) +
    "°/s. These settings are illustrative. Steering plots show the applied angle. Export CSV to compare it with the requested angle.</p>";
  $("source").textContent = "Pure Pursuit / Linear tires / 3.5 m lane shift / 100 Hz";
  $("note").textContent = "Dashed line = reference path · Ring = target · Colored trail = rear axle";
  const traces = selected.map((s) => s.trace);
  return {
    sets: selected,
    series: traces,
    plots: [3, 4].map((k) => traces.map((a) => a.map((r) => r[k]))),
  };
}

function followingView() {
  const { roads, validation: cv } = data;
  const r = roads[cfg.ep],
    fitted = cfg.model === "fitted";
  const fold = cv.folds.find((f) => f.session === r.session);
  const g = fitted ? r.fitted_scores : r.scores;
  const a = fitted
    ? r.trace.map((row, i) => {
        const copy = [...row];
        [copy[3], copy[5]] = r.fitted[i];
        return copy;
      })
    : r.trace;
  const order = roads.map((x, i) => [
    i,
    "#" + (i + 1) + " · Car " + x.id.split("-")[1] + " · " + F(x.scores.gap[0]) + " m",
  ]);
  $("controls").innerHTML =
    selector(
      "model",
      "IDM headway",
      [
        ["default", "Default · " + cv.default_headway_s + " s"],
        ["fitted", "Held out · " + fold.headway_s + " s"],
      ],
      cfg.model,
    ) +
    selector("ep", "By default gap RMSE", order, cfg.ep) +
    '<div id="strip">' +
    roads
      .map(
        (x, i) =>
          '<button data-key="ep" data-value="' +
          i +
          '" class="' +
          (i == cfg.ep ? "on" : "") +
          '" title="' +
          order[i][1] +
          '" style="height:' +
          (100 * x.scores.gap[0]) / roads[0].scores.gap[0] +
          '%"></button>',
      )
      .join("") +
    "</div>";
  $("heading").textContent = "Episode " + (cfg.ep + 1) + " · Recording " + r.session;
  const scoreRow = (name, s) => [name, F(s.gap[0]), F(s.gap[2]), F(s.speed[0])];
  $("summary").innerHTML = table(
    ["Model", "Gap RMSE (m)", "Gap bias (m)", "Speed RMSE (m/s)"],
    [
      scoreRow("Default IDM", r.scores),
      scoreRow("Fitted IDM", r.fitted_scores),
      ["Constant speed", F(g.baseline_gap[0]), F(g.baseline_gap[2]), F(g.constant_speed[0])],
    ],
  );
  const stats = cv.pooled;
  $("explore").textContent = "RMSE across " + stats.n + " episodes";
  $("matrix").innerHTML = table(
    ["Model", "Gap (m)", "Speed (m/s)"],
    [
      ["Default IDM", F(stats.default_gap_rmse_m), F(stats.default_speed_rmse_mps)],
      ["Fitted IDM", F(stats.fitted_gap_rmse_m), F(stats.fitted_speed_rmse_mps)],
      ["Constant speed", F(stats.baseline_gap_rmse_m), F(stats.baseline_speed_rmse_mps)],
    ],
  );
  $("source").textContent = "FHWA NGSIM / US-101 / 10 Hz · Interpolated playback";
  $("verdict").textContent =
    "Replay B uses " +
    (fitted
      ? "a " + fold.headway_s + " s headway selected on the other " + fold.train_n + " episodes."
      : "the default " + cv.default_headway_s + " s headway.") +
    " Absolute gap RMSE difference vs. constant speed is " +
    F(Math.abs(g.gap[0] - g.baseline_gap[0])) +
    " m (" +
    (g.gap[0] < g.baseline_gap[0] ? "better" : "worse") +
    ").";
  $("note").textContent = "Outline = observed follower · Dotted line = constant speed · " + r.id;
  $("analysis").innerHTML =
    "<h2>Leave one recording out <small>Gap RMSE in meters · Each row scores unseen episodes</small></h2>" +
    table(
      ["Test recording", "Episodes", "Fitted headway (s)", "Default", "Fitted"],
      cv.folds.map((f) => [
        f.session === r.session ? "<b>" + f.session + " · current</b>" : f.session,
        f.n,
        F(f.headway_s),
        F(f.default_gap_rmse_m),
        F(f.fitted_gap_rmse_m),
      ]),
    ) +
    "<p>Fitting improves " +
    stats.fitted_wins +
    " of " +
    stats.n +
    " episodes and " +
    cv.folds.filter((f) => f.fitted_gap_rmse_m < f.default_gap_rmse_m).length +
    " of " +
    cv.folds.length +
    " recordings. The pooled score gives larger recordings more weight. Each fit uses only the other two recordings.</p>";
  return {
    series: [a],
    plots: [
      [4, 5, 6].map((k) => a.map((x) => x[k])),
      [a.map((x) => x[2]), a.map((x) => x[3]), a.map(() => a[0][2])],
    ],
  };
}
