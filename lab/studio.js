const $ = (id) => document.getElementById(id),
  A = "#b83c20",
  B = "#14669a",
  D = "#657273",
  F = (x) => x.toFixed(2);
let leadDistance = [];
const defaults = () => ({ v: 8, len: 30, a: 4, b: 8, ep: 0, steering: "ideal", model: "default" });
let closeup = true,
  real = false,
  cfg = defaults(),
  sets,
  series,
  t = 0,
  end = 0,
  peak = 0,
  rate = 1,
  playing = false,
  last = 0,
  frame,
  step,
  plots;
const clamp = (x, l, h) => Math.max(l, Math.min(h, x));
const span = (a, b) => '<span class="a">' + a + '</span> <span class="b">' + b + "</span>";
function table(labels, rows) {
  return (
    "<table><thead><tr>" +
    labels.map((x) => "<th>" + x + "</th>").join("") +
    "</tr></thead><tbody>" +
    rows.map((row) => "<tr>" + row.map((x) => "<td>" + x + "</td>").join("") + "</tr>").join("") +
    "</tbody></table>"
  );
}
$("matrix").onclick = (e) => {
  if (e.target.dataset.v) {
    cfg.v = +e.target.dataset.v;
    cfg.len = +e.target.dataset.l;
    load();
  }
};
function showMode(mode, key) {
  stop();
  const bus = mode === "bus";
  const validation = mode === "validation";
  $("inspector").hidden = !bus;
  $("road-test").hidden = !validation;
  $("experiments").hidden = bus || validation;
  $("save").hidden = bus || validation;
  $("bus").className = bus ? "on" : "";
  $("validation").className = validation ? "on" : "";
  if (bus || validation) {
    $("lane").className = $("road").className = "";
    if (bus) inspection(key ?? "bit_flip");
    else roadTest(key);
  } else {
    real = mode === "following";
    load();
  }
}
function load() {
  stop();
  $("lane").className = real ? "" : "on";
  $("road").className = real ? "on" : "";
  $("matrix").className = real ? "stats" : "";
  $("zoom").hidden = real;
  $("controls").className = real ? "" : "grid";
  const run = real ? followingView() : steeringView();
  sets = run.sets;
  series = run.series;
  plots = run.plots;
  $("metric").textContent = real ? "Net gap  /  m" : "Lateral error  /  cm";
  $("metric2").textContent = real ? "Follower speed  /  m/s" : "Steering angle  /  °";
  step = series[0][1][0];
  end = series[0].length - 1;
  peak = 0;
  let m = -1;
  for (let i = 0; i <= end; i++) {
    const d = real
      ? Math.abs(plots[0][0][i] - plots[0][1][i])
      : Math.max(...plots[0].map((a) => Math.abs(a[i])));
    if (d > m) {
      peak = i;
      m = d;
    }
  }
  if (real) {
    leadDistance = [0];
    for (let i = 1; i <= end; i++)
      leadDistance.push(leadDistance[i - 1] + step * 0.5 * (series[0][i - 1][1] + series[0][i][1]));
  }
  $("time").step = real ? 0.01 : 1;
  $("time").max = end;
  t = real ? Math.round(end * 0.6) : Math.round((12 + cfg.len * 0.43) / cfg.v / step);
  draw();
}
function draw() {
  $("time").style.setProperty("--pos", (100 * t) / end + "%");
  $("time").value = t;
  $("now").textContent = F(t * step) + " / " + F(end * step) + " s";
  scene();
  plot(0);
  plot(1);
}
function stop() {
  playing = false;
  cancelAnimationFrame(frame);
  $("play").textContent = "▶";
}
function seek(i) {
  stop();
  t = clamp(real ? i : Math.round(i), 0, end);
  draw();
}
function toggle() {
  if (playing) return stop();
  if (t === end) t = 0;
  playing = true;
  $("play").textContent = "Ⅱ";
  last = performance.now();
  let pos = t;
  function tick(now) {
    pos += (Math.max(0, now - last) * rate) / 1000 / step;
    last = now;
    const next = Math.min(end, real ? pos : Math.floor(pos));
    if (next != t) {
      t = next;
      draw();
    }
    if (t === end) stop();
    else frame = requestAnimationFrame(tick);
  }
  frame = requestAnimationFrame(tick);
}
$("play").onclick = toggle;
$("reset").onclick = () => seek(0);
$("peak").onclick = () => seek(peak);
$("rate").onclick = () => {
  rate = rate === 2 ? 0.25 : rate * 2;
  $("rate").textContent = rate + "×";
};
$("time").oninput = (e) => seek(+e.target.value);
$("controls").onclick = (e) => {
  const { key, value } = e.target.dataset;
  if (!key) return;
  const old = cfg[key];
  cfg[key] = +value;
  if (cfg.a === cfg.b) cfg[key === "a" ? "b" : "a"] = old;
  load();
};
$("controls").onchange = (e) => {
  const { id, value } = e.target;
  if (id === "ep") cfg.ep = Number(value);
  else if (id === "model" || id === "steering") cfg[id] = value;
  else return;
  load();
};
$("defaults").onclick = () => {
  cfg = defaults();
  load();
};
$("lane").onclick = () => showMode("lane");
$("road").onclick = () => showMode("following");
$("bus").onclick = () => showMode("bus");
$("validation").onclick = () => showMode("validation");
$("help").onclick = () => {
  stop();
  $("guide").showModal();
};
$("close").onclick = () => $("guide").close();
for (const id of ["c0", "c1"]) {
  const el = $(id);
  const move = (e) =>
    seek(((e.clientX - el.getBoundingClientRect().left - 43) / (el.clientWidth - 66)) * end);
  el.onpointerdown = (e) => {
    el.setPointerCapture(e.pointerId);
    move(e);
  };
  el.onpointermove = (e) => {
    if (el.hasPointerCapture(e.pointerId)) move(e);
  };
}
window.onkeydown = (e) => {
  if ($("experiments").hidden || $("guide").open || e.target.tagName === "SELECT") return;
  if (e.code === "Space" && e.target.tagName !== "BUTTON") {
    e.preventDefault();
    toggle();
  }
  if (e.code === "ArrowRight" || e.code === "ArrowLeft") {
    e.preventDefault();
    seek(t + ((e.code === "ArrowRight" ? 1 : -1) * 0.1) / step);
  }
};
$("save").onclick = () => {
  const rows = real
    ? [
        [...data.columns.following, "fitted_mps", "fitted_gap_m", "session"],
        ...data.roads[cfg.ep].trace.map((row, i) => [
          ...row,
          ...data.roads[cfg.ep].fitted[i],
          data.roads[cfg.ep].session,
        ]),
      ]
    : [
        ["speed_mps", "length_m", "lookahead_m", "steering", ...data.columns.lane],
        ...series.flatMap((a, i) =>
          a.map((row) => [cfg.v, cfg.len, sets[i].lookahead_m, cfg.steering, ...row]),
        ),
      ];
  const a = document.createElement("a");
  a.download =
    (real
      ? data.roads[cfg.ep].id
      : "lane-" + cfg.steering + "-" + [cfg.v, cfg.len, cfg.a, cfg.b].join("-")) + ".csv";
  a.href = URL.createObjectURL(
    new Blob([rows.map((r) => r.join(",")).join("\r\n")], { type: "text/csv" }),
  );
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
};
const vehicle = new Image();
function openReplay() {
  const params = new URLSearchParams(location.search);
  if (params.get("mode") === "validation") {
    showMode("validation", params.get("run"));
    return;
  }
  if (params.get("mode") === "bus") {
    const key = params.get("fault");
    showMode("bus", Object.hasOwn(mutations, key) ? key : "bit_flip");
    return;
  }
  cfg.steering = params.get("steering") === "limited" ? "limited" : "ideal";
  cfg.model = params.get("model") === "fitted" ? "fitted" : "default";
  real = params.get("mode") === "following";
  const episode = Number(params.get("episode"));
  if (Number.isInteger(episode) && episode >= 1 && episode <= data.roads.length) cfg.ep = episode - 1;
  const speed = Number(params.get("speed")),
    length = Number(params.get("length"));
  if ([6, 8, 12].includes(speed)) cfg.v = speed;
  if ([24, 30, 42].includes(length)) cfg.len = length;
  load();
  if (params.get("play") === "1" && !matchMedia("(prefers-reduced-motion: reduce)").matches) {
    seek(real ? 0 : Math.round(8 / cfg.v / step));
    toggle();
  }
}
vehicle.onload = () => {
  window.onresize = () => {
    if (!$("experiments").hidden) draw();
  };
  openReplay();
};
vehicle.src = $("coupe").src;
$("zoom").onclick = () => {
  closeup = !closeup;
  $("zoom").textContent = closeup ? "Wide view" : "Close-up";
  draw();
};

$("inspector").onclick = (e) => {
  if (e.target.dataset.case) inspection(e.target.dataset.case);
};
