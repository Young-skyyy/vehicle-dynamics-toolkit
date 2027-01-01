function surface(id) {
  const el = $(id),
    w = el.clientWidth,
    h = el.clientHeight,
    d = Math.min(2, devicePixelRatio);
  if (el.width != Math.round(w * d) || el.height != Math.round(h * d)) {
    el.width = Math.round(w * d);
    el.height = Math.round(h * d);
  }
  const c = el.getContext("2d");
  c.setTransform(d, 0, 0, d, 0, 0);
  c.clearRect(0, 0, w, h);
  return [c, w, h];
}
function stroke(c, pts, col, width = 1, dash = []) {
  c.beginPath();
  for (const [x, y] of pts) c.lineTo(x, y);
  c.strokeStyle = col;
  c.lineWidth = width;
  c.setLineDash(dash);
  c.stroke();
  c.setLineDash([]);
}
function text(c, s, x, y, col = D, size = 12, align = "left") {
  c.font = "600 " + size + 'px "Consolas","Microsoft YaHei",monospace';
  c.textAlign = align;
  c.fillStyle = col;
  c.fillText(s, x, y);
}

function dot(c, x, y, r, color) {
  c.beginPath();
  c.arc(x, y, r, 0, Math.PI * 2);
  c.fillStyle = color;
  c.fill();
}
// Local origin at the rear axle. Wheelbase 2.65 m.
function car(c, x, y, z, heading, col, ghost = false) {
  c.save();
  c.translate(x, y);
  c.rotate(-heading);
  c.scale(z, z);
  if (ghost) {
    c.beginPath();
    c.roundRect(-0.85, -0.91, 4.45, 1.82, 0.42);
    c.setLineDash([0.25, 0.19]);
    c.lineWidth = 0.08;
    c.strokeStyle = "#ff9168";
    c.stroke();
    c.restore();
    return;
  }
  c.imageSmoothingEnabled = true;
  c.imageSmoothingQuality = "high";
  c.shadowColor = "#000b";
  c.shadowBlur = z * 0.24;
  c.shadowOffsetY = z * 0.12;
  c.drawImage(vehicle, -0.96, -1.176, 4.68, 2.352);
  c.restore();
}
const asphalt = document.createElement("canvas");
asphalt.width = asphalt.height = 512;
const ac = asphalt.getContext("2d"),
  grain = ac.createImageData(512, 512);
let seed = 452;
function random() {
  seed = (seed * 16807) % 2147483647;
  return seed / 2147483647;
}
for (let i = 0; i < grain.data.length; i += 4) {
  const g = random() * 42 + random() * 24 + 20;
  grain.data.set([g, g + 1, g + 3, 255], i);
}
ac.putImageData(grain, 0, 0);
for (let i = 0; i < 3200; i++) {
  ac.fillStyle = random() > 0.5 ? "#f0f0ed1a" : "#0002";
  ac.fillRect(random() * 512, random() * 512, random() * 4, random() * 2);
}
// Keep the measurement grid intact. Only the display clock has fractional indices.
function rowAt(index) {
  const i = Math.floor(index),
    f = index - i,
    rows = series[0];
  if (!f) return rows[i];
  return rows[i].map((v, k) => v + f * (rows[i + 1][k] - v));
}
function at(line) {
  const i = Math.floor(t);
  return t === i ? line[i] : line[i] + (t - i) * (line[i + 1] - line[i]);
}
function scene() {
  const [c, w, h] = surface("view"),
    half = h / 2,
    zoom = !real && closeup;
  const cur = rowAt(t),
    z = real
      ? Math.min(half / 7.8, (w - 36) / (Math.max(12, ...plots[0][0], ...plots[0][1]) + 13))
      : zoom
        ? Math.min(half / 6.35, w / 15.8)
        : Math.min(half / 10.1, w / 22);
  const x0 = real ? w - 6 * z - 10 : w * 0.33,
    origin = real ? 0 : cur[1],
    X = (x) => x0 + (x - origin) * z;
  const i = Math.floor(t);
  const distance = real ? leadDistance[i] + (cur[1] + series[0][i][1]) * 0.5 * (t - i) * step : origin;
  $("phase").textContent = real
    ? "Δ " + F(cur[5] - cur[4]) + " m"
    : (origin < 12 ? "Approach" : origin < 12 + cfg.len ? "Changing lanes" : "Recovery") +
      "  " +
      F(origin) +
      " m";
  for (let j = 0; j < 2; j++) {
    c.save();
    c.translate(0, half * (j + 0.5));
    c.beginPath();
    c.rect(0, -half / 2, w, half);
    c.clip();
    const color = j ? "#77d2ff" : "#ff9168",
      r = real ? cur : series[j][t],
      rh = real ? half * 0.295 : 3.5 * z,
      Y = (y) => ((zoom ? cur[2] : 1.75) - y) * z,
      offset = zoom ? (cur[2] - 1.75) * z : 0;
    c.fillStyle = "#757e68";
    c.fillRect(0, -half / 2, w, half);
    c.save();
    c.translate((x0 - distance * z) % 512, 0);
    c.globalAlpha = 0.35;
    c.fillStyle = c.createPattern(asphalt, "repeat");
    c.fillRect(-512, -half / 2, w + 1024, half);
    c.restore();
    c.save();
    c.translate(0, offset);
    const grad = c.createLinearGradient(0, -rh, 0, rh);
    grad.addColorStop(0, "#26292b");
    grad.addColorStop(0.5, "#3d4144");
    grad.addColorStop(1, "#27292b");
    c.fillStyle = grad;
    c.fillRect(0, -rh, w, rh * 2);
    c.save();
    c.beginPath();
    c.rect(0, -rh, w, rh * 2);
    c.clip();
    c.translate((x0 - distance * z) % 512, 0);
    c.globalAlpha = 0.46;
    c.fillStyle = c.createPattern(asphalt, "repeat");
    c.fillRect(-512, -rh, w + 1024, rh * 2);
    c.restore();
    for (let side of [-1, 1]) {
      stroke(
        c,
        [
          [0, side * rh],
          [w, side * rh],
        ],
        "#eceadf",
        2,
      );
      for (const [dy, col] of [
        [3, "#686862"],
        [9, "#33352e"],
        [12, "#c7c7ba"],
        [14, "#54574b"],
        [15, "#dcdcd8"],
      ]) {
        stroke(
          c,
          [
            [0, side * (rh + dy)],
            [w, side * (rh + dy)],
          ],
          col,
          dy === 3 ? 5 : 1.5,
        );
      }
      for (let k of [0.27, 0.73])
        stroke(
          c,
          [
            [0, side * rh * k],
            [w, side * rh * k],
          ],
          "#17181824",
          z * 0.34,
        );
    }
    for (let n = Math.floor((distance - x0 / z) / 5); n <= (distance + (w - x0) / z) / 5; n++) {
      const x = x0 + (n * 5 - distance) * z;
      if (!real)
        stroke(
          c,
          [
            [x, 0],
            [x + z * 2, 0],
          ],
          "#ebebe2ab",
          Math.max(2, z * 0.11),
        );
      for (let side of [-1, 1]) {
        for (let p = 0; p < 4; p++) {
          c.fillStyle = p % 2 ? "#b2553d" : "#dedcd0";
          c.fillRect(x + p * 1.25 * z, side * (rh + 2), 1.25 * z + 0.4, side * 5);
        }
        if (!real && !zoom && side == 1 && !(n % 2))
          text(c, n * 5 + "m", x + 3, half / 2 - 4, "#fefdf9", 10, "center");
      }
      stroke(
        c,
        [
          [x, -rh],
          [x, rh],
        ],
        "#a7cae710",
      );
    }
    c.restore();
    if (!real) {
      const path = [];
      for (let x = 0; x <= w + 3; x += 3) {
        const u = clamp(((x - x0) / z + origin - 12) / cfg.len, 0, 1);
        path.push([x, Y(3.5 * u ** 3 * (10 - 15 * u + 6 * u * u))]);
      }
      for (const d of [12, 12 + cfg.len]) {
        const x = X(d);
        stroke(
          c,
          [
            [x, offset - rh],
            [x, offset + rh],
          ],
          "#c1e1ef44",
          1,
          [3, 4],
        );
        if (!zoom && x > 38 && x < w - 38) text(c, d === 12 ? "IN" : "OUT", x, 12 - rh, D, 11, "center");
      }
      stroke(c, path, "#e1edf5ad", 1.7, [6, 6]);
      const tail = series[j].slice(Math.max(0, t - 440), t + 1).map((q) => [X(q[1]), Y(q[2])]);
      const px = X(r[1]),
        py = Y(r[2]),
        tx = X(r[6]),
        ty = Y(r[7]);
      stroke(c, tail, color, 2.1);
      c.shadowBlur = 0;
      stroke(
        c,
        [
          [px, py],
          [tx, ty],
        ],
        color,
        1.4,
        [4, 3],
      );
      dot(c, tx, ty, 10, color + "32");
      dot(c, tx, ty, 6, color);
      dot(c, tx, ty, 4, "#18242c");
      dot(c, tx, ty, 1.7, color);
      car(c, px, py, z, r[5], color);
    } else {
      const gap = r[4 + j],
        px = X(-gap),
        lx = X(0);
      car(c, lx + 0.85 * z, 0, z, 0, "#dce6ed");
      car(c, px - 3.6 * z, 0, z, 0, color);
      if (j) car(c, X(-r[4]) - 3.6 * z, 0, z, 0, A, true);
      const gy = 1.45 * z;
      stroke(
        c,
        [
          [px, gy - 5],
          [px, gy],
          [lx, gy],
          [lx, gy - 5],
        ],
        color,
        1.5,
      );
    }
    const title = real
      ? j
        ? cfg.model === "fitted"
          ? "B   Fitted"
          : "B   Default"
        : "A   Observed"
      : (j ? "B" : "A") + "   " + sets[j].lookahead_m + " m ahead";
    const value = real ? F(r[4 + j]) + " m" : F(r[3]) + " cm";
    const ty = -half / 2 + 10;
    c.fillStyle = "#171b1add";
    c.fillRect(0, ty, 120, 25);
    c.fillStyle = color;
    c.fillRect(0, ty, 4, 25);
    text(c, title, 12, ty + 17, "#ffffff", 13);
    c.fillStyle = "#171b1ae6";
    c.fillRect(w - 98, ty, 98, 25);
    text(c, value, w - 10, ty + 17, "white", 14, "right");
    c.restore();
  }
  stroke(
    c,
    [
      [0, half],
      [w, half],
    ],
    "#fafaf7",
    5,
  );
}

function plot(j) {
  const [c, w, h] = surface("c" + j),
    lines = plots[j],
    arr = lines.flat(),
    band = !real && !j;
  const limit = Math.max(...arr.map(Math.abs), band ? 5 : 0.1);
  const tick = Math.pow(10, Math.floor(Math.log10(limit / 2)));
  const cap = 2 * Math.ceil(limit / 2 / tick) * tick;
  const top = real ? Math.ceil(Math.max(...arr) / tick) * tick : cap,
    bottom = real ? Math.floor(Math.min(...arr) / tick) * tick : -cap;
  const X = (i) => 43 + (i / end) * (w - 66),
    Y = (v) => 12 + ((top - v) / (top - bottom || 1)) * (h - 42);
  if (band) {
    c.fillStyle = "#e9ede9";
    c.fillRect(43, Y(5), w - 66, Y(-5) - Y(5));
  }
  for (let k = 0; k <= 4; k++) {
    const v = bottom + ((top - bottom) * k) / 4;
    stroke(
      c,
      [
        [43, Y(v)],
        [w - 23, Y(v)],
      ],
      "#d6dad8",
    );
    text(c, Number(v.toFixed(1)).toString(), 37, Y(v) + 4, D, 11, "right");
    text(c, ((end * step * k) / 4).toFixed(1) + "s", X((end * k) / 4), h - 9, D, 11, "center");
  }
  if (bottom <= 0)
    stroke(
      c,
      [
        [43, Y(0)],
        [w - 23, Y(0)],
      ],
      "#99a4a2",
    );
  for (let k = lines.length - 1; k >= 0; k--) {
    const points = lines[k].map((v, i) => [X(i), Y(v)]),
      color = [A, B, D][k];
    stroke(c, points, color + "b9", 1.7, k == 2 ? [3, 5] : []);
    const past = points.slice(0, Math.floor(t) + 1);
    if (!Number.isInteger(t)) past.push([X(t), Y(at(lines[k]))]);
    stroke(c, past, color, 2, k == 2 ? [3, 5] : []);
  }
  stroke(
    c,
    [
      [X(t), 5],
      [X(t), h - 24],
    ],
    "#26333699",
  );
  for (let k = 0; k < 2; k++) dot(c, X(t), Y(at(lines[k])), 4, k ? B : A);
  $("read" + j).innerHTML = span("A " + F(at(lines[0])), "B " + F(at(lines[1])));
}
