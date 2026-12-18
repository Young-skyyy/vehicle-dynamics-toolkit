// Exercise the built artifact offline. Pass the HTML path, then an optional
// screenshot directory. The GitHub runner and local machine use installed Chrome.
const assert = require("node:assert/strict");
const { pathToFileURL } = require("node:url");
const { join } = require("node:path");
const { readFile } = require("node:fs/promises");
const { chromium } = require("playwright-core");
const url = pathToFileURL(process.argv[2] || "build/lab/index.html").href;

async function test() {
  const browser = await chromium.launch({ channel: "chrome", headless: true });
  try {
    const p = await browser.newPage({ viewport: { width: 1280, height: 860 } });
    const errors = [];
    p.on("pageerror", (e) => {
      console.error(e);
      errors.push(e.message);
    });
    p.setDefaultTimeout(8000);
    async function capture(name, selector) {
      if (process.argv[3])
        await p.locator(selector).screenshot({ path: join(process.argv[3], name + ".png") });
    }
    async function downloadCsv() {
      const dl = p.waitForEvent("download");
      await p.click("#save");
      const file = await dl;
      assert.match(file.suggestedFilename(), /\.csv$/);
      const csv = await readFile(await file.path(), "utf8");
      const [header, ...rows] = csv
        .trim()
        .split(/\r?\n/)
        .map((line) => line.split(","));
      assert.ok(rows.every((row) => row.length === header.length));
      return { header, rows };
    }
    async function fits() {
      const width = await p.evaluate(() => document.documentElement.scrollWidth);
      assert.ok(width <= p.viewportSize().width, "Overflow at " + p.viewportSize().width + ": " + width);
    }
    await p.goto(url + "?speed=12&length=24&steering=limited");
    await p.waitForSelector("#steering");
    assert.match(await p.innerText("#summary"), /24.97/);
    assert.match(await p.innerText("#summary"), /Bend peak/);
    const lane = await downloadCsv();
    assert.ok(lane.rows.every((row) => row[3] === "limited"));
    assert.ok(
      lane.rows.some(
        (row) => row[lane.header.indexOf("command_deg")] !== row[lane.header.indexOf("steer_deg")],
      ),
    );
    await capture("actuator", ".desk");
    await p.selectOption("#steering", "ideal");
    assert.match(await p.innerText("#summary"), /18.46/);
    await p.click("#defaults");
    await capture("lane", ".desk");
    for (const mode of ["ideal", "limited"]) {
      await p.selectOption("#steering", mode);
      for (const v of [6, 8, 12])
        for (const l of [24, 30, 42]) {
          const cell = p.locator('[data-v="' + v + '"][data-l="' + l + '"]');
          await cell.click();
          assert.equal(await cell.getAttribute("class"), "current");
        }
    }
    await p.click("#peak");
    await p.click("#reset");
    await p.click("#play");
    await p.waitForFunction(() => Number(document.getElementById("time").value) > 3);
    await p.click("#play");
    await p.goto(url + "?mode=following&episode=1&model=fitted");
    await p.waitForSelector("#model");
    assert.equal(await p.inputValue("#model"), "fitted");
    await p.selectOption("#model", "default");
    await capture("following", ".desk");
    await p.selectOption("#model", "fitted");
    for (let i = 0; i < 41; i++) {
      await p.selectOption("#ep", String(i));
      assert.ok((await p.innerText("#heading")).startsWith("Episode " + (i + 1) + " "));
    }
    const road = await downloadCsv();
    assert.equal(road.rows.length, 101);
    assert.deepEqual(road.header.slice(-3), ["fitted_mps", "fitted_gap_m", "session"]);
    assert.equal(
      road.rows[0][road.header.indexOf("gap_m")],
      road.rows[0][road.header.indexOf("fitted_gap_m")],
    );
    await p.goto(url + "?mode=bus&fault=delay");
    await p.waitForSelector("#inspector");
    assert.match(await p.innerText("#inspector"), /can_timing/);
    for (const [fault, label] of Object.entries({
      original: "Passed",
      delay: "can_timing",
      missing: "can_missing",
      duplicate: "can_duplicate",
      bit_flip: "can_observation",
    })) {
      await p.click('[data-case="' + fault + '"]');
      assert.ok((await p.innerText("#inspector")).includes(label));
    }
    await capture("audit", "#inspector");
    for (const width of [375, 768, 1024, 1440]) {
      await p.setViewportSize({ width, height: 900 });
      for (const mode of ["lane", "road", "bus"]) {
        await p.click("#" + mode);
        await fits();
        if (width === 375) await capture("mobile-" + mode, "main");
      }
    }
    assert.deepEqual(errors, []);
    console.log(
      "Offline controls, 18 matrix selections, 41 episodes, 5 captures and 4 viewport widths passed.",
    );
  } finally {
    await browser.close();
  }
}
test().catch((e) => {
  console.error(e);
  process.exitCode = 1;
});
