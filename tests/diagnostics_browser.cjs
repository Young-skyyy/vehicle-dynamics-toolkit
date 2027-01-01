// Exercise the generated offline dashboard on desktop and narrow viewports.
const assert = require("node:assert/strict");
const { pathToFileURL } = require("node:url");
const { chromium } = require("playwright-core");

async function run() {
  const browser = await chromium.launch({ channel: process.argv[3] || "chrome", headless: true });
  try {
    const page = await browser.newPage();
    const errors = [];
    page.on("pageerror", e => errors.push(e.message));
    page.setDefaultTimeout(5000);
    await page.goto(pathToFileURL(process.argv[2] || "build/diagnostics/index.html").href);
    const count = () => page.locator("#list tr").count();
    assert.equal(await count(), 77);
    assert.match(await page.innerText("#detail"), /#48/);
    assert.match(await page.innerText("#detail"), /0\.036 rad\/s/);
    await page.selectOption("#mode", "peak");
    assert.equal(await count(), 36);
    await page.click("[data-g='4']");
    assert.equal(await count(), 11);
    await page.click("#reset");
    await page.selectOption("#mode", "all");
    assert.equal(await count(), 332);
    await page.selectOption("#signal", "vx");
    await page.selectOption("#drive", "20190401145936");
    await page.fill("#win", "113");
    assert.equal(await count(), 1);
    const text = await page.innerText("#detail");
    assert.match(text, /-5\.228/);
    assert.match(text, /3\.226/);
    assert.match(text, /38\.3%/);
    await page.click("[data-f='yaw_rate']");
    assert.match(await page.innerText("#detail"), /rad\/s/);
    await page.setViewportSize({width: 390, height: 820});
    assert.ok(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth));
    await page.fill("#win", "999");
    assert.equal(await count(), 0);
    await page.click("#reset");
    await page.locator("#list button").nth(1).click();
    assert.match(await page.innerText("#detail"), /#81/);
    assert.deepEqual(errors, []);
    console.log("Offline dashboard checks passed");
  } finally {
    await browser.close();
  }
}
run().catch(e => { console.error(e); process.exitCode = 1; });
