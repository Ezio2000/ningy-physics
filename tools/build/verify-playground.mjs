import assert from "node:assert/strict";
import { preview } from "vite";
import { launchChromium } from "./chromium.mjs";
const app = await preview({
  root: "apps/playground",
  logLevel: "error",
  preview: { host: "127.0.0.1", port: 0 },
});
let browser;
try {
  browser = await launchChromium();
  const page = await browser.newPage({ viewport: { width: 1200, height: 800 } }),
    errors = [];
  page.on("pageerror", (e) => errors.push(e.message));
  await page.goto("http://127.0.0.1:" + app.httpServer.address().port);
  await page.getByRole("button", { name: "暂停" }).click();
  for (const name of ["stack", "chain", "terrain", "fluid"]) {
    await page.selectOption("#preset", name);
    await page.locator("#reset").click();
    await page.locator("#step").click();
    assert.equal(await page.locator("#ticks").textContent(), "1");
    await page.locator("#push").click();
    await page.getByLabel("包围盒").check();
    await page.getByLabel("空间索引").check();
    const painted = await page.locator("canvas").evaluate((c) => {
      const { data } = c.getContext("2d").getImageData(0, 0, c.width, c.height);
      let count = 0;
      for (let i = 0; i < data.length; i += 4) if (data[i] > 110) count++;
      return count;
    });
    assert(painted > 150);
  }
  assert.equal(await page.locator("#count").textContent(), "6 / 100");
  await page.setViewportSize({ width: 375, height: 740 });
  assert(
    await page
      .locator("html")
      .evaluate((root) => root.scrollWidth <= root.ownerDocument.defaultView.innerWidth),
  );
  assert.deepEqual(errors, []);
  console.log(
    "Real Chromium verified all four scenes, overlays, impulse, reset, single step and mobile width.",
  );
} finally {
  await browser?.close();
  await new Promise((r, j) => app.httpServer.close((e) => (e ? j(e) : r())));
}
