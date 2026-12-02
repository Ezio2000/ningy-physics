import { writeFileSync } from "node:fs";
import assert from "node:assert/strict";
import { parseArgs } from "node:util";
import { launchChromium } from "./chromium.mjs";
import { compareRuntime } from "./compare-runtime.mjs";
import { runtimeScenes } from "../../tests/fixtures/runtime-scenes.mjs";

const { values } = parseArgs({ options: { url: { type: "string" }, receipt: { type: "string" } } });
if (!values.url)
  throw new Error("Pass the URL returned by minigame-helper preview start with --url");
const target = new URL(values.url);
const browser = await launchChromium(
  target.hostname === "localhost.weixin.qq.com"
    ? ["--host-resolver-rules=MAP localhost.weixin.qq.com 127.0.0.1", "--no-proxy-server"]
    : [],
);
try {
  const page = await browser.newPage(),
    errors = [],
    tag = "NINGY_ACCEPTANCE ";
  page.on("pageerror", (e) => errors.push(e.message));
  const receipt = page.waitForEvent("console", {
    predicate: (m) => m.text().includes(tag),
    timeout: 20000,
  });
  await page.goto(target.href, { waitUntil: "domcontentloaded" });
  const message = (await receipt).text(),
    scenes = JSON.parse(message.slice(message.indexOf(tag) + tag.length));
  if (values.receipt)
    writeFileSync(values.receipt, "NINGY_ACCEPTANCE " + JSON.stringify(scenes) + "\n");
  const comparisons = compareRuntime(
    "WeChat preview " + browser.version(),
    scenes,
    runtimeScenes(),
  );
  const samples = [];
  // The example draws a teal disk and a two-pixel ground line. Follow the disk's
  // top edge so contact with that line cannot bias the measured resting center.
  for (let frame = 0; frame < 20; frame++) {
    for (const host of page.frames()) {
      const value = await host.evaluate(() => {
        for (const canvas of globalThis.document.querySelectorAll("canvas")) {
          if (!canvas.width || !canvas.height) continue;
          const ctx = canvas.getContext("2d");
          if (!ctx) continue;
          const col = ctx.getImageData(canvas.width >> 1, 0, 1, canvas.height).data;
          for (let y = 0; y < canvas.height * 0.85 - 4; y++)
            if (col[y * 4] === 140 && col[y * 4 + 1] === 206 && col[y * 4 + 2] === 195)
              return { width: canvas.width, height: canvas.height, top: y };
        }
      });
      if (value) samples.push(value);
    }
    await new Promise((r) => setTimeout(r, 100));
  }
  assert.ok(samples.length >= 2, "Missing disk raster");
  const first = samples[0],
    last = samples.at(-1),
    scale = Math.min(last.width, last.height) / 6;
  assert.ok(last.top - first.top > scale, "Disk did not fall");
  const expected = last.height * 0.85 - (0.299 + 0.3) * scale;
  assert.ok(Math.abs(last.top - expected) < 2, "Incorrect resting height");
  assert.deepEqual(errors, []);
  console.log(
    JSON.stringify(
      {
        browser: browser.version(),
        scenes: comparisons,
        first,
        last,
        expectedRestingTop: expected,
        samples: samples.length,
      },
      null,
      2,
    ),
  );
} finally {
  await browser.close();
}
