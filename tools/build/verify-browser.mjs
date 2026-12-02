import { spawn } from "node:child_process";
import { createServer } from "node:http";
import { mkdtemp, readFile, readdir, rm } from "node:fs/promises";
import { join } from "node:path";
import { tmpdir } from "node:os";
import { once } from "node:events";

const executable =
  process.env.CHROME_BIN ??
  (process.platform === "darwin"
    ? "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
    : "google-chrome");
const imports = {};
for (const name of await readdir("packages")) {
  const manifest = JSON.parse(await readFile("packages/" + name + "/package.json", "utf8"));
  for (const [sub, path] of Object.entries(manifest.exports)) {
    imports[manifest.name + (sub === "." ? "" : sub.slice(1))] =
      "/packages/" + name + "/" + path.import.slice(2);
  }
}
const html = `<!doctype html><meta charset="utf-8"><body>pending<script type="importmap">${JSON.stringify({ imports })}</script><script type="module">
import {createWorld3D,halfSpace3D,sphere} from "@ningy/physics";
import {createWorld2D,circle} from "@ningy/physics/d2";
const world=createWorld3D();world.createBody({type:"static",shape:halfSpace3D([0,1,0])});
const b=world.createBody({position:[0,5,0],shape:sphere(.5)});
for(let i=0;i<120;i++)world.step();
const flat=createWorld2D();flat.createBody({shape:circle(1)});flat.step();
document.body.textContent=Math.abs(world.getBody(b).position[1]-.5)<.002&&world.contactCount===1&&flat.stepCount===1?"simulation-passed":"simulation-failed";
</script>`;
const server = createServer(async (req, res) => {
  if (req.url === "/") {
    res.writeHead(200, { "content-type": "text/html" });
    res.end(html);
    return;
  }
  if (!/^\/packages\/[a-z-]+\/dist\/(?:[a-z0-9-]+\/)*[a-z0-9-]+\.js$/.test(req.url)) {
    res.writeHead(404).end();
    return;
  }
  try {
    const source = await readFile("." + req.url);
    res.writeHead(200, { "content-type": "text/javascript" });
    res.end(source);
  } catch {
    res.writeHead(404).end();
  }
});
server.listen(0, "127.0.0.1");
await once(server, "listening");
const profile = await mkdtemp(join(tmpdir(), "ningy-chromium-"));
try {
  const child = spawn(
    executable,
    [
      "--headless",
      "--disable-gpu",
      "--disable-background-networking",
      "--no-first-run",
      "--user-data-dir=" + profile,
      "--dump-dom",
      "http://127.0.0.1:" + server.address().port + "/",
    ],
    { stdio: ["ignore", "pipe", "pipe"], timeout: 30000 },
  );
  let dom = "",
    errors = "";
  child.stdout.on("data", (s) => {
    dom += s;
  });
  child.stderr.on("data", (s) => {
    errors += s;
  });
  const [code] = await once(child, "close");
  if (code !== 0 || !dom.includes("<body>simulation-passed</body>"))
    throw new Error("Browser simulation failed: " + dom + " " + errors);
  console.log("Headless Chromium loaded native ESM and ran both worlds.");
} finally {
  server.close();
  await rm(profile, { recursive: true, force: true, maxRetries: 3, retryDelay: 100 });
}
