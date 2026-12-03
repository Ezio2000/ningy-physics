import { serveEngine } from "./engine-server.mjs";
import { launchChromium } from "./chromium.mjs";
const server = await serveEngine(
  'import {createWorld3D,halfSpace3D,sphere} from "@ningy/physics";\nimport {createWorld2D,circle} from "@ningy/physics/d2";\nconst world=createWorld3D({computeBackend:"wasm-simd"});world.createBody({type:"static",shape:halfSpace3D([0,1,0])});\nconst b=world.createBody({position:[0,5,0],shape:sphere(.5)});\nfor(let i=0;i<120;i++)world.step();\nconst flat=createWorld2D();flat.createBody({shape:circle(1)});flat.step();\ndocument.body.textContent=Math.abs(world.getBody(b).position[1]-.5)<.002&&world.contactCount===1&&flat.stepCount===1?"simulation-passed":"simulation-failed";\n',
);
let browser;
try {
  browser = await launchChromium();
  const page = await browser.newPage();
  await page.goto(server.url);
  await page.getByText("simulation-passed", { exact: true }).waitFor();
  console.log(
    "Chromium " + browser.version() + " loaded native ESM and ran both worlds including WASM SIMD.",
  );
} finally {
  await browser?.close();
  await server.close();
}
