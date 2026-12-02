import { readFile, writeFile } from "node:fs/promises";
import { parseArgs } from "node:util";
import { loadScene, resumeSandbox, simulate, saveSandbox } from "./scene.mjs";
async function stdin() {
  const parts = [];
  for await (const part of process.stdin) parts.push(part);
  return Buffer.concat(parts).toString("utf8");
}
try {
  const { values, positionals } = parseArgs({
    allowPositionals: true,
    options: {
      steps: { type: "string", default: "120" },
      every: { type: "string", default: "30" },
      save: { type: "string" },
      resume: { type: "string" },
      help: { type: "boolean" },
    },
  });
  if (values.help) {
    console.log(
      "Usage: pnpm sandbox [scene.json|-] [--steps 120] [--every 30] [--save archive.json] [--resume archive.json]",
    );
  } else {
    if (positionals.length > 1 || (values.resume && positionals.length))
      throw new RangeError("Choose one scene file or a saved archive");
    const file = values.resume ?? positionals[0] ?? new URL("../scene.json", import.meta.url),
      source = JSON.parse(file === "-" ? await stdin() : await readFile(file, "utf8"));
    const state = values.resume ? resumeSandbox(source) : loadScene(source);
    simulate(state, Number(values.steps), Number(values.every), (entry) =>
      console.log(JSON.stringify(entry)),
    );
    if (values.save) await writeFile(values.save, saveSandbox(state));
  }
} catch (e) {
  console.error(e instanceof Error ? e.message : String(e));
  process.exitCode = 1;
}
