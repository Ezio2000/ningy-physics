import { readFileSync } from "node:fs";
import { parseArgs } from "node:util";
import { runtimeScenes } from "../../tests/fixtures/runtime-scenes.mjs";
import { compareRuntime } from "./compare-runtime.mjs";

const { positionals, values } = parseArgs({
  allowPositionals: true,
  options: { host: { type: "string", default: "mini-game" } },
});
if (positionals.length > 1) throw new Error("Supply one device console log, or pipe it on stdin");
const file = positionals[0],
  source = readFileSync(!file || file === "-" ? 0 : file, "utf8").trim();
const tag = "NINGY_ACCEPTANCE ",
  records = source.split(/\r?\n/).filter((line) => line.includes(tag));
const payload = records.length
  ? records.at(-1).slice(records.at(-1).indexOf(tag) + tag.length)
  : source;
const scenes = JSON.parse(payload.trim()),
  results = compareRuntime(values.host, scenes, runtimeScenes());
console.log(JSON.stringify({ runtime: values.host, scenes: results }, null, 2));
