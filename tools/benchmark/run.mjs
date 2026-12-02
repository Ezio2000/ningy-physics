import { environment } from "./sample.mjs";
import { benchmarkEcs } from "../../benchmarks/ecs/query.mjs";

const full = process.argv.includes("--full");
const counts = full ? [1000, 10000, 100000, 1000000] : [1000, 10000];
const results = counts.map(benchmarkEcs);
console.log(JSON.stringify({ environment: environment(), units: "ms", results }, null, 2));
