// Mini-game smoke test: runs the shared scenarios and compares them with the
// reference fingerprints Node computed at build time (__NINGY_EXPECTED__),
// then draws PASS / FAIL on the game canvas and logs it. Hosts: WeChat (wx)
// and Douyin (tt) mini-games; any other host only logs.
/* global wx, tt, __NINGY_EXPECTED__ */
import { runScenarios } from "../browser/scenarios.js";

const host = typeof wx !== "undefined" ? wx : typeof tt !== "undefined" ? tt : undefined;
const expected = __NINGY_EXPECTED__;

function draw(lines, isPass) {
  if (host === undefined) return;
  const canvas = host.createCanvas();
  const context = canvas.getContext("2d");
  context.fillStyle = isPass ? "#e8f5e9" : "#ffebee";
  context.fillRect(0, 0, canvas.width, canvas.height);
  context.fillStyle = "#000000";
  context.font = "16px sans-serif";
  lines.forEach((line, i) => context.fillText(line, 12, 40 + i * 24));
}

function verdict(actual, reference) {
  if (actual === "unsupported") return "skipped";
  return actual === reference ? "PASS" : "FAIL";
}

function report(lines, isPass) {
  console.log(lines.join("\n"));
  draw(lines, isPass);
  globalThis.__ningySmoke = { lines, isPass };
}

runScenarios(undefined).then(
  (r) => {
    const strict = Object.keys(expected.math).filter((name) => name.startsWith("strict."));
    const checks = [
      ["3D world", verdict(r.world3, expected.world3)],
      ["2D world", verdict(r.world2, expected.world2)],
      ["snapshot continues", r.snapshotContinuesExactly ? "PASS" : "FAIL"],
      ["fluid scalar", verdict(r.fluid.scalar, expected.fluid.scalar)],
      ["fluid wasm", verdict(r.fluid.wasm, expected.fluid.wasm)],
      ["fluid wasm-simd", verdict(r.fluid["wasm-simd"], expected.fluid["wasm-simd"])],
      ["fluid workers", verdict(r.fluid["wasm-workers"], expected.fluid["wasm-workers"])],
      [
        "StrictMath",
        strict.every((name) => r.math[name] === expected.math[name]) ? "PASS" : "FAIL",
      ],
    ];
    const isPass = checks.every(([, v]) => v !== "FAIL");
    report(
      [
        "Ningy Physics smoke test",
        ...checks.map(([name, v]) => `${name}: ${v}`),
        `wasm ${r.features.wasm} simd ${r.features.simd} shared ${r.features.sharedMemory}`,
        `overall: ${isPass ? "PASS" : "FAIL"}`,
      ],
      isPass,
    );
  },
  (error) =>
    report(["Ningy Physics smoke test", `error: ${error?.name}: ${error?.message}`], false),
);
