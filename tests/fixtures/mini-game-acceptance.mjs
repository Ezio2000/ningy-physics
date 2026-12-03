import { runtimeScenes } from "./runtime-scenes.mjs";

// A short, tagged console receipt is readable from a device or its developer tool.
const results = runtimeScenes(),
  summary = {};
for (const [name, scene] of Object.entries(results)) {
  if (scene.hash !== scene.resumedHash || !scene.values.every(Number.isFinite))
    throw new Error("Mini-game replay failed: " + name);
  summary[name] = { hash: scene.hash, resumedHash: scene.resumedHash, values: scene.values };
}
console.info("NINGY_ACCEPTANCE " + JSON.stringify(summary));
