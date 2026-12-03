import globals from "globals";

/** Numerical fixtures also ship in the browser and mini-game validation projects. */
export const hostEnvironments = [
  {
    files: [
      "tools/**/*.mjs",
      "benchmarks/**/*.mjs",
      "examples/**/*.mjs",
      "apps/sandbox/src/**/*.mjs",
      "apps/**/vite.config.mjs",
      "configs/eslint/**/*.mjs",
      "eslint.config.mjs",
      "vitest.config.ts",
    ],
    languageOptions: { globals: globals.node },
  },
  {
    files: ["tests/fixtures/mini-game-acceptance.mjs"],
    languageOptions: { globals: { console: "readonly" } },
  },
];
