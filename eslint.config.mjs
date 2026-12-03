import js from "@eslint/js";
import tseslint from "typescript-eslint";
import globals from "globals";

export default tseslint.config(
  {
    ignores: [
      "**/dist/**",
      "**/.cache/**",
      "**/node_modules/**",
      "coverage/**",
      "tools/minigame/*/ningy-smoke.js",
    ],
  },
  js.configs.recommended,
  ...tseslint.configs.recommended,
  { files: ["**/*.{mjs,js}", "vitest.config.ts"], languageOptions: { globals: globals.node } },
  {
    // Mini-game entry files are CommonJS scripts loaded by the platform.
    files: ["tools/minigame/*/game.js"],
    languageOptions: { sourceType: "commonjs" },
    rules: { "@typescript-eslint/no-require-imports": "off" },
  },
  {
    // Rest siblings are the idiomatic way to omit properties from an object.
    rules: { "@typescript-eslint/no-unused-vars": ["error", { ignoreRestSiblings: true }] },
  },
);
