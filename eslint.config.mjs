import js from "@eslint/js";
import tseslint from "typescript-eslint";
import { hostEnvironments } from "./configs/eslint/environments.mjs";

export default tseslint.config(
  { ignores: ["**/dist/**", "**/.cache/**", "**/node_modules/**", "coverage/**", "artifacts/**"] },
  js.configs.recommended,
  ...tseslint.configs.recommended,
  ...hostEnvironments,
);
