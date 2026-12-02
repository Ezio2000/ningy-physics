import { defineConfig } from "vite";
// Browser SharedArrayBuffer requires an isolated document and subresources.
const headers = {
  "Cross-Origin-Opener-Policy": "same-origin",
  "Cross-Origin-Embedder-Policy": "require-corp",
};
export default defineConfig({
  server: { headers },
  preview: { headers },
  worker: { format: "es" },
});
