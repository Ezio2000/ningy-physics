import wabt from "wabt";
import { readFile, writeFile } from "node:fs/promises";
import { format, resolveConfig } from "prettier";
const compiler = await wabt(),
  root = "packages/compute/src/backend/wasm",
  output = root + "/modules.ts";
let source = "// Generated from scalar.wat and simd.wat by tools/codegen/wasm.mjs.\n";
for (const name of ["scalar", "simd"]) {
  const file = name + ".wat",
    module = compiler.parseWat(file, await readFile(root + "/" + file, "utf8"), { simd: true });
  try {
    module.resolveNames();
    module.validate({ simd: true });
    const { buffer } = module.toBinary({ write_debug_names: false });
    source += "export const " + name + "Module=new Uint8Array([" + [...buffer].join(",") + "]);\n";
  } finally {
    module.destroy();
  }
}
source = await format(source, { ...(await resolveConfig(output)), parser: "typescript" });
if (process.argv.includes("--check")) {
  if ((await readFile(output, "utf8")) !== source)
    throw new Error("WASM kernel bytes differ from their authored WAT");
} else await writeFile(output, source);
