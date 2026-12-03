import { readFileSync, readdirSync, existsSync } from "node:fs";
import { join } from "node:path";
import ts from "typescript";
import { expect, it } from "vitest";
interface Manifest {
  name: string;
  dependencies?: Record<string, string>;
  exports: Record<string, { types: string; import: string }>;
}
const dirs = readdirSync("packages");
function manifest(dir: string): Manifest {
  return JSON.parse(readFileSync(join("packages", dir, "package.json"), "utf8"));
}
it.each(dirs)(
  "%s declares exactly its direct runtime and type imports, references and built exports",
  (dir) => {
    const root = join("packages", dir),
      pkg = manifest(dir),
      imports = new Set<string>();
    for (const file of readdirSync(join(root, "src"), { recursive: true, encoding: "utf8" })) {
      if (!file.endsWith(".ts")) continue;
      const source = readFileSync(join(root, "src", file), "utf8");
      for (const dep of ts.preProcessFile(source, true, true).importedFiles)
        if (!dep.fileName.startsWith(".")) imports.add(dep.fileName);
    }
    const deps = Object.keys(pkg.dependencies ?? {}).sort();
    expect([...imports].sort()).toEqual(deps);
    for (const dep of deps) {
      expect(dep).toMatch(/^@ningy\/physics-/);
      expect(pkg.dependencies?.[dep]).toBe("workspace:*");
    }
    const config = JSON.parse(readFileSync(join(root, "tsconfig.build.json"), "utf8")) as {
      references: { path: string }[];
    };
    expect(config.references.map((ref) => manifest(ref.path.split("/")[1]!).name).sort()).toEqual(
      deps,
    );
    for (const entry of Object.values(pkg.exports)) {
      expect(existsSync(join(root, entry.import))).toBe(true);
      expect(existsSync(join(root, entry.types))).toBe(true);
    }
  },
);
