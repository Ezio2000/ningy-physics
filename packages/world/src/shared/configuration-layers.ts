import type { ScopeDefinition } from "@ningy/physics-config";
export const standardScopes: readonly ScopeDefinition[] = [
  { id: "engine", level: "engine", domain: "engine" },
  { id: "preset", level: "preset", domain: "world", parent: "engine" },
  { id: "world", level: "world", domain: "world", parent: "preset" },
  { id: "solver", level: "system", domain: "system", parent: "world" },
  { id: "compute", level: "system", domain: "compute-backend", parent: "world" },
  { id: "collision", level: "system", domain: "system", parent: "world" },
];
