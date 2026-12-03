import type { WorkerSpawner } from "@ningy/physics-compute";

/** Runs the shared smoke scenarios; `spawn` creates workers on this host. */
export function runScenarios(spawn: WorkerSpawner): Promise<Record<string, unknown>>;
