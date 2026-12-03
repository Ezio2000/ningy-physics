import { type Entity, ValidationError } from "@ningy/physics-core";
import type { ConfigurationDocument, ParameterChange } from "@ningy/physics-config";
import type { ContactManagerState, TreeBroadPhaseState } from "@ningy/physics-collision";
import type { SchedulerState, WorldState } from "@ningy/physics-ecs";

export const WORLD_STATE_FORMAT = "ningy-physics-world";
export const WORLD_STATE_VERSION = 2;

/**
 * Complete simulation state of a physics world (memento), as returned by
 * `saveState`. Loading it into a world of the same dimension, with the
 * same registered components, state extensions, force fields and pipeline
 * stages, makes every later step produce bit-identical results.
 *
 * It holds plain data and shape references; encode it with
 * `encodeWorldState` to store or send it.
 */
export interface PhysicsWorldState {
  readonly format: typeof WORLD_STATE_FORMAT;
  readonly version: typeof WORLD_STATE_VERSION;
  readonly dimension: 2 | 3;
  /** Entities, body / collider / joint stores, other components, events, tick. */
  readonly ecs: WorldState;
  /** Last run tick of each pipeline stage, the change-detection boundaries. */
  readonly pipeline: SchedulerState;
  readonly configuration: ConfigurationDocument;
  /** Configuration changes committed since the last step, applied at the next one. */
  readonly pendingChanges: readonly ParameterChange[];
  readonly broadPhase: TreeBroadPhaseState;
  readonly contacts: ContactManagerState;
  /** Fixed-step accumulator (fraction of a step). */
  readonly accumulator: number;
  /** Statistics of the last step (`stepTime` is not kept). */
  readonly statistics: Readonly<Record<string, number>>;
  /** Colliders of each body in creation order (it fixes mass summation order). */
  readonly bodyColliders: readonly (readonly [Entity, readonly Entity[]])[];
  readonly bodyJoints: readonly (readonly [Entity, readonly Entity[]])[];
  readonly bodyGroups: readonly (readonly [Entity, string])[];
  /** State of registered extensions (e.g. particle systems), by name. */
  readonly extensions: readonly { readonly name: string; readonly state: unknown }[];
}

/**
 * State of a world extension that runs as a pipeline stage and keeps its
 * own simulation data (for example a particle system).
 */
export interface WorldStateExtension {
  saveState(): unknown;
  /** Replaces the extension's state; `state` may come from untrusted data. */
  loadState(state: unknown): void;
}

/** States created by `saveState` in this process; loading them skips the backup and checks. */
const TRUSTED = new WeakSet<object>();

export function markTrusted(state: PhysicsWorldState): PhysicsWorldState {
  TRUSTED.add(state);
  return state;
}

export function isTrusted(state: object): boolean {
  return TRUSTED.has(state);
}

/** Checks the top-level shape of untrusted world state; deeper checks happen while loading. */
export function checkWorldStateHeader(state: unknown, dimension: 2 | 3): PhysicsWorldState {
  const invalid = (reason: string) => new ValidationError("state", reason);
  if (typeof state !== "object" || state === null) throw invalid("expected an object");
  const s = state as Record<string, unknown>;
  if (s.format !== WORLD_STATE_FORMAT) throw invalid("not a physics world state");
  if (s.version !== WORLD_STATE_VERSION) {
    throw invalid(`unsupported world state version ${String(s.version)}`);
  }
  if (s.dimension !== dimension) {
    throw invalid(
      `state of a ${String(s.dimension)}D world cannot load into a ${dimension}D world`,
    );
  }
  for (const key of [
    "pipeline",
    "bodyColliders",
    "bodyJoints",
    "bodyGroups",
    "extensions",
    "pendingChanges",
  ]) {
    if (!Array.isArray(s[key])) throw invalid(`${key} must be a list`);
  }
  for (const key of ["ecs", "configuration", "broadPhase", "contacts", "statistics"]) {
    if (typeof s[key] !== "object" || s[key] === null) throw invalid(`${key} must be an object`);
  }
  if (typeof s.accumulator !== "number") throw invalid("accumulator must be a number");
  return state as PhysicsWorldState;
}
