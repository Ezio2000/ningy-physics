import {
  integer,
  nonnegative,
  copyStateValue,
  stateRecord,
  stateArray,
  type StateValue,
} from "@ningy/physics-core";
import { World, type ComponentStorage, type WorldSnapshot } from "@ningy/physics-ecs";
import {
  SweepAndPrune,
  createBroadPhase,
  describeBroadPhase,
  type BroadPhaseKind,
  type BroadPhase,
  type ColliderStore,
} from "@ningy/physics-collision";
import { WorldStorage } from "./storage.js";
import { WorldConfiguration, type WorldOptions } from "./world-config.js";
import type { WorldAlgorithms, WorldContactSolver } from "./algorithms.js";
import type { BodyId, Stage } from "./physics-world.js";
export interface StateParticipant {
  readonly name: string;
  capture(): StateValue;
  restore(state: StateValue): void;
}
export interface SavedExtension {
  readonly name: string;
  readonly before?: readonly string[];
  readonly after?: readonly string[];
  readonly kind: string;
  readonly stage: string;
  readonly state: StateValue;
}
export interface PhysicsExtension extends StateParticipant {
  /** Destroying a required body disconnects the extension and its dependent stages. */
  readonly before?: readonly string[];
  readonly after?: readonly string[];
  readonly bodies?: readonly BodyId[];
  readonly dependencies?: readonly string[];
  onDetach?(): void;
  readonly kind?: string;
  readonly stage: Stage;
  step(dt: number): void;
}
export interface WorldRestoration<W> {
  readonly snapshot: unknown;
  readonly restart?: boolean;
  readonly extensions?: (world: W, entries: readonly SavedExtension[]) => void;
}
export interface SolverMetrics {
  readonly slices: number;
  readonly manifoldBuilds: number;
  readonly anchorUpdates: number;
  readonly velocityIterations: number;
  readonly residual: number;
  readonly measured: boolean;
}
function solverMetrics(input: unknown): SolverMetrics {
  const s = stateRecord(input);
  if (typeof s.measured !== "boolean") throw new TypeError("Invalid archived solver metrics");
  return {
    slices: readClock(s, "slices", true),
    manifoldBuilds: readClock(s, "manifoldBuilds", true),
    anchorUpdates: readClock(s, "anchorUpdates", true),
    velocityIterations: readClock(s, "velocityIterations", true),
    residual: readClock(s, "residual"),
    measured: s.measured,
  };
}
export interface RigidWorldSnapshot {
  readonly format: "ningy-physics";
  readonly version: 11;
  readonly bodyGroups?: StateValue;
  readonly massLayers?: StateValue;
  readonly islandSettings?: StateValue;
  readonly materialMass?: readonly (readonly [number, number])[];
  readonly storage?: import("./storage.js").WorldStorageSettings;
  readonly motionQualities: StateValue;
  readonly predictions: number;
  readonly events?: StateValue;
  readonly backend?: StateValue;
  readonly trajectory: StateValue;
  readonly dimension: 2 | 3;
  readonly ecs: WorldSnapshot;
  readonly configuration: StateValue;
  readonly previousSettings: StateValue;
  readonly elapsed: number;
  readonly ticks: number;
  readonly remainder: number;
  readonly previousDt: number;
  readonly impacts: number;
  readonly solverMetrics: SolverMetrics;
  readonly clamped: number;
  readonly contacts: StateValue;
  readonly joints: StateValue;
  readonly algorithms: { readonly name: string; readonly state: StateValue };
  readonly extensions: readonly SavedExtension[];
}
function readClock(s: Record<string, unknown>, key: string, whole = false): number {
  const v = s[key];
  if (typeof v !== "number") throw new TypeError("Invalid saved " + key);
  return whole ? integer(v, 0, Number.MAX_SAFE_INTEGER, key) : nonnegative(v, key);
}
/** Register domain stores against either a fresh ECS registry or its fully restored equivalent. */
export function rigidContext<
  B extends ComponentStorage,
  C extends ColliderStore,
  V extends readonly number[],
>(
  dimension: 2 | 3,
  Body: new (options?: import("@ningy/physics-memory").RealColumnOptions) => B,
  Collider: new (phase?: BroadPhase, options?: import("@ningy/physics-memory").ColumnOptions) => C,
  algorithms: WorldAlgorithms<B>,
  defaultSolver: WorldContactSolver<B>,
  input: unknown,
  gravity: V,
  options: WorldOptions<V>,
  restart = false,
) {
  const raw = input === undefined ? undefined : stateRecord(input);
  if (raw && (raw.format !== "ningy-physics" || raw.version !== 11 || raw.dimension !== dimension))
    throw new TypeError("Incompatible rigid-world snapshot");
  const configuration = new WorldConfiguration(gravity, options);
  if (raw) configuration.loadRuntime(raw.configuration);
  if (restart) configuration.parameters.boundary("restart");
  const memory = new WorldStorage(
    raw?.storage && !restart
      ? (stateRecord(raw.storage) as unknown as import("./storage.js").WorldStorageSettings)
      : configuration.current(),
  );
  configuration.bindStorage(memory.settings);
  const saved = raw ? stateRecord(raw.algorithms) : undefined;
  const archivedKind =
    typeof saved?.name === "string" && saved.name.startsWith("builtin/")
      ? (saved.name.slice(8) as BroadPhaseKind)
      : undefined;
  const phase =
    algorithms.broadPhase ??
    (archivedKind ? createBroadPhase(archivedKind, saved!.state) : new SweepAndPrune());
  const solver = algorithms.solveContacts ?? defaultSolver;
  const description =
    solver === defaultSolver && !algorithms.collisionHooks && !algorithms.dispatch
      ? describeBroadPhase(phase)
      : undefined;
  const builtin = description ? "builtin/" + description.kind : undefined;
  const name = algorithms.state?.name ?? builtin;
  if (algorithms.state && (!name || name.startsWith("builtin/")))
    throw new Error("Invalid custom algorithms state name");
  if (saved && (!name || saved.name !== name))
    throw new Error("Snapshot requires matching world algorithms");
  let bodies!: B, colliders!: C;
  const register = (ecs: World) => {
    ecs.reserveEntities(memory.settings.initialEntityCapacity);
    bodies = ecs.register(Body, memory.columns(memory.settings.initialBodyCapacity));
    colliders = ecs.register(
      Collider,
      phase,
      memory.columns(memory.settings.initialColliderCapacity),
    );
    colliders.dispatch = algorithms.dispatch;
    if (algorithms.collisionHooks) {
      colliders.hooks = algorithms.collisionHooks;
      colliders.materials.mixer = algorithms.collisionHooks.material;
    }
  };
  let ecs: World;
  if (raw) ecs = World.fromSnapshot(raw.ecs, register);
  else {
    ecs = new World();
    register(ecs);
  }
  if (ecs.size !== bodies.index.size) throw new RangeError("Saved entity missing a rigid body");
  const algorithmState = name
    ? {
        name,
        capture: () => (algorithms.state ? algorithms.state.capture() : description!.options),
        restore: (value: StateValue) => {
          if (algorithms.state) algorithms.state.restore(value);
          else {
            const normalized = describeBroadPhase(createBroadPhase(description!.kind, value));
            if (JSON.stringify(normalized) !== JSON.stringify(description))
              throw new Error("Broad phase parameters do not match archive");
          }
        },
      }
    : undefined;
  return { ecs, bodies, colliders, solver, raw, algorithmState, configuration, memory };
}
export function decodeRuntime(s: Record<string, unknown>) {
  return {
    elapsed: readClock(s, "elapsed"),
    ticks: readClock(s, "ticks", true),
    remainder: readClock(s, "remainder"),
    previousDt: readClock(s, "previousDt"),
    predictions: readClock(s, "predictions", true),
    impacts: readClock(s, "impacts", true),
    solverMetrics: solverMetrics(s.solverMetrics),
    clamped: readClock(s, "clamped"),
    contacts: copyStateValue(s.contacts),
    joints: copyStateValue(s.joints),
    algorithm: copyStateValue(stateRecord(s.algorithms).state),
    extensions: stateArray(s.extensions).map((entry) => {
      const e = stateRecord(entry);
      if (typeof e.name !== "string" || typeof e.kind !== "string" || typeof e.stage !== "string")
        throw new TypeError("Invalid extension state");
      const refs = (x: unknown) =>
        stateArray(x).map((name) => {
          if (typeof name !== "string" || !name) throw new TypeError("Invalid stage dependency");
          return name;
        });
      return {
        name: e.name,
        kind: e.kind,
        stage: e.stage,
        ...(e.before ? { before: refs(e.before) } : {}),
        ...(e.after ? { after: refs(e.after) } : {}),
        state: copyStateValue(e.state),
      };
    }),
  };
}
