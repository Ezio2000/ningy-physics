import { withNumericGuides } from "@ningy/physics-config";
import { environmentParameters, boundsParameter, type WorldBounds } from "./environment.js";
import {
  bodyParameters,
  planarMassParameters,
  spatialMassParameters,
} from "@ningy/physics-dynamics";
import { materialParameters, motionParameters } from "@ningy/physics-collision";
import { storageParameters, type WorldStorageSettings } from "./storage.js";
import { integratorParameters } from "@ningy/physics-dynamics";
import { standardScopes } from "./configuration-layers.js";
import { computeParameters } from "@ningy/physics-compute";
import { sleepParameters } from "./islands.js";
import {
  hasOwnKey,
  stateRecord,
  stateArray,
  copyStateValue,
  type StateValue,
} from "@ningy/physics-core";
import {
  Configuration,
  ConfigurationStore,
  ParameterRegistry,
  sameParameterValue,
  type Scope,
  PresetRegistry,
  numberParameter,
  vectorParameter,
  type Parameter,
  type Patch,
  type Values,
} from "@ningy/physics-config";
import { solverParameters, type SolverSettings } from "@ningy/physics-solver";
import { collisionParameters, ccdParameters } from "@ningy/physics-collision";

const stepParameters = withNumericGuides(
  {
    ...integratorParameters,
    ...environmentParameters,
    ...storageParameters,
    ...ccdParameters,
    ...computeParameters,
    ...sleepParameters,
    jointIterations: numberParameter(
      8,
      1,
      256,
      { description: "XPBD distance iterations per substep" },
      "integer",
    ),
    timeStep: numberParameter(1 / 60, 1e-6, 1, {
      description: "Fixed tick duration",
      unit: "s",
      updatePolicy: "next-step",
    }),
    substeps: numberParameter(
      1,
      1,
      256,
      { description: "Integration substeps per tick" },
      "integer",
    ),
    maxStepsPerFrame: numberParameter(
      8,
      1,
      1024,
      { description: "Maximum catch-up ticks per advance" },
      "integer",
    ),
    maxFrameDelta: numberParameter(0.25, 0, 60, {
      description: "Maximum accepted real frame time",
      unit: "s",
    }),
    timeScale: numberParameter(1, 0, 1024, { description: "Simulated seconds per real second" }),
  },
  {
    ccdSlop: [[0, 0.003], [0, 0.02], 0.0001],
    speculativeContactDistance: [[0, 0.12], [0, 0.5], 0.001],
    timeStep: [
      [0.004166666666666667, 0.016666666666666666],
      [0.004166666666666667, 0.03333333333333333],
      0.0004166666666666667,
    ],
    substeps: [[1, 4], [1, 12], 1],
    timeScale: [[0.5, 2], [0, 4], 0.05],
    jointIterations: [[4, 24], [1, 48], 1],
    maxStepsPerFrame: [[2, 12], [1, 32], 1],
    maxFrameDelta: [[0.05, 0.25], [0.01, 1], 0.01],
  },
);

const collisionSchema = { ...collisionParameters, ...ccdParameters };
export type SystemParameters = {
  solver: SolverSettings;
  compute: Values<typeof computeParameters>;
  collision: Values<typeof collisionSchema>;
};
type WorldSchema<V extends readonly number[]> = typeof stepParameters &
  typeof collisionParameters &
  typeof solverParameters & {
    gravity: Parameter<V>;
    worldBounds: Parameter<WorldBounds<V> | null>;
  };
export type WorldOptions<V extends readonly number[]> = Partial<Values<typeof stepParameters>> & {
  readonly worldBounds?: WorldBounds<V> | null;
  readonly frequency?: number;
  readonly compute?: Partial<Values<typeof computeParameters>>;
  readonly memory?: Partial<WorldStorageSettings>;
  readonly gravity?: V;
  readonly solver?: Partial<SolverSettings>;
  readonly collision?: Partial<SystemParameters["collision"]>;
};
export type WorldSettings<V extends readonly number[]> = Values<WorldSchema<V>>;
export type WorldPreset =
  | "default"
  | "balanced"
  | "high-precision"
  | "mobile"
  | "performance"
  | "desktop"
  | "low-memory"
  | "stable-stacking"
  | "high-speed"
  | "large-world"
  | "soft-body"
  | "fluid"
  | "deterministic"
  | "debug"
  | "custom";
export class WorldConfiguration<V extends readonly number[]> {
  readonly schema: WorldSchema<V>;
  readonly parameters: ConfigurationStore<WorldSchema<V>>;
  readonly registry = new ParameterRegistry();
  private presets: PresetRegistry<WorldSchema<V>>;
  private physicalStorage: WorldStorageSettings | undefined;
  bindStorage(value: WorldStorageSettings): void {
    this.physicalStorage = value;
    this.appliedCache = undefined;
  }
  private chosen: string = "default";
  private requestedCache:
    | {
        solver: WorldSettings<V>;
        collision: WorldSettings<V>;
        compute: WorldSettings<V>;
        value: WorldSettings<V>;
      }
    | undefined;
  private appliedCache:
    | {
        solver: WorldSettings<V>;
        collision: WorldSettings<V>;
        compute: WorldSettings<V>;
        value: WorldSettings<V>;
      }
    | undefined;
  constructor(
    private readonly defaultGravity: V,
    options: WorldOptions<V> = {},
  ) {
    this.schema = {
      ...stepParameters,
      ...solverParameters,
      ...collisionParameters,
      worldBounds: boundsParameter<V>(defaultGravity.length),
      gravity: vectorParameter(defaultGravity, { description: "World gravity", unit: "m/s²" }),
    };
    this.registry.register(
      "world",
      { ...stepParameters, gravity: this.schema.gravity, worldBounds: this.schema.worldBounds },
      ["world"],
    );
    this.registry.register(
      "body",
      {
        ...bodyParameters,
        ...(defaultGravity.length === 2 ? planarMassParameters : spatialMassParameters),
      },
      ["body"],
    );
    this.registry.register("motion", motionParameters, ["body"]);
    this.registry.register("material", materialParameters, ["material", "collider"]);
    this.registry.register("compute", computeParameters, ["world", "compute-backend"]);
    this.registry.register("solver", solverParameters, ["world", "system"]);
    this.registry.register("island", sleepParameters, ["island"]);
    this.registry.register("collision", collisionParameters, ["world", "system", "collider"]);
    this.parameters = new ConfigurationStore(this.schema);
    for (const node of standardScopes) this.parameters.define(node);
    this.presets = new PresetRegistry(this.schema);
    const preset = (name: string, patch: Partial<WorldSettings<V>>, parent?: string) =>
      this.presets.register(name, patch as Patch<WorldSchema<V>>, ...(parent ? [parent] : []));
    preset("default", {});
    preset("balanced", { substeps: 1, velocityIterations: 8, positionIterations: 4 });
    preset("high-precision", { substeps: 2, velocityIterations: 16, positionIterations: 8 });
    preset("mobile", { substeps: 1, velocityIterations: 4, positionIterations: 2 });
    preset(
      "performance",
      { broadPhaseStrategy: "static-dynamic", maximumManifoldPoints: 2 },
      "mobile",
    );
    preset("desktop", { broadPhaseStrategy: "dynamic-aabb-tree" }, "balanced");
    preset(
      "low-memory",
      { broadPhaseStrategy: "sweep-and-prune", maximumManifoldPoints: 1, warmStarting: false },
      "mobile",
    );
    preset("stable-stacking", {
      solverStrategy: "tgs",
      temporalSubsteps: 4,
      temporalIterations: 4,
      blockSolving: true,
    });
    preset("high-speed", { ccdMode: "sweep", substeps: 2, toiIterations: 192 });
    preset("large-world", {
      broadPhaseStrategy: "dynamic-aabb-tree",
      fatAabbMargin: 0.2,
      gjkTolerance: 1e-7,
    });
    preset("soft-body", { substeps: 4, jointIterations: 12 });
    preset("fluid", { timeStep: 1 / 120, substeps: 2 });
    preset("deterministic", {
      determinismMode: "ordered",
      computeBackend: "javascript",
      solverStrategy: "pgs",
      broadPhaseStrategy: "sweep-and-prune",
    });
    preset("debug", { sleepingEnabled: false, convergenceThreshold: 1e-7 });
    this.update(options);
    this.parameters.boundary("restart");
  }
  decodeSettings(input: unknown): WorldSettings<V> {
    const s = stateRecord(input);
    if (Object.keys(s).length !== Object.keys(this.schema).length)
      throw new TypeError("Incomplete resolved settings");
    const layer = new Configuration(this.schema, "world");
    layer.replace(s as Patch<WorldSchema<V>>);
    return layer.resolve();
  }
  private settings(applied: boolean): WorldSettings<V> {
    const solver = applied
        ? this.parameters.applied("solver")
        : this.parameters.requested("solver"),
      collision = applied
        ? this.parameters.applied("collision")
        : this.parameters.requested("collision"),
      compute = applied ? this.parameters.applied("compute") : this.parameters.requested("compute"),
      cache = applied ? this.appliedCache : this.requestedCache;
    if (cache?.solver === solver && cache.collision === collision && cache.compute === compute)
      return cache.value;
    const value = Object.freeze({
      ...solver,
      ...(applied ? this.physicalStorage : {}),
      ...Object.fromEntries(
        (Object.keys(computeParameters) as (keyof typeof computeParameters)[]).map((k) => [
          k,
          compute[k],
        ]),
      ),
      ...Object.fromEntries(
        Object.keys(collisionSchema).map((k) => [k, collision[k as keyof WorldSettings<V>]]),
      ),
    }) as WorldSettings<V>;
    const entry = { solver, collision, compute, value };
    if (applied) this.appliedCache = entry;
    else this.requestedCache = entry;
    return value;
  }
  resolve(): WorldSettings<V> {
    return this.settings(false);
  }
  current(): WorldSettings<V> {
    return this.settings(true);
  }
  beginStep(): WorldSettings<V> {
    this.parameters.beginStep();
    return this.settings(true);
  }
  endStep(): void {
    this.parameters.endStep();
  }
  update(options: WorldOptions<V>): void {
    const { solver, collision, memory, compute, frequency, ...world } = options;
    if (frequency !== undefined) {
      if (world.timeStep !== undefined) throw new RangeError("Specify frequency or timeStep");
      if (!Number.isFinite(frequency) || frequency <= 0)
        throw new RangeError("Invalid simulation frequency");
      world.timeStep = 1 / frequency;
    }
    if (compute)
      for (const k of Object.keys(compute))
        if (!hasOwnKey(computeParameters, k))
          throw new RangeError("Unknown compute parameter " + k);
    if (memory)
      for (const k of Object.keys(memory))
        if (!hasOwnKey(storageParameters, k)) throw new RangeError("Unknown memory parameter " + k);
    for (const key of Object.keys(world))
      if (key !== "gravity" && key !== "worldBounds" && !hasOwnKey(stepParameters, key))
        throw new Error("Unknown world parameter " + key);
    if (solver !== undefined) this.checkSystem("solver", solver);
    if (collision !== undefined) this.checkSystem("collision", collision);
    if (Object.keys(world).length || solver || collision || memory || compute)
      this.parameters.update("world", {
        ...world,
        ...memory,
        ...compute,
        ...solver,
        ...collision,
      } as Patch<WorldSchema<V>>);
  }
  configureSystem<K extends keyof SystemParameters>(
    system: K,
    patch: Partial<SystemParameters[K]>,
  ): void {
    this.checkSystem(system, patch);
    this.parameters.update(system, patch as Patch<WorldSchema<V>>);
  }
  private checkSystem(system: keyof SystemParameters, patch: unknown): void {
    const s = stateRecord(patch),
      schema =
        system === "solver"
          ? solverParameters
          : system === "collision"
            ? collisionSchema
            : system === "compute"
              ? computeParameters
              : undefined;
    if (!schema) throw new RangeError("Unknown configurable system");
    for (const k of Object.keys(s))
      if (!hasOwnKey(schema, k)) throw new RangeError("Unknown " + system + " parameter " + k);
  }
  registerPreset(name: string, patch: Patch<WorldSchema<V>>, ...parents: string[]): void {
    this.presets.register(name, patch, ...parents);
  }
  savePreset(name: string): void {
    const settings = this.resolve(),
      overrides: Record<string, unknown> = {};
    for (const [k, p] of Object.entries(this.schema))
      if (!sameParameterValue(settings[k as keyof WorldSettings<V>], p.defaultValue))
        overrides[k] = settings[k as keyof WorldSettings<V>];
    this.registerPreset(name, overrides as Patch<WorldSchema<V>>);
  }
  presetNames(): readonly string[] {
    return this.presets.names();
  }
  applyPreset(...names: string[]): void {
    if (!names.length) throw new RangeError("A preset name is required");
    const values = this.presets.compose(...names);
    this.parameters.transaction([
      {
        scope: "preset",
        reset: Object.keys(this.parameters.overrides("preset")) as (keyof WorldSchema<V> &
          string)[],
        set: values,
      },
    ]);
    this.chosen = names.length === 1 ? names[0]! : "custom";
  }
  get presetName(): string {
    return this.chosen;
  }
  resetWorld(...keys: (keyof WorldSchema<V> & string)[]): void {
    this.parameters.reset("world", ...keys);
  }
  resetSolver(...keys: (keyof SolverSettings)[]): void {
    this.parameters.reset("solver", ...keys);
  }
  resetCollision(...keys: (keyof SystemParameters["collision"])[]): void {
    this.parameters.reset("collision", ...keys);
  }
  snapshot() {
    const layer = (id: string, scope: Scope) => ({
      version: 1 as const,
      scope,
      overrides: this.parameters.overrides(id),
    });
    return {
      version: 2,
      dimension: this.defaultGravity.length,
      preset: layer("preset", "preset"),
      world: layer("world", "world"),
      solver: layer("solver", "system"),
      collision: layer("collision", "system"),
      compute: layer("compute", "system"),
      presetName: this.chosen,
      presets: this.presets.snapshot(),
      scopes: stateArray(stateRecord(this.parameters.snapshot()).scopes)
        .map((v) => stateRecord(v))
        .filter((n) => !standardScopes.some((d) => d.id === n.id))
        .map((n) => ({ ...n, applied: n.requested })),
    };
  }
  restore(input: unknown): void {
    const s = stateRecord(input);
    if ((s.version !== 1 && s.version !== 2) || s.dimension !== this.defaultGravity.length)
      throw new TypeError("Incompatible world configuration");
    const layer = (id: string, scope: Scope) => {
      const l = stateRecord(s[id]);
      if (l.version !== 1 || l.scope !== scope)
        throw new RangeError("Invalid configuration layer " + id);
      const raw = stateRecord(l.overrides);
      if (id === "solver" || id === "collision" || id === "compute") this.checkSystem(id, raw);
      return raw;
    };
    const edits: Record<string, Record<string, unknown>> = {
      engine: {},
      preset: layer("preset", "preset"),
      world: layer("world", "world"),
      solver: layer("solver", "system"),
      collision: s.version === 2 ? layer("collision", "system") : {},
      compute: s.compute === undefined ? {} : layer("compute", "system"),
    };
    const library = this.library(s.presets),
      chosen = this.label(library, s.presetName, edits.preset!);
    // Importing a descriptive preset installs its requested values at one idle boundary.
    const current = stateRecord(this.parameters.snapshot()),
      extra = s.scopes === undefined ? [] : stateArray(s.scopes);
    const scopes = [
      ...standardScopes.map((d) => ({ ...d, requested: edits[d.id]!, applied: edits[d.id]! })),
      ...extra.map((v) => {
        const n = stateRecord(v);
        return { ...n, applied: n.requested };
      }),
    ];
    this.parameters.restore({ ...current, scopes, pending: [] });
    this.presets = library;
    this.chosen = chosen;
  }
  saveRuntime(): StateValue {
    return copyStateValue({
      version: 2,
      dimension: this.defaultGravity.length,
      store: this.parameters.snapshot(),
      presets: this.presets.snapshot(),
      presetName: this.chosen,
    });
  }
  loadRuntime(input: unknown): void {
    const s = stateRecord(input);
    if (!("store" in s)) {
      this.restore(input);
      return;
    }
    if (s.version !== 2 || s.dimension !== this.defaultGravity.length)
      throw new TypeError("Incompatible parameter runtime");
    const saved = stateRecord(s.store),
      scopes = stateArray(saved.scopes).map((x) => stateRecord(x));
    if (!scopes.some((n) => n.id === "compute"))
      scopes.push({
        id: "compute",
        level: "system",
        domain: "compute-backend",
        parent: "world",
        requested: {},
        applied: {},
      });
    for (const d of standardScopes) {
      const n = scopes.find((n) => n.id === d.id);
      if (
        !n ||
        n.level !== d.level ||
        n.domain !== d.domain ||
        n.parent !== ("parent" in d ? d.parent : undefined)
      )
        throw new RangeError("Invalid built-in parameter scope " + d.id);
      if (d.id === "solver" || d.id === "collision" || d.id === "compute") {
        this.checkSystem(d.id, n.requested);
        this.checkSystem(d.id, n.applied);
      }
    }
    const library = this.library(s.presets),
      chosen = this.label(
        library,
        s.presetName,
        stateRecord(scopes.find((n) => n.id === "preset")!.requested),
      );
    this.parameters.restore({ ...saved, scopes });
    this.presets = library;
    this.chosen = chosen;
  }
  private library(input: unknown) {
    if (input === undefined) return this.presets;
    const p = new PresetRegistry(this.schema);
    p.restore(input);
    return p;
  }
  private label(
    p: PresetRegistry<WorldSchema<V>>,
    saved: unknown,
    values: Record<string, unknown>,
  ): string {
    if (saved === "custom" && !p.names().includes("custom")) return "custom";
    if (
      typeof saved === "string" &&
      p.names().includes(saved) &&
      sameParameterValue(p.compose(saved), values)
    )
      return saved;
    return p.names().find((name) => sameParameterValue(p.compose(name), values)) ?? "custom";
  }
}
