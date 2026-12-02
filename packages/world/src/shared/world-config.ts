import { computeParameters } from "@ningy/physics-compute";
import { sleepParameters } from "./islands.js";
import { hasOwnKey } from "@ningy/physics-core";
import {
  Configuration,
  PresetRegistry,
  numberParameter,
  vectorParameter,
  type Parameter,
  type Patch,
  type Values,
} from "@ningy/physics-config";
import { solverParameters, type SolverSettings } from "@ningy/physics-solver";
import { ccdParameters } from "@ningy/physics-collision";

const stepParameters = {
  ...ccdParameters,
  computeBackend: computeParameters.computeBackend,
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
  substeps: numberParameter(1, 1, 256, { description: "Integration substeps per tick" }, "integer"),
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
};
type WorldSchema<V extends readonly number[]> = typeof stepParameters &
  typeof solverParameters & { gravity: Parameter<V> };
export type WorldOptions<V extends readonly number[]> = Partial<Values<typeof stepParameters>> & {
  readonly gravity?: V;
  readonly solver?: Partial<SolverSettings>;
};
export type WorldSettings<V extends readonly number[]> = Values<WorldSchema<V>>;
export type WorldPreset = "default" | "balanced" | "high-precision" | "mobile";
function makeLayers<S extends WorldSchema<readonly number[]>>(schema: S) {
  const preset = new Configuration(schema, "preset"),
    world = preset.child("world"),
    solver = world.child("system");
  return { preset, world, solver };
}

/** Owns preset, world and solver layers. A fixed tick borrows one immutable resolved value. */
export class WorldConfiguration<V extends readonly number[]> {
  readonly schema: WorldSchema<V>;
  private readonly presets: PresetRegistry<WorldSchema<V>>;
  private layers: ReturnType<typeof makeLayers<WorldSchema<V>>>;
  constructor(
    private readonly defaultGravity: V,
    options: WorldOptions<V> = {},
  ) {
    this.schema = {
      ...stepParameters,
      ...solverParameters,
      gravity: vectorParameter(defaultGravity, { description: "World gravity", unit: "m/s²" }),
    };
    this.layers = makeLayers(this.schema);
    this.presets = new PresetRegistry(this.schema);
    this.presets.register("default", {});
    this.presets.register("balanced", {
      substeps: 1,
      velocityIterations: 8,
      positionIterations: 4,
    });
    this.presets.register("high-precision", {
      substeps: 2,
      velocityIterations: 16,
      positionIterations: 8,
    });
    this.presets.register("mobile", { substeps: 1, velocityIterations: 4, positionIterations: 2 });
    this.update(options);
  }
  decodeSettings(input: unknown): WorldSettings<V> {
    if (
      typeof input !== "object" ||
      input === null ||
      Object.keys(input).length !== Object.keys(this.schema).length
    )
      throw new TypeError("Incomplete resolved settings");
    const layer = new Configuration(this.schema, "world");
    layer.restore({ version: 1, scope: "world", overrides: input });
    return layer.resolve();
  }
  resolve(): WorldSettings<V> {
    return this.layers.solver.resolve();
  }
  update(options: WorldOptions<V>): void {
    const { solver, ...world } = options;
    for (const key of Object.keys(world))
      if (key !== "gravity" && !hasOwnKey(stepParameters, key))
        throw new Error("Unknown world parameter " + key);
    if (solver !== undefined) this.checkSolver(solver);
    this.layers.world.update({ ...world, ...solver } as Patch<WorldSchema<V>>);
  }
  configureSystem(system: "solver", patch: Partial<SolverSettings>): void {
    if (system !== "solver") throw new Error("Unknown configurable system " + system);
    this.checkSolver(patch);
    this.layers.solver.update(patch);
  }
  applyPreset(name: WorldPreset): void {
    this.layers.preset.replace(this.presets.compose(name));
  }
  get presetName(): WorldPreset | "custom" {
    const selected = this.layers.preset.snapshot().overrides;
    for (const name of ["default", "balanced", "high-precision", "mobile"] as const) {
      const builtin = this.presets.compose(name),
        keys = Object.keys(builtin) as (keyof WorldSchema<V>)[];
      if (
        keys.length === Object.keys(selected).length &&
        keys.every((key) => selected[key] === builtin[key])
      )
        return name;
    }
    return "custom";
  }
  resetWorld(...keys: (keyof WorldSchema<V> & string)[]): void {
    this.layers.world.reset(...keys);
  }
  resetSolver(...keys: (keyof SolverSettings)[]): void {
    this.layers.solver.reset(...keys);
  }
  snapshot() {
    const { preset, world, solver } = this.layers;
    return {
      version: 1,
      dimension: this.defaultGravity.length,
      preset: preset.snapshot(),
      world: world.snapshot(),
      solver: solver.snapshot(),
    };
  }
  restore(input: unknown): void {
    if (
      typeof input !== "object" ||
      input === null ||
      !("version" in input) ||
      input.version !== 1 ||
      !("dimension" in input) ||
      input.dimension !== this.defaultGravity.length ||
      !("preset" in input) ||
      !("world" in input) ||
      !("solver" in input)
    )
      throw new TypeError("Incompatible world configuration");
    const candidate = makeLayers(this.schema);
    candidate.preset.restore(input.preset);
    candidate.world.restore(input.world);
    candidate.solver.restore(input.solver);
    this.checkSolver(candidate.solver.snapshot().overrides);
    this.layers = candidate;
  }
  private checkSolver(patch: object): void {
    if (typeof patch !== "object" || patch === null || Array.isArray(patch))
      throw new TypeError("Expected solver parameters");
    for (const key of Object.keys(patch))
      if (!hasOwnKey(solverParameters, key)) throw new Error("Unknown solver parameter " + key);
  }
}
