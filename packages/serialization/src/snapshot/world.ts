import { computeParameters } from "@ningy/physics-compute";
import { ccdParameters, collisionParameters } from "@ningy/physics-collision";
import { advancedSolverParameters } from "@ningy/physics-solver";
import { stateRecord, copyStateValue, type StateValue } from "@ningy/physics-core";
import {
  sleepParameters,
  environmentParameters,
  storageParameters,
  PhysicsWorld2D,
  PhysicsWorld3D,
  type RigidWorldSnapshot,
} from "@ningy/physics-world";
import type { Configuration, Schema } from "@ningy/physics-config";
import { encodeBinary, decodeBinary } from "../codec/binary.js";
import { encodeJson, decodeJson } from "../codec/json.js";
export type RigidWorld = PhysicsWorld2D | PhysicsWorld3D;
export type Archive = Uint8Array | string;
export class MigrationRegistry {
  private readonly migrations = new Map<number, (data: StateValue) => StateValue>();
  register(version: number, migrate: (value: StateValue) => StateValue): void {
    if (!Number.isSafeInteger(version) || version < 0 || this.migrations.has(version))
      throw new RangeError("Invalid or duplicate source version");
    this.migrations.set(version, migrate);
  }
  upgrade(value: StateValue, target: number): StateValue {
    let current = copyStateValue(value);
    const format = stateRecord(current).format;
    while (true) {
      const version = stateRecord(current).version;
      if (version === target) return current;
      if (typeof version !== "number" || !Number.isSafeInteger(version) || version >= target)
        throw new Error("Unsupported state schema version");
      const migrate = this.migrations.get(version);
      if (!migrate) throw new Error("Missing migration from version " + version);
      current = migrate(current);
      const after = stateRecord(current);
      if (after.version !== version + 1 || after.format !== format)
        throw new Error("Migration must retain format and advance one version");
    }
  }
}
export interface RestoreOptions {
  readonly migrations?: MigrationRegistry;
  readonly algorithms2D?: Parameters<typeof PhysicsWorld2D.fromSnapshot>[1];
  readonly algorithms3D?: Parameters<typeof PhysicsWorld3D.fromSnapshot>[1];
  readonly extensions2D?: Parameters<typeof PhysicsWorld2D.fromSnapshot>[2];
  readonly extensions3D?: Parameters<typeof PhysicsWorld3D.fromSnapshot>[2];
}
export function saveWorld(world: RigidWorld, format: "json"): string;
export function saveWorld(world: RigidWorld, format?: "binary"): Uint8Array;
export function saveWorld(world: RigidWorld, format: "binary" | "json" = "binary"): Archive {
  return format === "binary" ? encodeBinary(world.snapshot()) : encodeJson(world.snapshot());
}
export function openWorld(archive: Archive, options: RestoreOptions = {}): RigidWorld {
  let data = typeof archive === "string" ? decodeJson(archive) : decodeBinary(archive);
  if (options.migrations) data = options.migrations.upgrade(data, 11);
  else if (stateRecord(data).version === 1) {
    const s = stateRecord(data);
    if (s.format !== "ningy-physics" || !Array.isArray(s.extensions))
      throw new TypeError("Invalid v1 world archive");
    data = copyStateValue({
      ...s,
      version: 2,
      extensions: s.extensions.map((value) => {
        const e = stateRecord(value);
        return { ...e, kind: e.name };
      }),
    });
  }
  if (!options.migrations && stateRecord(data).version === 2) {
    const s = stateRecord(data);
    if (s.format !== "ningy-physics") throw new TypeError("Invalid v2 world archive");
    data = copyStateValue({
      ...s,
      version: 3,
      previousSettings:
        s.previousSettings === null
          ? null
          : { computeBackend: "javascript", ...stateRecord(s.previousSettings) },
    });
  }
  if (!options.migrations && stateRecord(data).version === 3) {
    const s = stateRecord(data),
      contacts = stateRecord(s.contacts),
      columns = stateRecord(contacts.columns);
    if (
      s.format !== "ningy-physics" ||
      !Array.isArray(columns.fields) ||
      typeof columns.rows !== "number" ||
      !(columns.bytes instanceof Uint8Array) ||
      !Number.isSafeInteger(columns.rows) ||
      columns.rows < 0 ||
      columns.bytes.length !== columns.fields.length * columns.rows * 8
    )
      throw new TypeError("Invalid v3 contact archive");
    const bytes = new Uint8Array(columns.bytes.length + 16 * columns.rows);
    bytes.set(columns.bytes);
    data = copyStateValue({
      ...s,
      version: 4,
      contacts: {
        ...contacts,
        columns: { ...columns, fields: [...columns.fields, "subshapeA", "subshapeB"], bytes },
      },
    });
  }
  if (!options.migrations && stateRecord(data).version === 4) {
    const s = stateRecord(data);
    if (s.format !== "ningy-physics") throw new TypeError("Invalid v4 world archive");
    data = copyStateValue({
      ...s,
      version: 5,
      solverMetrics: s.solverMetrics ?? {
        slices: 0,
        manifoldBuilds: 0,
        anchorUpdates: 0,
        velocityIterations: 0,
        residual: 0,
        measured: false,
      },
      previousSettings:
        s.previousSettings === null
          ? null
          : {
              ...Object.fromEntries(
                Object.entries(advancedSolverParameters).map(([key, p]) => [key, p.defaultValue]),
              ),
              ...stateRecord(s.previousSettings),
            },
    });
  }
  if (!options.migrations && stateRecord(data).version === 5) {
    const s = stateRecord(data);
    if (s.format !== "ningy-physics") throw new TypeError("Invalid v5 world archive");
    data = copyStateValue({
      ...s,
      version: 6,
      previousSettings:
        s.previousSettings === null
          ? null
          : {
              ...Object.fromEntries(
                Object.entries(collisionParameters).map(([k, p]) => [k, p.defaultValue]),
              ),
              ...stateRecord(s.previousSettings),
            },
    });
  }
  if (!options.migrations && stateRecord(data).version === 6) {
    const s = stateRecord(data);
    if (s.format !== "ningy-physics") throw new TypeError("Invalid v6 world archive");
    data = copyStateValue({
      ...s,
      version: 7,
      trajectory: s.trajectory ?? {
        method: "semi-implicit-euler",
        custom: null,
        fields: [],
        history: [],
      },
      previousSettings:
        s.previousSettings === null
          ? null
          : { integrator: "semi-implicit-euler", ...stateRecord(s.previousSettings) },
    });
  }
  if (!options.migrations && stateRecord(data).version === 7) {
    const s = stateRecord(data);
    if (s.format !== "ningy-physics") throw new TypeError("Invalid v7 world archive");
    data = copyStateValue({
      ...s,
      version: 8,
      motionQualities: s.motionQualities ?? [],
      predictions: s.predictions ?? 0,
      previousSettings:
        s.previousSettings === null
          ? null
          : {
              ...Object.fromEntries(
                Object.entries(ccdParameters).map(([k, p]) => [k, p.defaultValue]),
              ),
              ...stateRecord(s.previousSettings),
            },
    });
  }
  if (!options.migrations && stateRecord(data).version === 8) {
    const s = stateRecord(data);
    if (s.format !== "ningy-physics") throw new TypeError("Invalid v8 world archive");
    data = copyStateValue({
      ...s,
      version: 9,
      previousSettings:
        s.previousSettings === null
          ? null
          : {
              ...Object.fromEntries(
                Object.entries(storageParameters).map(([k, p]) => [k, p.defaultValue]),
              ),
              ...stateRecord(s.previousSettings),
            },
    });
  }
  if (!options.migrations && stateRecord(data).version === 9) {
    const s = stateRecord(data);
    if (s.format !== "ningy-physics") throw new TypeError("Invalid v9 world archive");
    data = copyStateValue({
      ...s,
      version: 10,
      previousSettings:
        s.previousSettings === null
          ? null
          : {
              worldBounds: null,
              ...Object.fromEntries(
                Object.entries({ ...environmentParameters, ...computeParameters }).map(([k, p]) => [
                  k,
                  p.defaultValue,
                ]),
              ),
              ...stateRecord(s.previousSettings),
            },
    });
  }
  if (!options.migrations && stateRecord(data).version === 10) {
    const s = stateRecord(data);
    if (s.format !== "ningy-physics") throw new TypeError("Invalid v10 world archive");
    data = copyStateValue({
      ...s,
      version: 11,
      previousSettings:
        s.previousSettings === null
          ? null
          : {
              ...Object.fromEntries(
                Object.entries({ ...sleepParameters, ...collisionParameters }).map(([k, p]) => [
                  k,
                  p.defaultValue,
                ]),
              ),
              ...stateRecord(s.previousSettings),
            },
    });
  }
  const header = stateRecord(data);
  if (header.dimension === 2)
    return PhysicsWorld2D.fromSnapshot(data, options.algorithms2D, options.extensions2D);
  if (header.dimension === 3)
    return PhysicsWorld3D.fromSnapshot(data, options.algorithms3D, options.extensions3D);
  throw new TypeError("Unknown world dimension");
}
export function saveConfiguration<S extends Schema>(config: Configuration<S>): Uint8Array {
  return encodeBinary(config.snapshot());
}
export function restoreConfiguration<S extends Schema>(
  config: Configuration<S>,
  archive: Archive,
): void {
  config.restore(typeof archive === "string" ? decodeJson(archive) : decodeBinary(archive));
}
export type { RigidWorldSnapshot };
