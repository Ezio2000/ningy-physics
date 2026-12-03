import { ContractError, ValidationError } from "@ningy/physics-core";
import { type ConfigurationPatch, PresetRegistry } from "../preset/preset-registry.js";
import type {
  ConfigurationObserver,
  ObjectKey,
  ParameterChange,
} from "../runtime/parameter-change.js";
import type { ParameterRegistry } from "../schema/parameter-registry.js";
import {
  type ParameterMap,
  type ParameterSchema,
  type SchemaPatch,
  type SchemaValues,
  requireParameter,
} from "../schema/parameter-schema.js";
import {
  type OverrideLevel,
  type ParameterDefinition,
  type ParameterValue,
  type ScopeLevel,
  parameterValuesEqual,
} from "../schema/parameter-type.js";

/**
 * Where an override is written, or the resolution path of a lookup. At most
 * one field is set for writes (none means world level); lookups combine them
 * in the fixed order system → group → object.
 */
export interface ScopeTarget {
  readonly system?: string;
  readonly group?: string;
  readonly object?: ObjectKey;
}

/** Serializable configuration state; also used as the snapshot (memento) format. */
export interface ConfigurationDocument {
  readonly format: typeof DOCUMENT_FORMAT;
  readonly formatVersion: 1;
  readonly schemaVersions: Readonly<Record<string, number>>;
  readonly presets: readonly string[];
  readonly world: ConfigurationPatch;
  readonly systems: Readonly<Record<string, ConfigurationPatch>>;
  readonly groups: Readonly<Record<string, ConfigurationPatch>>;
  readonly objects: readonly { readonly key: ObjectKey; readonly values: ConfigurationPatch }[];
}

export const DOCUMENT_FORMAT = "ningy-physics-configuration";

type Layer = Map<string, Map<string, ParameterValue>>;

const DEFAULT_SCOPES: readonly OverrideLevel[] = ["world", "system"];

/**
 * Hierarchical parameter store:
 *
 *   defaults → preset → world → system → group → object
 *
 * Each level holds sparse overrides; resolution applies the levels of a path
 * in that order. All writes go through transactions that validate every
 * value (type, bounds, permitted level, cross-parameter invariants) before
 * the new state becomes visible; a failure rolls the whole transaction back.
 * Committed changes increment `version` and are reported to observers,
 * which is how a running world learns what to re-apply and which caches to
 * rebuild.
 *
 * World-level resolutions are cached per schema and version, so hot code
 * may call `resolve(schema)` every step at the cost of one map lookup.
 */
export class ConfigurationStore {
  private presetNames: readonly string[] = [];
  private readonly presetLayer: Layer = new Map();
  private readonly worldLayer: Layer = new Map();
  private readonly systemLayers = new Map<string, Layer>();
  private readonly groupLayers = new Map<string, Layer>();
  private readonly objectLayers = new Map<ObjectKey, Layer>();
  private readonly observers = new Set<ConfigurationObserver>();
  private readonly cache = new Map<string, { version: number; values: object }>();
  private revision = 0;
  private depth = 0;
  private changes: ParameterChange[] = [];
  private undo: (() => void)[] = [];

  constructor(
    readonly registry: ParameterRegistry,
    readonly presets: PresetRegistry = new PresetRegistry(),
  ) {}

  /** Increases with every committed transaction that changed something. */
  get version(): number {
    return this.revision;
  }

  get activePresets(): readonly string[] {
    return this.presetNames;
  }

  /** Writes overrides at the level named by `target` (world when empty). */
  set<P extends ParameterMap>(
    schema: ParameterSchema<P>,
    patch: SchemaPatch<P>,
    target: ScopeTarget = {},
  ): void {
    this.transaction(() => {
      const [level, key] = levelOf(target);
      for (const [name, value] of Object.entries(patch)) {
        if (value === undefined) continue;
        this.writeChecked(schema, name, value, level, key);
      }
    });
  }

  /**
   * Throws what `set(schema, patch, { object })` would throw for an object
   * without overrides, without writing anything. Lets callers validate the
   * configuration of an object before creating it.
   */
  checkNewObject<P extends ParameterMap>(schema: ParameterSchema<P>, patch: SchemaPatch<P>): void {
    const values: Record<string, ParameterValue> = { ...this.resolve(schema) };
    for (const [key, value] of Object.entries(patch)) {
      if (value === undefined) continue;
      const path = `${schema.id}.${key}`;
      const definition = requireParameter(schema, key, path);
      if (!(definition.scopes ?? DEFAULT_SCOPES).includes("object")) {
        throw new ValidationError(path, "cannot be overridden at the object level");
      }
      values[key] = definition.parse(value, path);
    }
    const message = schema.validate?.(values as SchemaValues<P>);
    if (message !== undefined) throw new ValidationError(schema.id, message);
  }

  /**
   * Removes overrides so values are inherited again. Without `keys` every
   * override of the schema at that level is removed.
   */
  clear<P extends ParameterMap>(
    schema: ParameterSchema<P>,
    keys?: readonly (keyof P & string)[],
    target: ScopeTarget = {},
  ): void {
    this.transaction(() => {
      const [level, levelKey] = levelOf(target);
      const values = this.layerFor(level, levelKey, false)?.get(schema.id);
      if (values === undefined) return;
      for (const name of keys ?? [...values.keys()]) {
        this.write(
          level,
          levelKey,
          schema.id,
          name,
          undefined,
          requireParameter(schema, name, name),
        );
      }
    });
  }

  /**
   * Discards every override of `object` without notifying observers. This is
   * lifecycle cleanup for destroyed objects, not a configuration change.
   */
  dropObject(object: ObjectKey): void {
    if (this.depth > 0) throw new ContractError("Cannot drop objects inside a transaction");
    this.objectLayers.delete(object);
  }

  /** Override stored exactly at `target` (no inheritance), or `undefined`. */
  getOverride(
    schema: ParameterSchema,
    key: string,
    target: ScopeTarget = {},
  ): ParameterValue | undefined {
    const [level, levelKey] = levelOf(target);
    return this.layerFor(level, levelKey, false)?.get(schema.id)?.get(key);
  }

  /** True when any override exists for `object`. */
  hasObjectOverrides(object: ObjectKey): boolean {
    return this.objectLayers.has(object);
  }

  /** Replaces the preset layer by the composition of `names`. */
  applyPreset(names: string | readonly string[]): void {
    const list = typeof names === "string" ? [names] : [...names];
    const patch = this.presets.compose(list);
    this.transaction(() => {
      this.replaceLayer("preset", undefined, patch, "presets");
      const previous = this.presetNames;
      this.presetNames = Object.freeze(list);
      this.undo.push(() => {
        this.presetNames = previous;
      });
    });
  }

  /** Effective values of `schema` along `path`. Frozen; world-level results are cached. */
  resolve<P extends ParameterMap>(
    schema: ParameterSchema<P>,
    path: ScopeTarget = {},
  ): SchemaValues<P> {
    // Cached values are only trusted outside transactions, whose writes are not yet versioned.
    const isCacheable =
      this.depth === 0 &&
      path.system === undefined &&
      path.group === undefined &&
      path.object === undefined;
    if (isCacheable) {
      const cached = this.cache.get(schema.id);
      if (cached !== undefined && cached.version === this.revision)
        return cached.values as SchemaValues<P>;
    }
    const values: Record<string, ParameterValue> = { ...schema.defaults };
    const apply = (layer: Layer | undefined) => {
      const overrides = layer?.get(schema.id);
      if (overrides !== undefined) for (const [key, value] of overrides) values[key] = value;
    };
    apply(this.presetLayer);
    apply(this.worldLayer);
    if (path.system !== undefined) apply(this.systemLayers.get(path.system));
    if (path.group !== undefined) apply(this.groupLayers.get(path.group));
    if (path.object !== undefined) apply(this.objectLayers.get(path.object));
    const result = Object.freeze(values) as SchemaValues<P>;
    if (isCacheable) this.cache.set(schema.id, { version: this.revision, values: result });
    return result;
  }

  /**
   * Runs `body` atomically. Nested calls join the outermost transaction.
   * On success the coalesced changes are validated against schema
   * invariants, committed and reported; on any error every write of the
   * transaction is undone and the error is rethrown.
   */
  transaction<T>(body: () => T): T {
    this.depth++;
    let result: T;
    try {
      result = body();
      if (this.depth === 1) this.validateInvariants();
    } catch (error) {
      if (--this.depth === 0) this.rollback();
      throw error;
    }
    if (--this.depth === 0) this.commit();
    return result;
  }

  /** Registers an observer; returns a function that unregisters it. */
  observe(observer: ConfigurationObserver): () => void {
    this.observers.add(observer);
    return () => this.observers.delete(observer);
  }

  /** Captures the full override state (memento). */
  snapshot(): ConfigurationDocument {
    const toPatch = (layer: Layer): ConfigurationPatch => {
      const patch: Record<string, Record<string, ParameterValue>> = {};
      for (const [schema, values] of layer) {
        if (values.size > 0) patch[schema] = Object.freeze(Object.fromEntries(values));
      }
      return Object.freeze(patch);
    };
    const schemaVersions: Record<string, number> = {};
    for (const schema of this.registry.list()) schemaVersions[schema.id] = schema.version;
    return Object.freeze({
      format: DOCUMENT_FORMAT,
      formatVersion: 1,
      schemaVersions: Object.freeze(schemaVersions),
      presets: this.presetNames,
      world: toPatch(this.worldLayer),
      systems: Object.freeze(mapEntries(this.systemLayers, toPatch)),
      groups: Object.freeze(mapEntries(this.groupLayers, toPatch)),
      objects: Object.freeze(
        [...this.objectLayers].map(([key, layer]) =>
          Object.freeze({ key, values: toPatch(layer) }),
        ),
      ),
    });
  }

  /** Restores a snapshot or loads an untrusted document, replacing all overrides atomically. */
  restore(document: unknown): void {
    const doc = parseDocument(document, this.registry);
    this.transaction(() => {
      this.replaceLayer("preset", undefined, this.presets.compose(doc.presets), "presets");
      const previous = this.presetNames;
      this.presetNames = Object.freeze([...doc.presets]);
      this.undo.push(() => {
        this.presetNames = previous;
      });
      this.replaceLayer("world", undefined, doc.world, "world");
      this.replaceAll("system", this.systemLayers, new Map(Object.entries(doc.systems)), "systems");
      this.replaceAll("group", this.groupLayers, new Map(Object.entries(doc.groups)), "groups");
      this.replaceAll(
        "object",
        this.objectLayers,
        new Map(doc.objects.map((entry) => [entry.key, entry.values])),
        "objects",
      );
    });
  }

  private replaceAll<K extends string | number>(
    level: OverrideLevel,
    layers: Map<K, Layer>,
    next: Map<K, ConfigurationPatch>,
    path: string,
  ): void {
    for (const key of [...layers.keys()]) {
      if (!next.has(key)) this.replaceLayer(level, key, {}, `${path}.${key}`);
    }
    for (const [key, patch] of next) this.replaceLayer(level, key, patch, `${path}.${key}`);
  }

  private replaceLayer(
    level: ScopeLevel,
    levelKey: string | number | undefined,
    patch: ConfigurationPatch,
    path: string,
  ): void {
    const layer = this.layerFor(level, levelKey, false);
    if (layer !== undefined) {
      for (const [schemaId, values] of layer) {
        const schema = this.registry.require(schemaId);
        for (const key of [...values.keys()]) {
          if (patch[schemaId]?.[key] === undefined) {
            this.write(
              level,
              levelKey,
              schemaId,
              key,
              undefined,
              requireParameter(schema, key, key),
            );
          }
        }
      }
    }
    for (const [schemaId, values] of Object.entries(patch)) {
      const schema = this.registry.require(schemaId, `${path}.${schemaId}`);
      for (const [key, value] of Object.entries(values)) {
        this.writeChecked(schema, key, value, level, levelKey, `${path}.${schemaId}.${key}`);
      }
    }
  }

  private writeChecked(
    schema: ParameterSchema,
    key: string,
    value: unknown,
    level: ScopeLevel,
    levelKey: string | number | undefined,
    path = `${schema.id}.${key}`,
  ): void {
    const definition = requireParameter(schema, key, path);
    const permitted = level === "preset" ? "world" : level;
    if (!(definition.scopes ?? DEFAULT_SCOPES).includes(permitted)) {
      throw new ValidationError(path, `cannot be overridden at the ${level} level`);
    }
    this.write(level, levelKey, schema.id, key, definition.parse(value, path), definition);
  }

  private write(
    level: ScopeLevel,
    levelKey: string | number | undefined,
    schemaId: string,
    key: string,
    next: ParameterValue | undefined,
    definition: ParameterDefinition,
  ): void {
    if (this.depth === 0) throw new ContractError("Configuration writes require a transaction");
    const previous = this.layerFor(level, levelKey, false)?.get(schemaId)?.get(key);
    if (parameterValuesEqual(previous, next)) return;
    this.store(level, levelKey, schemaId, key, next);
    this.undo.push(() => this.store(level, levelKey, schemaId, key, previous));
    this.changes.push({
      schema: schemaId,
      key,
      level,
      ...(levelKey === undefined ? {} : { target: levelKey }),
      previous,
      next,
      update: definition.update ?? "next-step",
    });
  }

  /** Sets or (with `undefined`) deletes one override, pruning empty containers. */
  private store(
    level: ScopeLevel,
    levelKey: string | number | undefined,
    schemaId: string,
    key: string,
    value: ParameterValue | undefined,
  ): void {
    if (value !== undefined) {
      const layer = this.layerFor(level, levelKey, true)!;
      let values = layer.get(schemaId);
      if (values === undefined) {
        values = new Map();
        layer.set(schemaId, values);
      }
      values.set(key, value);
      return;
    }
    const layer = this.layerFor(level, levelKey, false);
    const values = layer?.get(schemaId);
    if (layer === undefined || values === undefined) return;
    values.delete(key);
    if (values.size > 0) return;
    layer.delete(schemaId);
    if (layer.size > 0) return;
    if (level === "system") this.systemLayers.delete(levelKey as string);
    else if (level === "group") this.groupLayers.delete(levelKey as string);
    else if (level === "object") this.objectLayers.delete(levelKey as ObjectKey);
  }

  private layerFor(
    level: ScopeLevel,
    key: string | number | undefined,
    create: boolean,
  ): Layer | undefined {
    switch (level) {
      case "preset":
        return this.presetLayer;
      case "world":
        return this.worldLayer;
      case "system":
        return lookup(this.systemLayers, key as string, create);
      case "group":
        return lookup(this.groupLayers, key as string, create);
      case "object":
        return lookup(this.objectLayers, key as ObjectKey, create);
    }
  }

  /**
   * Checks schema invariants for every resolution the transaction changed:
   * each written layer and, for preset or world writes, every system, group
   * and object layer overriding the same schema, since those inherit the new
   * value. Layers without overrides of the schema resolve to the world values
   * and are covered by the world check.
   */
  private validateInvariants(): void {
    const checked = new Set<string>();
    const inheritedChecked = new Set<string>();
    const check = (
      schema: ParameterSchema,
      level: ScopeLevel,
      target: string | number | undefined,
    ): void => {
      const id = `${schema.id}|${scopeId(level === "preset" ? "world" : level, target)}`;
      if (checked.has(id)) return;
      checked.add(id);
      const message = schema.validate!(this.resolve(schema, scopePath(level, target)));
      if (message !== undefined) throw new ValidationError(schema.id, message);
    };
    const checkOverriding = (
      schema: ParameterSchema,
      level: OverrideLevel,
      layers: ReadonlyMap<string | number, Layer>,
    ): void => {
      for (const [key, layer] of layers) if (layer.has(schema.id)) check(schema, level, key);
    };
    for (const change of this.changes) {
      const schema = this.registry.require(change.schema);
      if (schema.validate === undefined) continue;
      check(schema, change.level, change.target);
      if (change.level !== "preset" && change.level !== "world") continue;
      if (inheritedChecked.has(schema.id)) continue;
      inheritedChecked.add(schema.id);
      checkOverriding(schema, "system", this.systemLayers);
      checkOverriding(schema, "group", this.groupLayers);
      checkOverriding(schema, "object", this.objectLayers);
    }
  }

  private rollback(): void {
    for (let i = this.undo.length - 1; i >= 0; i--) this.undo[i]!();
    this.undo = [];
    this.changes = [];
  }

  private commit(): void {
    const changes = coalesce(this.changes);
    this.changes = [];
    this.undo = [];
    if (changes.length === 0) return;
    this.revision++;
    for (const observer of [...this.observers]) observer(changes, this.revision);
  }
}

function levelOf(target: ScopeTarget): [OverrideLevel, string | number | undefined] {
  const set = [target.system, target.group, target.object].filter((v) => v !== undefined).length;
  if (set > 1) throw new ContractError("A write target names exactly one of system, group, object");
  if (target.system !== undefined) return ["system", target.system];
  if (target.group !== undefined) return ["group", target.group];
  if (target.object !== undefined) return ["object", target.object];
  return ["world", undefined];
}

function lookup<K>(layers: Map<K, Layer>, key: K, create: boolean): Layer | undefined {
  let layer = layers.get(key);
  if (layer === undefined && create) {
    layer = new Map();
    layers.set(key, layer);
  }
  return layer;
}

function mapEntries<V, R>(map: Map<string, V>, transform: (value: V) => R): Record<string, R> {
  const result: Record<string, R> = {};
  for (const [key, value] of map) result[key] = transform(value);
  return result;
}

/**
 * Identifies an override layer. The key type is part
 * of the id because object layers keep numeric `1` and string `"1"` distinct.
 */
function scopeId(level: ScopeLevel, target: string | number | undefined): string {
  return `${level}|${typeof target}:${String(target)}`;
}

/** Resolution path of the layer at `level`; the object path skips system and group. */
function scopePath(level: ScopeLevel, target: string | number | undefined): ScopeTarget {
  switch (level) {
    case "preset":
    case "world":
      return {};
    case "system":
      return { system: target as string };
    case "group":
      return { group: target as string };
    case "object":
      return { object: target as ObjectKey };
  }
}

/** Merges repeated writes of one override into a single change and drops no-ops. */
function coalesce(changes: readonly ParameterChange[]): ParameterChange[] {
  const merged = new Map<string, ParameterChange>();
  for (const change of changes) {
    const id = `${scopeId(change.level, change.target)}|${change.schema}|${change.key}`;
    const first = merged.get(id);
    merged.set(id, first === undefined ? change : { ...change, previous: first.previous });
  }
  return [...merged.values()].filter((c) => !parameterValuesEqual(c.previous, c.next));
}

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null && !Array.isArray(value);
}

function parsePatch(value: unknown, path: string): ConfigurationPatch {
  if (!isRecord(value)) throw new ValidationError(path, "expected an object");
  for (const [schema, values] of Object.entries(value)) {
    if (!isRecord(values)) throw new ValidationError(`${path}.${schema}`, "expected an object");
  }
  return value as ConfigurationPatch;
}

/** Structural validation of an untrusted document; values are validated when written. */
function parseDocument(value: unknown, registry: ParameterRegistry): ConfigurationDocument {
  if (!isRecord(value) || value.format !== DOCUMENT_FORMAT) {
    throw new ValidationError("format", `expected a "${DOCUMENT_FORMAT}" document`);
  }
  if (value.formatVersion !== 1) throw new ValidationError("formatVersion", "unsupported version");
  const versions = isRecord(value.schemaVersions) ? value.schemaVersions : {};
  for (const [id, version] of Object.entries(versions)) {
    const schema = registry.get(id);
    if (schema !== undefined && typeof version === "number" && version > schema.version) {
      throw new ValidationError(
        `schemaVersions.${id}`,
        `document version ${version} is newer than ${schema.version}`,
      );
    }
  }
  const presets = value.presets ?? [];
  if (!Array.isArray(presets) || !presets.every((p) => typeof p === "string")) {
    throw new ValidationError("presets", "expected an array of names");
  }
  const sectionMap = (section: unknown, path: string): Record<string, ConfigurationPatch> => {
    if (section === undefined) return {};
    if (!isRecord(section)) throw new ValidationError(path, "expected an object");
    return mapEntries(new Map(Object.entries(section)), (patch) => parsePatch(patch, path));
  };
  const objects = value.objects ?? [];
  if (!Array.isArray(objects)) throw new ValidationError("objects", "expected an array");
  return {
    format: DOCUMENT_FORMAT,
    formatVersion: 1,
    schemaVersions: versions as Record<string, number>,
    presets: presets as string[],
    world: value.world === undefined ? {} : parsePatch(value.world, "world"),
    systems: sectionMap(value.systems, "systems"),
    groups: sectionMap(value.groups, "groups"),
    objects: objects.map((entry, i) => {
      if (!isRecord(entry) || (typeof entry.key !== "string" && typeof entry.key !== "number")) {
        throw new ValidationError(`objects[${i}]`, "expected { key, values }");
      }
      return { key: entry.key, values: parsePatch(entry.values, `objects[${i}].values`) };
    }),
  };
}
