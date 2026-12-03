import {
  copyStateValue,
  stateArray,
  stateRecord,
  type StateValue,
  SparseIndex,
  hasOwnKey,
  integer,
} from "@ningy/physics-core";
import {
  ChunkStorage,
  numericTypes,
  type NumericField,
  type NumericSchema,
  type NumericKind,
} from "@ningy/physics-memory";
type Definitions = Readonly<Record<string, NumericSchema>>;
export type ArchetypeValues<S extends Definitions> = {
  readonly [K in keyof S]?: { readonly [F in keyof S[K]]: number };
};
type BlockFields<S extends Definitions, K extends keyof S> = {
  readonly [C in K]: { readonly [F in keyof S[C]]: NumericField };
};
interface Group {
  signature: string;
  types: readonly string[];
  keys: number[];
  columns: ChunkStorage<NumericSchema>;
  views: object[];
}
interface Location {
  group: Group;
  row: number;
}
function numberFor(kind: NumericKind, input: unknown): number {
  if (typeof input !== "number" || !Number.isFinite(input))
    throw new RangeError("Expected finite numeric component field");
  if (kind === "f64") return input;
  if (kind === "f32") {
    const rounded = Math.fround(input);
    if (!Number.isFinite(rounded)) throw new RangeError("Float32 overflow");
    return rounded;
  }
  const width = numericTypes[kind].BYTES_PER_ELEMENT * 8,
    signed = kind[0] === "i";
  return integer(
    input,
    signed ? -(2 ** (width - 1)) : 0,
    signed ? 2 ** (width - 1) - 1 : 2 ** width - 1,
    "integer component field",
  );
}
/** Numeric components with the same presence signature share chunks. Migration keeps unrelated components and swap-removed keys coherent. */
export class ArchetypeStorage<S extends Definitions> {
  readonly stateKind = "archetypes";
  readonly index = new SparseIndex();
  captureState(): StateValue {
    return {
      schema: copyStateValue(this.schema),
      chunkSize: this.chunkSize,
      version: this.version,
      order: Array.from({ length: this.index.size }, (_, i) => this.index.keyAt(i)),
      groups: [...this.groups.values()].map((g) =>
        g.keys.map((key) => [key, copyStateValue(this.get(key))]),
      ),
    };
  }
  loadState(input: StateValue): void {
    if (this.index.size) throw new Error("Expected a fresh archetype store");
    const data = stateRecord(input);
    if (data.chunkSize !== this.chunkSize) throw new RangeError("Archetype chunk size differs");
    const schema = stateRecord(data.schema);
    if (Object.keys(schema).length !== Object.keys(this.schema).length)
      throw new RangeError("Archetype schema differs");
    for (const [name, fields] of Object.entries(this.schema)) {
      const saved = stateRecord(schema[name]);
      if (
        Object.keys(saved).length !== Object.keys(fields).length ||
        Object.entries(fields).some(([k, v]) => saved[k] !== v)
      )
        throw new RangeError("Archetype fields differ");
    }
    for (const g of stateArray(data.groups))
      for (const entry of stateArray(g)) {
        const pair = stateArray(entry);
        if (pair.length !== 2 || typeof pair[0] !== "number" || this.index.rowOf(pair[0]) >= 0)
          throw new RangeError("Invalid archetype row");
        this.set(pair[0], stateRecord(pair[1]) as ArchetypeValues<S>);
      }
    const order = stateArray(data.order).map((k) => {
      if (typeof k !== "number") throw new TypeError("Invalid dense key");
      return k;
    });
    const next = order.map((k) => this.locations[this.index.rowOf(k)]!);
    this.index.reorder(order);
    for (let i = 0; i < next.length; i++) this.locations[i] = next[i]!;
    if (typeof data.version !== "number") throw new TypeError("Invalid archetype version");
    this.revision = integer(data.version, 0, Number.MAX_SAFE_INTEGER, "archetype version");
  }
  readonly schema: S;
  readonly chunkSize: number;
  private readonly paths: Record<string, Record<string, string>> = Object.create(null);
  private readonly groups = new Map<string, Group>();
  private readonly locations: Location[] = [];
  private depth = 0;
  private revision = 0;
  constructor(
    schema: S,
    chunkSize = 256,
    private readonly guard: (run: () => void) => void = (run) => run(),
    private readonly checkStructure?: (key: number) => void,
  ) {
    this.chunkSize = integer(chunkSize, 1, 0x7fffffff, "chunk size");
    this.schema = Object.freeze(
      Object.fromEntries(
        Object.entries(schema).map(([name, fields]) => {
          const keys = Object.keys(fields);
          if (!name || !keys.length) throw new Error("Numeric component needs a name and fields");
          for (const f of keys)
            if (!hasOwnKey(numericTypes, fields[f]!))
              throw new TypeError("Unknown numeric field type");
          this.paths[name] = Object.fromEntries(keys.map((f) => [f, JSON.stringify([name, f])]));
          return [name, Object.freeze({ ...fields })];
        }),
      ),
    ) as S;
  }
  get version(): number {
    return this.revision;
  }
  get(key: number): ArchetypeValues<S> | undefined {
    const slot = this.index.rowOf(key);
    if (slot < 0) return undefined;
    const { group, row } = this.locations[slot]!,
      result: Record<string, Record<string, number>> = Object.create(null);
    for (const type of group.types) {
      const values: Record<string, number> = Object.create(null);
      for (const [field, path] of Object.entries(this.paths[type]!))
        values[field] = group.columns.read(row, path);
      result[type] = values;
    }
    return result as ArchetypeValues<S>;
  }
  patch(key: number, values: ArchetypeValues<S>): void {
    this.set(key, { ...this.get(key), ...values });
  }
  removeComponent(key: number, type: keyof S & string): void {
    if (!hasOwnKey(this.schema, type)) throw new Error("Unknown component " + type);
    const values = this.get(key);
    if (!values || !hasOwnKey(values, type)) return;
    const next = { ...values };
    delete next[type];
    this.set(key, next);
  }
  set(key: number, values: ArchetypeValues<S>): void {
    integer(key, 0, 0xfffffffe, "entity key");
    if (!values || typeof values !== "object" || Array.isArray(values))
      throw new TypeError("Expected numeric components");
    const types = Object.keys(values).sort();
    if (!types.length) {
      this.remove(key);
      return;
    }
    const record: Record<string, number> = Object.create(null);
    for (const type of types) {
      if (!hasOwnKey(this.schema, type)) throw new RangeError("Unknown component " + type);
      const fields = this.schema[type]!,
        input = values[type];
      if (
        !input ||
        typeof input !== "object" ||
        Object.keys(input).length !== Object.keys(fields).length
      )
        throw new TypeError("Incomplete component " + type);
      for (const field of Object.keys(fields))
        record[this.paths[type]![field]!] = numberFor(fields[field]!, input[field]);
    }
    const signature = JSON.stringify(types),
      oldSlot = this.index.rowOf(key),
      old = oldSlot < 0 ? undefined : this.locations[oldSlot];
    if (old?.group.signature === signature) {
      for (const field of Object.keys(record))
        old.group.columns.write(old.row, field, record[field]!);
      this.revision++;
      return;
    }
    this.requireMutable(key);
    let group = this.groups.get(signature);
    if (!group) {
      const flat: Record<string, NumericKind> = Object.create(null);
      for (const type of types)
        for (const [field, path] of Object.entries(this.paths[type]!))
          flat[path] = this.schema[type]![field]!;
      group = {
        signature,
        types,
        keys: [],
        views: [],
        columns: new ChunkStorage(flat, this.chunkSize),
      };
      this.groups.set(signature, group);
    }
    const row = group.columns.append();
    for (const field of Object.keys(record)) group.columns.write(row, field, record[field]!);
    group.keys.push(key);
    if (old) this.detach(old);
    const slot = oldSlot < 0 ? this.index.add(key) : oldSlot;
    this.locations[slot] = { group, row };
    this.revision++;
  }
  remove(key: number): void {
    const slot = this.index.rowOf(key);
    if (slot < 0) return;
    this.requireMutable(key);
    this.detach(this.locations[slot]!);
    this.index.remove(key);
    this.locations[slot] = this.locations[this.locations.length - 1]!;
    this.locations.pop();
    this.revision++;
  }
  private detach({ group, row }: Location): void {
    const last = group.keys.pop()!;
    group.columns.remove(row);
    if (row < group.keys.length) {
      group.keys[row] = last;
      this.locations[this.index.rowOf(last)]!.row = row;
    }
    if (!group.keys.length) this.groups.delete(group.signature);
  }
  private requireMutable(key: number): void {
    this.checkStructure?.(key);
    if (this.depth) throw new Error("Defer archetype migration during batch iteration");
  }
  /** Batch readers see typed field accessors and stable entity keys. */
  forEachChunk<K extends keyof S & string>(
    required: readonly K[],
    visit: (
      fields: { readonly [C in K]: { readonly [F in keyof S[C]]: Pick<NumericField, "read"> } },
      keys: readonly number[],
      first: number,
      count: number,
    ) => void,
  ): void {
    this.visitChunks(required, visit);
  }
  editChunks<K extends keyof S & string>(
    required: readonly K[],
    visit: (
      fields: BlockFields<S, K>,
      keys: readonly number[],
      first: number,
      count: number,
    ) => void,
  ): void {
    try {
      this.visitChunks(required, visit);
    } finally {
      this.revision++;
    }
  }
  private visitChunks<K extends keyof S & string>(
    required: readonly K[],
    visit: (
      fields: BlockFields<S, K>,
      keys: readonly number[],
      first: number,
      count: number,
    ) => void,
  ): void {
    for (const type of required)
      if (!hasOwnKey(this.schema, type)) throw new RangeError("Unknown component " + type);
    this.guard(() => {
      this.depth++;
      try {
        for (const group of this.groups.values()) {
          if (!required.every((k) => group.types.includes(k))) continue;
          group.columns.forEachChunk((chunk, first) => {
            const block = first / this.chunkSize;
            let view = group.views[block];
            if (!view) {
              view = Object.fromEntries(
                group.types.map((type) => [
                  type,
                  Object.fromEntries(
                    Object.entries(this.paths[type]!).map(([field, path]) => [
                      field,
                      chunk.fields[path]!,
                    ]),
                  ),
                ]),
              );
              group.views[block] = view;
            }
            visit(view as BlockFields<S, K>, group.keys, first, chunk.size);
          });
        }
      } finally {
        this.depth--;
      }
    });
  }
}
