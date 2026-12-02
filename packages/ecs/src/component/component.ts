import { SparseIndex, SparseSet } from "@ningy/physics-core";
/** Entity keys are validated by the owning World. Custom stores own their dense rows. */
export interface ComponentStorage {
  readonly index: SparseIndex;
  remove(key: number): void;
}
export interface ComponentSchema<T> {
  readonly name: string;
  readonly parse?: (input: unknown) => T;
}
export class Component<T> extends SparseSet<T> implements ComponentStorage {
  private clock = 0;
  private readonly stamps: number[] = [];
  constructor(readonly schema?: ComponentSchema<T>) {
    super();
  }
  get version(): number {
    return this.clock;
  }
  protected parse(value: T): T {
    return this.schema?.parse ? this.schema.parse(value) : value;
  }
  protected write(key: number, value: T): void {
    super.set(key, value);
    this.stamps[this.index.rowOf(key)] = ++this.clock;
  }
  override set(key: number, value: T): void {
    this.write(key, this.parse(value));
  }
  override remove(key: number): void {
    const row = this.index.rowOf(key);
    if (row < 0) return;
    this.stamps[row] = this.stamps[this.index.size - 1]!;
    this.stamps.pop();
    super.remove(key);
    this.clock++;
  }
  changedAt(key: number): number | undefined {
    return this.stamps[this.index.rowOf(key)];
  }
  forEachChanged(since: number, visit: (key: number, value: T) => void): void {
    for (let i = 0; i < this.index.size; i++)
      if (this.stamps[i]! > since) {
        const key = this.index.keyAt(i);
        visit(key, this.get(key)!);
      }
  }
}
export class TagComponent implements ComponentStorage {
  readonly index = new SparseIndex();
  constructor(readonly name: string) {}
  add(key: number): void {
    if (this.index.rowOf(key) < 0) this.index.add(key);
  }
  remove(key: number): void {
    this.index.remove(key);
  }
}
export class SharedComponent<T> extends Component<T> {
  private readonly interned = new Map<string | number, { value: T; count: number }>();
  private readonly keys = new Map<number, string | number>();
  constructor(
    schema: ComponentSchema<T>,
    private readonly identity: (value: T) => string | number,
  ) {
    super(schema);
  }
  get distinctValues(): number {
    return this.interned.size;
  }
  override set(key: number, value: T): void {
    const parsed = this.parse(value),
      id = this.identity(parsed),
      old = this.keys.get(key);
    if (old === id) return;
    const entry = this.interned.get(id) ?? { value: parsed, count: 0 };
    this.write(key, entry.value);
    if (old !== undefined) this.drop(old);
    entry.count++;
    this.interned.set(id, entry);
    this.keys.set(key, id);
  }
  override remove(key: number): void {
    const id = this.keys.get(key);
    if (id === undefined) return;
    super.remove(key);
    this.keys.delete(key);
    this.drop(id);
  }
  private drop(id: string | number): void {
    const entry = this.interned.get(id)!;
    if (--entry.count === 0) this.interned.delete(id);
  }
}
export class BufferComponent<T> extends Component<readonly T[]> {
  constructor(
    name: string,
    private readonly element?: (value: unknown) => T,
  ) {
    super({ name });
  }
  override set(key: number, values: readonly T[]): void {
    if (!Array.isArray(values)) throw new TypeError("Expected a component buffer");
    this.write(key, Object.freeze(this.element ? values.map(this.element) : [...values]));
  }
  edit(key: number, update: (values: T[]) => void): void {
    const draft = [...(this.get(key) ?? [])];
    update(draft);
    this.set(key, draft);
  }
}
