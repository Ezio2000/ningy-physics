import { SparseIndex } from "@ningy/physics-core";

/** Entity keys are validated by the owning World. Custom stores own their dense rows. */
export interface ComponentStorage {
  readonly index: SparseIndex;
  remove(key: number): void;
}

export class Component<T> implements ComponentStorage {
  readonly index = new SparseIndex();
  private readonly values: T[] = [];
  set(key: number, value: T): void {
    const existing = this.index.rowOf(key);
    const row = existing === -1 ? this.index.add(key) : existing;
    this.values[row] = value;
  }
  get(key: number): T | undefined {
    return this.values[this.index.rowOf(key)];
  }
  remove(key: number): void {
    const row = this.index.remove(key);
    if (row !== -1) {
      this.values[row] = this.values[this.values.length - 1]!;
      this.values.pop();
    }
  }
}
