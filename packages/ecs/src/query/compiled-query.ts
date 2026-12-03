import { integer, type SparseIndex } from "@ningy/physics-core";
import type { EntityId } from "../world/world.js";
/** Cached ordered set of entity slots. Value writes preserve cache validity. */
export class CompiledQuery {
  private readonly versions: number[] = [];
  private keys = new Uint32Array(0);
  private length = 0;
  private builds = 0;
  constructor(
    private readonly sources: readonly SparseIndex[],
    private readonly scan: (push: (entity: EntityId) => void) => void,
    private readonly resolve: (key: number) => EntityId,
    private readonly guard: (read: () => void) => void,
  ) {}
  get refreshCount(): number {
    return this.builds;
  }
  get size(): number {
    this.refresh();
    return this.length;
  }
  forEach(visit: (entity: EntityId) => void): void {
    this.refresh();
    this.guard(() => {
      for (let i = 0; i < this.length; i++) visit(this.resolve(this.keys[i]!));
    });
  }
  /** Borrowed dense slot spans stay valid until the next structural edit. */
  forEachBatch(batchSize: number, visit: (slots: Readonly<Uint32Array>) => void): void {
    integer(batchSize, 1, 0x7fffffff, "batch size");
    this.refresh();
    this.guard(() => {
      for (let i = 0; i < this.length; i += batchSize)
        visit(this.keys.subarray(i, Math.min(i + batchSize, this.length)));
    });
  }
  private refresh(): void {
    if (this.builds && this.sources.every((s, i) => s.version === this.versions[i])) return;
    this.length = 0;
    this.scan((entity) => {
      if (this.length === this.keys.length) {
        const next = new Uint32Array(Math.max(8, 2 * this.length));
        next.set(this.keys);
        this.keys = next;
      }
      this.keys[this.length++] = entity.index;
    });
    this.sources.forEach((s, i) => {
      this.versions[i] = s.version;
    });
    this.builds++;
  }
}
