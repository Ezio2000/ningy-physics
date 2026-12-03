import { integer } from "@ningy/physics-core";
import { NumericStorage, type NumericSchema, type LayoutKind } from "../layout/numeric-storage.js";
/** Fixed-size chunks keep previous chunk views valid as the store grows. Global rows use swap removal. */
export class ChunkStorage<S extends NumericSchema> {
  private readonly chunks: NumericStorage<S>[] = [];
  private count = 0;
  readonly schema: S;
  constructor(
    schema: S,
    readonly chunkSize = 256,
    readonly layout: LayoutKind = "soa",
  ) {
    integer(chunkSize, 1, 0x7fffffff, "chunk capacity");
    this.schema = Object.freeze({ ...schema });
  }
  get size(): number {
    return this.count;
  }
  get chunkCount(): number {
    return Math.ceil(this.count / this.chunkSize);
  }
  append(): number {
    const row = this.count,
      k = Math.floor(row / this.chunkSize);
    if (!this.chunks[k])
      this.chunks[k] = new NumericStorage(this.schema, {
        capacity: this.chunkSize,
        layout: this.layout,
      });
    this.chunks[k]!.append();
    this.count++;
    return row;
  }
  read(row: number, field: keyof S): number {
    integer(row, 0, this.count - 1, "chunk row");
    return this.chunks[Math.floor(row / this.chunkSize)]!.fields[field].read(row % this.chunkSize);
  }
  write(row: number, field: keyof S, value: number): void {
    integer(row, 0, this.count - 1, "chunk row");
    this.chunks[Math.floor(row / this.chunkSize)]!.fields[field].write(row % this.chunkSize, value);
  }
  remove(row: number): void {
    integer(row, 0, this.count - 1, "chunk row");
    const last = this.count - 1;
    if (row !== last)
      for (const key of Object.keys(this.schema)) this.write(row, key, this.read(last, key));
    this.chunks[Math.floor(last / this.chunkSize)]!.remove(last % this.chunkSize);
    this.count--;
  }
  forEachChunk(
    visit: (chunk: Readonly<Pick<NumericStorage<S>, "fields" | "size">>, first: number) => void,
  ): void {
    for (let k = 0; k < this.chunkCount; k++) visit(this.chunks[k]!, k * this.chunkSize);
  }
  trim(): void {
    this.chunks.length = this.chunkCount;
  }
  statistics() {
    return {
      rows: this.count,
      activeChunks: this.chunkCount,
      reservedChunks: this.chunks.length,
      reservedBytes: this.chunks.reduce((n, c) => n + c.buffer.byteLength, 0),
    };
  }
}
