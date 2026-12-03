/**
 * Uniform-grid spatial hash over points (Teschner et al. 2003), built by
 * counting sort: `cellStart[h] .. cellStart[h + 1]` index into `entries`,
 * which lists the points of hash bucket h. Rebuilding is O(n) with no
 * per-point allocation; distinct cells may share a bucket, so queries
 * filter by distance.
 */
export class SpatialHash3 {
  cellSize = 1;
  private tableSize = 0;
  private cellStart = new Int32Array(1);
  private entries = new Int32Array(0);
  private bucketOf = new Int32Array(0);
  private stamp = new Int32Array(0);

  /** Indexes `count` points (packed xyz) with cells of `cellSize`. */
  build(positions: Float64Array, count: number, cellSize: number): void {
    if (!(cellSize > 0)) throw new RangeError("cellSize must be positive");
    this.cellSize = cellSize;
    this.tableSize = Math.max(1, 2 * count);
    if (this.cellStart.length < this.tableSize + 1)
      this.cellStart = new Int32Array(this.tableSize + 1);
    if (this.entries.length < count) {
      this.entries = new Int32Array(count);
      this.bucketOf = new Int32Array(count);
    }
    const start = this.cellStart;
    start.fill(0, 0, this.tableSize + 1);
    const inverse = 1 / cellSize;
    for (let i = 0; i < count; i++) {
      const h = this.hash(
        Math.floor(positions[i * 3]! * inverse),
        Math.floor(positions[i * 3 + 1]! * inverse),
        Math.floor(positions[i * 3 + 2]! * inverse),
      );
      this.bucketOf[i] = h;
      start[h + 1] = start[h + 1]! + 1;
    }
    // Prefix sums: start[h + 1] is now the end of bucket h.
    for (let h = 0; h < this.tableSize; h++) start[h + 1] = start[h + 1]! + start[h]!;
    // Place points from the back; afterwards start[h + 1] is the beginning
    // of bucket h, and buckets list their points in increasing index order.
    for (let i = count - 1; i >= 0; i--) {
      const h = this.bucketOf[i]!;
      const slot = start[h + 1]! - 1;
      start[h + 1] = slot;
      this.entries[slot] = i;
    }
    // Shift down so that bucket h spans start[h] .. start[h + 1].
    for (let h = 0; h < this.tableSize; h++) start[h] = start[h + 1]!;
    start[this.tableSize] = count;
  }

  /**
   * Calls `visit(j)` for every indexed point in the 27 cells around
   * (x, y, z); the caller filters by distance. Points may repeat when cells
   * collide in the table, so each bucket is visited once.
   */
  forEachNear(x: number, y: number, z: number, visit: (index: number) => void): void {
    const inverse = 1 / this.cellSize;
    const cx = Math.floor(x * inverse);
    const cy = Math.floor(y * inverse);
    const cz = Math.floor(z * inverse);
    const seen = SEEN;
    let seenCount = 0;
    for (let dx = -1; dx <= 1; dx++) {
      for (let dy = -1; dy <= 1; dy++) {
        for (let dz = -1; dz <= 1; dz++) {
          const h = this.hash(cx + dx, cy + dy, cz + dz);
          let isDuplicate = false;
          for (let k = 0; k < seenCount; k++) if (seen[k] === h) isDuplicate = true;
          if (isDuplicate) continue;
          seen[seenCount++] = h;
          for (let s = this.cellStart[h]!; s < this.cellStart[h + 1]!; s++) visit(this.entries[s]!);
        }
      }
    }
  }

  /**
   * Fixed-radius neighbour lists of the `count` points indexed by the last
   * {@link build} (same `positions`; `radius` ≤ cellSize) in CSR form: the
   * neighbours of point k (excluding k) are `neighbors[starts[k] ..
   * starts[k + 1]]`. `starts` needs count + 1 entries; `neighbors` grows as
   * needed and the array in use is returned. Inlined instead of
   * {@link forEachNear} to avoid a call per candidate.
   */
  neighborLists(
    positions: Float64Array,
    count: number,
    radius: number,
    starts: Int32Array,
    neighbors: Int32Array,
  ): Int32Array {
    const inverse = 1 / this.cellSize;
    const radius2 = radius * radius;
    const cellStart = this.cellStart;
    const entries = this.entries;
    // stamp[h] = k + 1 once bucket h was visited for point k: O(1) dedupe.
    if (this.stamp.length < this.tableSize) this.stamp = new Int32Array(this.tableSize);
    const stamp = this.stamp;
    stamp.fill(0, 0, this.tableSize);
    let out = neighbors;
    let total = 0;
    for (let k = 0; k < count; k++) {
      starts[k] = total;
      const x = positions[k * 3]!;
      const y = positions[k * 3 + 1]!;
      const z = positions[k * 3 + 2]!;
      const cx = Math.floor(x * inverse);
      const cy = Math.floor(y * inverse);
      const cz = Math.floor(z * inverse);
      for (let dx = -1; dx <= 1; dx++) {
        for (let dy = -1; dy <= 1; dy++) {
          for (let dz = -1; dz <= 1; dz++) {
            const h = this.hash(cx + dx, cy + dy, cz + dz);
            if (stamp[h] === k + 1) continue;
            stamp[h] = k + 1;
            const end = cellStart[h + 1]!;
            for (let s = cellStart[h]!; s < end; s++) {
              const m = entries[s]!;
              if (m === k) continue;
              const ex = positions[m * 3]! - x;
              const ey = positions[m * 3 + 1]! - y;
              const ez = positions[m * 3 + 2]! - z;
              if (ex * ex + ey * ey + ez * ez > radius2) continue;
              if (total === out.length) {
                const grown = new Int32Array(Math.max(16, out.length * 2));
                grown.set(out);
                out = grown;
              }
              out[total++] = m;
            }
          }
        }
      }
    }
    starts[count] = total;
    return out;
  }

  private hash(x: number, y: number, z: number): number {
    const h = Math.imul(x, 92837111) ^ Math.imul(y, 689287499) ^ Math.imul(z, 283923481);
    return (h >>> 0) % this.tableSize;
  }
}

const SEEN = new Int32Array(27);
