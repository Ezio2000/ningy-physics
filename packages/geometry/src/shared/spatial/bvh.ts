import { integer } from "@ningy/physics-core";
import type { Vector3 } from "@ningy/physics-math";
import { intersectsAabb, rayAabb, squaredDistanceToAabb, unionAabb, type Aabb } from "./aabb.js";
const keys = ["minX", "minY", "minZ", "maxX", "maxY", "maxZ"] as const;
function copyBounds(b: Aabb): Aabb {
  return { minX: b.minX, minY: b.minY, minZ: b.minZ, maxX: b.maxX, maxY: b.maxY, maxZ: b.maxZ };
}
function checked(b: Aabb): void {
  if (
    keys.some((k) => !Number.isFinite(b[k])) ||
    b.minX > b.maxX ||
    b.minY > b.maxY ||
    b.minZ > b.maxZ
  )
    throw new RangeError("Invalid BVH leaf bounds");
}
class NodeBounds implements Aabb {
  constructor(
    private readonly data: Float64Array,
    private readonly j: number,
  ) {}
  get minX() {
    return this.data[this.j]!;
  }
  get minY() {
    return this.data[this.j + 1]!;
  }
  get minZ() {
    return this.data[this.j + 2]!;
  }
  get maxX() {
    return this.data[this.j + 3]!;
  }
  get maxY() {
    return this.data[this.j + 4]!;
  }
  get maxZ() {
    return this.data[this.j + 5]!;
  }
  set(b: Aabb) {
    for (let k = 0; k < 6; k++) this.data[this.j + k] = b[keys[k]!]!;
  }
}
/** Median-split BVH. Leaf indices refer to input order even after a refit. */
export class StaticBvh {
  private readonly primitives: Aabb[];
  private readonly order: Uint32Array;
  private readonly first: Int32Array;
  private readonly count: Int32Array;
  private readonly left: Int32Array;
  private readonly right: Int32Array;
  private readonly boxes: NodeBounds[] = [];
  private readonly storage: Float64Array;
  readonly leafCapacity: number;
  readonly size: number;
  constructor(bounds: readonly Aabb[], leafCapacity = 4) {
    this.leafCapacity = integer(leafCapacity, 1, 4096, "BVH leaf capacity");
    this.size = bounds.length;
    this.primitives = bounds.map((b) => {
      checked(b);
      return copyBounds(b);
    });
    this.order = Uint32Array.from(bounds, (_, i) => i);
    const max = Math.max(1, 2 * this.size - 1);
    this.storage = new Float64Array(max * 6);
    this.first = new Int32Array(max);
    this.count = new Int32Array(max);
    this.left = new Int32Array(max);
    this.right = new Int32Array(max);
    if (this.size) this.build(0, this.size);
  }
  private build(first: number, end: number): number {
    const index = this.boxes.length,
      b = new NodeBounds(this.storage, index * 6);
    this.boxes.push(b);
    let box = this.primitives[this.order[first]!]!;
    for (let i = first + 1; i < end; i++) box = unionAabb(box, this.primitives[this.order[i]!]!);
    b.set(box);
    const count = end - first;
    if (count <= this.leafCapacity) {
      this.first[index] = first;
      this.count[index] = count;
      return index;
    }
    const x = box.maxX - box.minX,
      y = box.maxY - box.minY,
      z = box.maxZ - box.minZ,
      axis = x >= y && x >= z ? 0 : y >= z ? 1 : 2,
      lo = keys[axis]!,
      hi = keys[axis + 3]!;
    this.order.subarray(first, end).sort((a, c) => {
      const p = this.primitives[a]!,
        q = this.primitives[c]!;
      return p[lo] - q[lo] + (p[hi] - q[hi]) || a - c;
    });
    const middle = first + Math.floor(count / 2);
    this.left[index] = this.build(first, middle);
    this.right[index] = this.build(middle, end);
    return index;
  }
  areaCost(): number {
    let sum = 0;
    for (const b of this.boxes) {
      const x = b.maxX - b.minX,
        y = b.maxY - b.minY,
        z = b.maxZ - b.minZ;
      sum += x * y + y * z + z * x;
    }
    return sum;
  }
  get nodeCount(): number {
    return this.boxes.length;
  }
  get bounds(): Aabb | undefined {
    const b = this.boxes[0];
    return b
      ? { minX: b.minX, minY: b.minY, minZ: b.minZ, maxX: b.maxX, maxY: b.maxY, maxZ: b.maxZ }
      : undefined;
  }
  /** Preserve topology and validate the new primitive bounds before publishing them. */
  refit(bounds: readonly Aabb[]): void {
    if (bounds.length !== this.size) throw new RangeError("BVH refit count mismatch");
    for (const b of bounds) checked(b);
    for (let i = 0; i < this.size; i++) this.primitives[i] = copyBounds(bounds[i]!);
    for (let node = this.boxes.length - 1; node >= 0; node--) {
      const count = this.count[node]!,
        first = this.first[node]!;
      let b: Aabb;
      if (count) {
        b = this.primitives[this.order[first]!]!;
        for (let j = first + 1; j < first + count; j++)
          b = unionAabb(b, this.primitives[this.order[j]!]!);
      } else b = unionAabb(this.boxes[this.left[node]!]!, this.boxes[this.right[node]!]!);
      this.boxes[node]!.set(b);
    }
  }
  query(bounds: Aabb, visit: (index: number) => void | boolean): void {
    if (!this.size) return;
    const stack = [0];
    while (stack.length) {
      const i = stack.pop()!;
      if (!intersectsAabb(this.boxes[i]!, bounds)) continue;
      const n = this.count[i]!,
        start = this.first[i]!;
      if (!n) {
        stack.push(this.right[i]!, this.left[i]!);
        continue;
      }
      for (let j = start; j < start + n; j++) {
        const id = this.order[j]!;
        if (intersectsAabb(this.primitives[id]!, bounds) && visit(id) === false) return;
      }
    }
  }
  /** Visit candidates near-first. The visitor may reduce the maximum ray parameter with an exact hit. */
  raycast(
    origin: Vector3,
    direction: Vector3,
    limit: number,
    visit: (index: number, limit: number) => number,
  ): number {
    return this.search((b) => rayAabb(b, origin, direction, limit), limit, visit);
  }
  /** The visitor returns the smaller of its exact squared distance and the previous limit. */
  nearest(
    point: Vector3,
    maxSquared: number,
    visit: (index: number, maxSquared: number) => number,
  ): number {
    return this.search((b) => squaredDistanceToAabb(b, point), maxSquared, visit);
  }
  private search(
    score: (b: Aabb) => number,
    limit: number,
    visit: (index: number, limit: number) => number,
  ) {
    if (!this.size) return limit;
    const stack = [0];
    while (stack.length) {
      const i = stack.pop()!,
        near = score(this.boxes[i]!);
      if (near === Infinity || near > limit) continue;
      const n = this.count[i]!,
        start = this.first[i]!;
      if (n) {
        for (let j = start; j < start + n; j++) {
          const id = this.order[j]!,
            d = score(this.primitives[id]!);
          if (d !== Infinity && d <= limit) limit = Math.min(limit, visit(id, limit));
        }
      } else {
        const a = this.left[i]!,
          b = this.right[i]!,
          x = score(this.boxes[a]!),
          y = score(this.boxes[b]!);
        if (x <= y) {
          if (y <= limit) stack.push(b);
          if (x <= limit) stack.push(a);
        } else {
          if (x <= limit) stack.push(a);
          if (y <= limit) stack.push(b);
        }
      }
    }
    return limit;
  }
  nodes(visit: (bounds: Aabb, leaf: boolean) => void): void {
    for (let i = 0; i < this.boxes.length; i++) visit(this.boxes[i]!, this.count[i]! > 0);
  }
}
