import { ContractError, DenseArray, ValidationError } from "@ningy/physics-core";
import { BlockAllocator, type BlockAllocatorState } from "@ningy/physics-memory";

/** Plain copy of a {@link DynamicAabbTree}: node blocks and the root. */
export interface AabbTreeState {
  readonly nodes: BlockAllocatorState;
  readonly root: number;
}

/** Deeper than any balanced tree over 2^24 proxies; bounds recursion on loaded trees. */
const MAX_LOADED_HEIGHT = 64;

const NULL_NODE = -1;

const NODE_SCHEMA = {
  aabb: { type: "f64", components: 6 },
  parent: "i32",
  child1: "i32",
  child2: "i32",
  height: "i32",
  userData: "f64",
  moved: "u8",
} as const;

/**
 * Dynamic bounding volume hierarchy over fat AABBs (after Box2D's
 * b2DynamicTree), shared by the 2D and 3D broad phases.
 *
 * - AABBs are always `[minX, minY, minZ, maxX, maxY, maxZ]`; planar callers
 *   store z = 0, so overlap and ray tests need no dimension switch.
 * - Leaves store a fat AABB that encloses the tight AABB plus a margin, so
 *   small motions do not touch the tree.
 * - Insertion descends by a cost heuristic: at each node it compares the
 *   cost of pairing the leaf with that node against the cheapest descent
 *   into a child, including the growth of every ancestor. The cost is the
 *   surface area in 3D and the perimeter in 2D (area vanishes for flat boxes
 *   and would make every thin box free).
 * - AVL-style rotations keep the height logarithmic for adversarial
 *   insertion orders.
 *
 * Node indices (proxy ids) are stable for the lifetime of a proxy. Rows
 * live in a {@link BlockAllocator}; its columns are re-read after every
 * allocation because growth replaces them.
 */
export class DynamicAabbTree {
  private readonly nodes = new BlockAllocator(NODE_SCHEMA, { initialCapacity: 64 });
  private readonly stack = new DenseArray(Int32Array, 64);
  private readonly entries = new DenseArray(Float64Array, 64);
  private rootNode = NULL_NODE;
  private proxies = 0;
  private readonly cost: (
    minX: number,
    minY: number,
    minZ: number,
    maxX: number,
    maxY: number,
    maxZ: number,
  ) => number;

  constructor(readonly dimension: 2 | 3 = 3) {
    this.cost = dimension === 3 ? boxSurfaceArea : boxPerimeter;
  }

  get root(): number {
    return this.rootNode;
  }

  get proxyCount(): number {
    return this.proxies;
  }

  /** Height of the tree (0 for a single leaf, -1 when empty). */
  get height(): number {
    return this.rootNode === NULL_NODE ? -1 : this.nodes.columns.height[this.rootNode]!;
  }

  /** Inserts a leaf whose fat AABB is `aabb[offset..offset+6)` grown by `margin`. */
  createProxy(aabb: ArrayLike<number>, offset: number, margin: number, userData: number): number {
    const leaf = this.nodes.allocate();
    const n = this.nodes.columns;
    const k = leaf * 6;
    for (let a = 0; a < 3; a++) {
      n.aabb[k + a] = aabb[offset + a]! - margin;
      n.aabb[k + 3 + a] = aabb[offset + 3 + a]! + margin;
    }
    n.parent[leaf] = NULL_NODE;
    n.child1[leaf] = NULL_NODE;
    n.child2[leaf] = NULL_NODE;
    n.height[leaf] = 0;
    n.userData[leaf] = userData;
    n.moved[leaf] = 1;
    this.insertLeaf(leaf);
    this.proxies++;
    return leaf;
  }

  destroyProxy(proxy: number): void {
    if (!this.isLeaf(proxy)) throw new ContractError(`Proxy ${proxy} does not exist`);
    this.removeLeaf(proxy);
    this.nodes.free(proxy);
    this.proxies--;
  }

  /**
   * Updates a proxy for tight AABB `aabb[offset..]`. Returns false when the
   * fat AABB still contains it; otherwise re-inserts with a new fat AABB,
   * marks the proxy as moved and returns true.
   */
  moveProxy(proxy: number, aabb: ArrayLike<number>, offset: number, margin: number): boolean {
    const n = this.nodes.columns;
    const k = proxy * 6;
    const box = n.aabb;
    if (
      box[k]! <= aabb[offset]! &&
      box[k + 1]! <= aabb[offset + 1]! &&
      box[k + 2]! <= aabb[offset + 2]! &&
      box[k + 3]! >= aabb[offset + 3]! &&
      box[k + 4]! >= aabb[offset + 4]! &&
      box[k + 5]! >= aabb[offset + 5]!
    ) {
      return false;
    }
    this.removeLeaf(proxy);
    for (let a = 0; a < 3; a++) {
      box[k + a] = aabb[offset + a]! - margin;
      box[k + 3 + a] = aabb[offset + 3 + a]! + margin;
    }
    this.insertLeaf(proxy);
    this.nodes.columns.moved[proxy] = 1;
    return true;
  }

  userData(proxy: number): number {
    return this.nodes.columns.userData[proxy]!;
  }

  wasMoved(proxy: number): boolean {
    return this.nodes.columns.moved[proxy] === 1;
  }

  /** Flags a proxy as moved so the next pair update reports its overlaps again. */
  markMoved(proxy: number): void {
    this.nodes.columns.moved[proxy] = 1;
  }

  clearMoved(proxy: number): void {
    this.nodes.columns.moved[proxy] = 0;
  }

  /** Copies the fat AABB of `proxy` into `out[offset..offset+6)`. */
  getFatAabb(proxy: number, out: Float64Array, offset: number): void {
    const box = this.nodes.columns.aabb;
    for (let a = 0; a < 6; a++) out[offset + a] = box[proxy * 6 + a]!;
  }

  /** True when the fat AABBs of two proxies overlap. */
  fatAabbsOverlap(a: number, b: number): boolean {
    const box = this.nodes.columns.aabb;
    const i = a * 6;
    const j = b * 6;
    return (
      box[i]! <= box[j + 3]! &&
      box[i + 3]! >= box[j]! &&
      box[i + 1]! <= box[j + 4]! &&
      box[i + 4]! >= box[j + 1]! &&
      box[i + 2]! <= box[j + 5]! &&
      box[i + 5]! >= box[j + 2]!
    );
  }

  /**
   * Calls `visit(proxy)` for every leaf whose fat AABB overlaps
   * `aabb[offset..]`; stops early when `visit` returns false.
   */
  query(aabb: ArrayLike<number>, offset: number, visit: (proxy: number) => boolean): void {
    if (this.rootNode === NULL_NODE) return;
    const n = this.nodes.columns;
    const box = n.aabb;
    const minX = aabb[offset]!;
    const minY = aabb[offset + 1]!;
    const minZ = aabb[offset + 2]!;
    const maxX = aabb[offset + 3]!;
    const maxY = aabb[offset + 4]!;
    const maxZ = aabb[offset + 5]!;
    // `visit` may re-enter query/raycast on this tree; each traversal owns
    // only the stack frame above `base` and truncates back to it on exit.
    const stack = this.stack;
    const base = stack.length;
    stack.push(this.rootNode);
    while (stack.length > base) {
      const node = stack.pop();
      const k = node * 6;
      if (
        box[k]! > maxX ||
        box[k + 3]! < minX ||
        box[k + 1]! > maxY ||
        box[k + 4]! < minY ||
        box[k + 2]! > maxZ ||
        box[k + 5]! < minZ
      ) {
        continue;
      }
      if (n.child1[node] === NULL_NODE) {
        if (!visit(node)) break;
      } else {
        stack.push(n.child1[node]!);
        stack.push(n.child2[node]!);
      }
    }
    stack.resize(base);
  }

  /**
   * Ray `o + t d` for `t ∈ [0, maxT]` against leaf fat AABBs. `visit(proxy,
   * maxT)` returns the new upper bound: the current bound to continue, a
   * smaller one to clip (closest-hit search) or 0 to stop. Children are
   * visited nearer-first, so clipping prunes the rest of the tree early.
   */
  raycast(
    ox: number,
    oy: number,
    oz: number,
    dx: number,
    dy: number,
    dz: number,
    maxT: number,
    visit: (proxy: number, maxT: number) => number,
  ): void {
    if (this.rootNode === NULL_NODE) return;
    const n = this.nodes.columns;
    const box = n.aabb;
    const ix = 1 / dx;
    const iy = 1 / dy;
    const iz = 1 / dz;
    // Entry distance of the ray into a node's box, or Infinity when missed
    // within [0, bound]. An axis with a zero direction component constrains
    // nothing if the origin lies within that slab and rejects the box
    // otherwise; testing it explicitly avoids 0·∞ = NaN.
    const entry = (node: number, bound: number): number => {
      const k = node * 6;
      let tMin = 0;
      let tMax = bound;
      if (dx === 0) {
        if (ox < box[k]! || ox > box[k + 3]!) return Infinity;
      } else {
        const t1 = (box[k]! - ox) * ix;
        const t2 = (box[k + 3]! - ox) * ix;
        tMin = Math.max(tMin, Math.min(t1, t2));
        tMax = Math.min(tMax, Math.max(t1, t2));
      }
      if (dy === 0) {
        if (oy < box[k + 1]! || oy > box[k + 4]!) return Infinity;
      } else {
        const t1 = (box[k + 1]! - oy) * iy;
        const t2 = (box[k + 4]! - oy) * iy;
        tMin = Math.max(tMin, Math.min(t1, t2));
        tMax = Math.min(tMax, Math.max(t1, t2));
      }
      if (dz === 0) {
        if (oz < box[k + 2]! || oz > box[k + 5]!) return Infinity;
      } else {
        const t1 = (box[k + 2]! - oz) * iz;
        const t2 = (box[k + 5]! - oz) * iz;
        tMin = Math.max(tMin, Math.min(t1, t2));
        tMax = Math.min(tMax, Math.max(t1, t2));
      }
      return tMin <= tMax ? tMin : Infinity;
    };
    let bound = maxT;
    const rootEntry = entry(this.rootNode, bound);
    if (rootEntry === Infinity) return;
    // Re-entrant like `query`. `entries` moves in lockstep with `stack`
    // here, but a nested `query` pushes only to `stack`, so each keeps its
    // own base.
    const stack = this.stack;
    const entries = this.entries;
    const base = stack.length;
    const entriesBase = entries.length;
    stack.push(this.rootNode);
    entries.push(rootEntry);
    while (stack.length > base) {
      const node = stack.pop();
      // Skip subtrees whose entry lies beyond a bound clipped after they were pushed.
      if (entries.pop() > bound) continue;
      if (n.child1[node] === NULL_NODE) {
        bound = visit(node, bound);
        if (bound <= 0) break;
        continue;
      }
      const c1 = n.child1[node]!;
      const c2 = n.child2[node]!;
      const t1 = entry(c1, bound);
      const t2 = entry(c2, bound);
      // Push the farther child first so the nearer one is popped next.
      const isFirstNear = t1 <= t2;
      const near = isFirstNear ? c1 : c2;
      const nearT = isFirstNear ? t1 : t2;
      const far = isFirstNear ? c2 : c1;
      const farT = isFirstNear ? t2 : t1;
      if (farT !== Infinity) {
        stack.push(far);
        entries.push(farT);
      }
      if (nearT !== Infinity) {
        stack.push(near);
        entries.push(nearT);
      }
    }
    stack.resize(base);
    entries.resize(entriesBase);
  }

  /** True when `proxy` is a live leaf carrying `userData`. */
  isProxy(proxy: number, userData: number): boolean {
    return (
      Number.isInteger(proxy) &&
      proxy >= 0 &&
      proxy < this.nodes.blockCount &&
      this.isLeaf(proxy) &&
      this.nodes.columns.userData[proxy] === userData
    );
  }

  /** Copies nodes and root (memento); restoring it reproduces the exact structure. */
  saveState(): AabbTreeState {
    return { nodes: this.nodes.saveState(), root: this.rootNode };
  }

  /**
   * Replaces the tree with `state` from {@link saveState}. The structure is
   * checked first without recursion (indices, parent links, reachability,
   * depth ≤ 64), then with {@link validate}; violations throw
   * `ValidationError` and leave the tree unspecified.
   */
  loadState(state: AabbTreeState): void {
    this.nodes.loadState(state.nodes);
    this.rootNode = state.root;
    const n = this.nodes.columns;
    const count = this.nodes.blockCount;
    const invalid = (reason: string) => new ValidationError("tree", reason);
    let leaves = 0;
    if (state.root !== NULL_NODE) {
      if (!(
        Number.isInteger(state.root) &&
        state.root >= 0 &&
        this.nodes.isAllocated(state.root)
      )) {
        throw invalid("root is not an allocated node");
      }
      const seen = new Uint8Array(count);
      const stack: number[] = [state.root];
      const depth: number[] = [0];
      while (stack.length > 0) {
        const node = stack.pop()!;
        const d = depth.pop()!;
        if (seen[node] === 1) throw invalid("node reached twice");
        seen[node] = 1;
        if (d > MAX_LOADED_HEIGHT) throw invalid("tree is too deep");
        const c1 = n.child1[node]!;
        const c2 = n.child2[node]!;
        if (c1 === NULL_NODE) {
          if (c2 !== NULL_NODE) throw invalid("leaf with one child");
          leaves++;
          continue;
        }
        for (const child of [c1, c2]) {
          if (!(child >= 0 && child < count && this.nodes.isAllocated(child))) {
            throw invalid("child is not an allocated node");
          }
          if (n.parent[child] !== node) throw invalid("parent link mismatch");
          stack.push(child);
          depth.push(d + 1);
        }
      }
      if (2 * leaves - 1 !== this.nodes.size) throw invalid("unreachable nodes");
    } else if (this.nodes.size !== 0) {
      throw invalid("nodes without a root");
    }
    this.proxies = leaves;
    try {
      this.validate();
    } catch (error) {
      if (error instanceof ContractError) throw invalid(error.message);
      throw error;
    }
  }

  /** Checks structural invariants; throws `ContractError` on violation (for tests and debugging). */
  validate(): void {
    if (this.rootNode === NULL_NODE) return;
    const n = this.nodes.columns;
    if (n.parent[this.rootNode] !== NULL_NODE) throw new ContractError("Root has a parent");
    let leaves = 0;
    const visit = (node: number): number => {
      const c1 = n.child1[node]!;
      const c2 = n.child2[node]!;
      if (c1 === NULL_NODE) {
        leaves++;
        if (n.height[node] !== 0) throw new ContractError(`Leaf ${node} has non-zero height`);
        return 0;
      }
      if (n.parent[c1] !== node || n.parent[c2] !== node)
        throw new ContractError(`Bad parent links at ${node}`);
      const h1 = visit(c1);
      const h2 = visit(c2);
      if (n.height[node] !== 1 + Math.max(h1, h2)) throw new ContractError(`Bad height at ${node}`);
      if (Math.abs(h1 - h2) > 1) throw new ContractError(`Unbalanced node ${node}`);
      for (let a = 0; a < 3; a++) {
        const lo = Math.min(n.aabb[c1 * 6 + a]!, n.aabb[c2 * 6 + a]!);
        const hi = Math.max(n.aabb[c1 * 6 + 3 + a]!, n.aabb[c2 * 6 + 3 + a]!);
        if (n.aabb[node * 6 + a] !== lo || n.aabb[node * 6 + 3 + a] !== hi) {
          throw new ContractError(`AABB of ${node} is not the union of its children`);
        }
      }
      return n.height[node]!;
    };
    visit(this.rootNode);
    if (leaves !== this.proxies) throw new ContractError("Leaf count mismatch");
  }

  private isLeaf(node: number): boolean {
    return this.nodes.isAllocated(node) && this.nodes.columns.child1[node] === NULL_NODE;
  }

  private insertLeaf(leaf: number): void {
    if (this.rootNode === NULL_NODE) {
      this.rootNode = leaf;
      this.nodes.columns.parent[leaf] = NULL_NODE;
      return;
    }
    let n = this.nodes.columns;
    let box = n.aabb;
    const l = leaf * 6;
    const lMinX = box[l]!;
    const lMinY = box[l + 1]!;
    const lMinZ = box[l + 2]!;
    const lMaxX = box[l + 3]!;
    const lMaxY = box[l + 4]!;
    const lMaxZ = box[l + 5]!;
    const cost = this.cost;
    const unionArea = (node: number): number => {
      const k = node * 6;
      return cost(
        Math.min(box[k]!, lMinX),
        Math.min(box[k + 1]!, lMinY),
        Math.min(box[k + 2]!, lMinZ),
        Math.max(box[k + 3]!, lMaxX),
        Math.max(box[k + 4]!, lMaxY),
        Math.max(box[k + 5]!, lMaxZ),
      );
    };
    const nodeArea = (node: number): number => {
      const k = node * 6;
      return cost(box[k]!, box[k + 1]!, box[k + 2]!, box[k + 3]!, box[k + 4]!, box[k + 5]!);
    };
    let index = this.rootNode;
    while (n.child1[index] !== NULL_NODE) {
      const child1 = n.child1[index]!;
      const child2 = n.child2[index]!;
      const area = nodeArea(index);
      const combinedArea = unionArea(index);
      // Cost of making a new parent for this node and the leaf.
      const cost = 2 * combinedArea;
      // Minimum cost of pushing the leaf further down the tree.
      const inheritanceCost = 2 * (combinedArea - area);
      const cost1 =
        unionArea(child1) -
        (n.child1[child1] === NULL_NODE ? 0 : nodeArea(child1)) +
        inheritanceCost;
      const cost2 =
        unionArea(child2) -
        (n.child1[child2] === NULL_NODE ? 0 : nodeArea(child2)) +
        inheritanceCost;
      if (cost < cost1 && cost < cost2) break;
      index = cost1 < cost2 ? child1 : child2;
    }
    const sibling = index;
    const oldParent = n.parent[sibling]!;
    const newParent = this.nodes.allocate();
    n = this.nodes.columns;
    box = n.aabb;
    n.parent[newParent] = oldParent;
    n.userData[newParent] = -1;
    n.height[newParent] = n.height[sibling]! + 1;
    n.child1[newParent] = sibling;
    n.child2[newParent] = leaf;
    n.parent[sibling] = newParent;
    n.parent[leaf] = newParent;
    if (oldParent === NULL_NODE) {
      this.rootNode = newParent;
    } else if (n.child1[oldParent] === sibling) {
      n.child1[oldParent] = newParent;
    } else {
      n.child2[oldParent] = newParent;
    }
    this.refit(newParent);
  }

  private removeLeaf(leaf: number): void {
    if (leaf === this.rootNode) {
      this.rootNode = NULL_NODE;
      return;
    }
    const n = this.nodes.columns;
    const parent = n.parent[leaf]!;
    const grandParent = n.parent[parent]!;
    const sibling = n.child1[parent] === leaf ? n.child2[parent]! : n.child1[parent]!;
    this.nodes.free(parent);
    n.parent[leaf] = NULL_NODE;
    if (grandParent === NULL_NODE) {
      this.rootNode = sibling;
      n.parent[sibling] = NULL_NODE;
      return;
    }
    if (n.child1[grandParent] === parent) n.child1[grandParent] = sibling;
    else n.child2[grandParent] = sibling;
    n.parent[sibling] = grandParent;
    this.refit(grandParent);
  }

  /** Walks from `start` to the root, rebalancing and recomputing heights and bounds. */
  private refit(start: number): void {
    const n = this.nodes.columns;
    let index = start;
    while (index !== NULL_NODE) {
      index = this.balance(index);
      const child1 = n.child1[index]!;
      const child2 = n.child2[index]!;
      n.height[index] = 1 + Math.max(n.height[child1]!, n.height[child2]!);
      unionInto(n.aabb, index, child1, child2);
      index = n.parent[index]!;
    }
  }

  /**
   * Performs a left or right rotation if node `a` is imbalanced by more than
   * one level. Returns the index of the node now at `a`'s position.
   */
  private balance(a: number): number {
    const n = this.nodes.columns;
    if (n.child1[a] === NULL_NODE || n.height[a]! < 2) return a;
    const b = n.child1[a]!;
    const c = n.child2[a]!;
    const balance = n.height[c]! - n.height[b]!;
    if (balance > 1) return this.rotateUp(a, c, b, 2);
    if (balance < -1) return this.rotateUp(a, b, c, 1);
    return a;
  }

  /**
   * Rotates child `up` (the taller child, stored in slot `slot` of `a`) into
   * `a`'s position. `other` is `a`'s remaining child. The taller grandchild
   * stays under `up`; the shorter one moves under `a`.
   */
  private rotateUp(a: number, up: number, other: number, slot: 1 | 2): number {
    const n = this.nodes.columns;
    const f = n.child1[up]!;
    const g = n.child2[up]!;
    n.child1[up] = a;
    n.parent[up] = n.parent[a]!;
    n.parent[a] = up;
    const upParent = n.parent[up]!;
    if (upParent === NULL_NODE) this.rootNode = up;
    else if (n.child1[upParent] === a) n.child1[upParent] = up;
    else n.child2[upParent] = up;
    const isFirstTaller = n.height[f]! > n.height[g]!;
    const keep = isFirstTaller ? f : g;
    const move = isFirstTaller ? g : f;
    n.child2[up] = keep;
    if (slot === 2) n.child2[a] = move;
    else n.child1[a] = move;
    n.parent[move] = a;
    unionInto(n.aabb, a, other, move);
    unionInto(n.aabb, up, a, keep);
    n.height[a] = 1 + Math.max(n.height[other]!, n.height[move]!);
    n.height[up] = 1 + Math.max(n.height[a]!, n.height[keep]!);
    return up;
  }
}

function boxSurfaceArea(
  minX: number,
  minY: number,
  minZ: number,
  maxX: number,
  maxY: number,
  maxZ: number,
): number {
  const dx = maxX - minX;
  const dy = maxY - minY;
  const dz = maxZ - minZ;
  return 2 * (dx * dy + dy * dz + dz * dx);
}

function boxPerimeter(
  minX: number,
  minY: number,
  _minZ: number,
  maxX: number,
  maxY: number,
): number {
  return 2 * (maxX - minX + (maxY - minY));
}

function unionInto(box: Float64Array, target: number, a: number, b: number): void {
  const t = target * 6;
  const i = a * 6;
  const j = b * 6;
  for (let k = 0; k < 3; k++) {
    box[t + k] = Math.min(box[i + k]!, box[j + k]!);
    box[t + 3 + k] = Math.max(box[i + 3 + k]!, box[j + 3 + k]!);
  }
}
