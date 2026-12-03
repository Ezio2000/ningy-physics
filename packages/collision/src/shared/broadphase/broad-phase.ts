import { DenseArray, ValidationError } from "@ningy/physics-core";
import { type AabbTreeState, DynamicAabbTree } from "./dynamic-aabb-tree.js";

/** Plain copy of a {@link TreeBroadPhase}: the tree and the proxies awaiting pair updates. */
export interface TreeBroadPhaseState {
  readonly tree: AabbTreeState;
  readonly moved: Int32Array;
}

/**
 * Broad-phase strategy: maintains proxies for collider bounds and reports
 * candidate pairs whose fat bounds start to overlap. Implementations differ
 * in their spatial structure; worlds only depend on this contract. Bounds
 * are `[minX, minY, minZ, maxX, maxY, maxZ]`; 2D worlds use z = 0.
 */
export interface BroadPhase {
  readonly proxyCount: number;
  /** Margin added around tight bounds to form fat bounds. */
  margin: number;
  createProxy(aabb: Float64Array, offset: number, userData: number): number;
  destroyProxy(proxy: number): void;
  /** Updates a proxy from its tight AABB; returns true when it was re-inserted. */
  moveProxy(proxy: number, aabb: Float64Array, offset: number): boolean;
  /**
   * Makes the next `updatePairs` report every pair of `proxy` again, e.g.
   * after a pair filter changed (a joint that disabled collision was removed).
   */
  touchProxy(proxy: number): void;
  /** True while the fat bounds of two proxies overlap; contacts end when this fails. */
  testOverlap(proxyA: number, proxyB: number): boolean;
  /**
   * Reports each pair involving at least one proxy created or re-inserted
   * since the last call, as the user data of both proxies, exactly once.
   */
  updatePairs(report: (userDataA: number, userDataB: number) => void): void;
  query(aabb: ArrayLike<number>, offset: number, visit: (userData: number) => boolean): void;
  raycast(
    origin: { readonly x: number; readonly y: number; readonly z: number },
    direction: { readonly x: number; readonly y: number; readonly z: number },
    maxT: number,
    visit: (userData: number, maxT: number) => number,
  ): void;
}

/** Options of {@link TreeBroadPhase}. */
export interface TreeBroadPhaseOptions {
  /** 2 for planar worlds (perimeter cost), 3 otherwise. Default 3. */
  readonly dimension?: 2 | 3;
  /** Fat AABB margin. Default 0.1. */
  readonly margin?: number;
}

/** {@link BroadPhase} over one {@link DynamicAabbTree} with a move buffer (Box2D scheme). */
export class TreeBroadPhase implements BroadPhase {
  readonly tree: DynamicAabbTree;
  margin: number;
  private readonly moveBuffer = new DenseArray(Int32Array, 64);
  private queryProxy = -1;

  constructor(options: TreeBroadPhaseOptions = {}) {
    this.tree = new DynamicAabbTree(options.dimension ?? 3);
    this.margin = options.margin ?? 0.1;
  }

  get proxyCount(): number {
    return this.tree.proxyCount;
  }

  /** Copies the tree and the move buffer (memento); `margin` is configuration. */
  saveState(): TreeBroadPhaseState {
    return { tree: this.tree.saveState(), moved: this.moveBuffer.saveState() };
  }

  /** Replaces the tree and move buffer with `state` from {@link saveState}. */
  loadState(state: TreeBroadPhaseState): void {
    this.tree.loadState(state.tree);
    for (const proxy of state.moved) {
      if (proxy !== -1 && !this.tree.wasMoved(proxy)) {
        throw new ValidationError("broadPhase", "buffered proxy is not marked as moved");
      }
    }
    this.moveBuffer.loadState(state.moved);
  }

  createProxy(aabb: Float64Array, offset: number, userData: number): number {
    const proxy = this.tree.createProxy(aabb, offset, this.margin, userData);
    this.moveBuffer.push(proxy);
    return proxy;
  }

  destroyProxy(proxy: number): void {
    const buffer = this.moveBuffer;
    for (let i = 0; i < buffer.length; i++) if (buffer.get(i) === proxy) buffer.set(i, -1);
    this.tree.destroyProxy(proxy);
  }

  moveProxy(proxy: number, aabb: Float64Array, offset: number): boolean {
    // A proxy already awaiting pair updates stays in the buffer once.
    const isBuffered = this.tree.wasMoved(proxy);
    const moved = this.tree.moveProxy(proxy, aabb, offset, this.margin);
    if (moved && !isBuffered) this.moveBuffer.push(proxy);
    return moved;
  }

  touchProxy(proxy: number): void {
    if (this.tree.wasMoved(proxy)) return;
    this.tree.markMoved(proxy);
    this.moveBuffer.push(proxy);
  }

  testOverlap(proxyA: number, proxyB: number): boolean {
    return this.tree.fatAabbsOverlap(proxyA, proxyB);
  }

  updatePairs(report: (userDataA: number, userDataB: number) => void): void {
    const tree = this.tree;
    const fat = SCRATCH_AABB;
    const visit = (proxy: number): boolean => {
      const query = this.queryProxy;
      if (proxy === query) return true;
      // Both moved: report the pair only from the lower proxy id.
      if (tree.wasMoved(proxy) && proxy < query) return true;
      report(tree.userData(query), tree.userData(proxy));
      return true;
    };
    const buffer = this.moveBuffer;
    for (let i = 0; i < buffer.length; i++) {
      const proxy = buffer.get(i);
      if (proxy < 0 || !tree.wasMoved(proxy)) continue;
      this.queryProxy = proxy;
      tree.getFatAabb(proxy, fat, 0);
      tree.query(fat, 0, visit);
    }
    for (let i = 0; i < buffer.length; i++) {
      const proxy = buffer.get(i);
      if (proxy >= 0) tree.clearMoved(proxy);
    }
    buffer.clear();
    this.queryProxy = -1;
  }

  query(aabb: ArrayLike<number>, offset: number, visit: (userData: number) => boolean): void {
    this.tree.query(aabb, offset, (proxy) => visit(this.tree.userData(proxy)));
  }

  raycast(
    origin: { readonly x: number; readonly y: number; readonly z: number },
    direction: { readonly x: number; readonly y: number; readonly z: number },
    maxT: number,
    visit: (userData: number, maxT: number) => number,
  ): void {
    this.tree.raycast(
      origin.x,
      origin.y,
      origin.z,
      direction.x,
      direction.y,
      direction.z,
      maxT,
      (proxy, bound) => visit(this.tree.userData(proxy), bound),
    );
  }
}

const SCRATCH_AABB = new Float64Array(6);
