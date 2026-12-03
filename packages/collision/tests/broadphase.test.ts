import { describe, expect, it } from "vitest";
import { SeededRandom, ValidationError } from "@ningy/physics-core";
import { DynamicAabbTree, TreeBroadPhase } from "@ningy/physics-collision";

function randomBox(rng: SeededRandom, out: Float64Array): Float64Array {
  for (let a = 0; a < 3; a++) {
    const center = rng.range(-50, 50);
    const half = rng.range(0.1, 3);
    out[a] = center - half;
    out[a + 3] = center + half;
  }
  return out;
}

function overlaps(a: Float64Array, b: Float64Array): boolean {
  return (
    a[0]! <= b[3]! &&
    a[3]! >= b[0]! &&
    a[1]! <= b[4]! &&
    a[4]! >= b[1]! &&
    a[2]! <= b[5]! &&
    a[5]! >= b[2]!
  );
}

describe("DynamicAabbTree", () => {
  it("answers queries like brute force under random create/move/destroy", () => {
    const rng = new SeededRandom(3);
    const tree = new DynamicAabbTree();
    const fat = new Map<number, Float64Array>();
    const box = new Float64Array(6);
    for (let step = 0; step < 3000; step++) {
      const roll = rng.nextFloat();
      const live = [...fat.keys()];
      if (roll < 0.5 || live.length < 5) {
        const proxy = tree.createProxy(randomBox(rng, box), 0, 0.5, step);
        const stored = new Float64Array(6);
        tree.getFatAabb(proxy, stored, 0);
        fat.set(proxy, stored);
      } else if (roll < 0.8) {
        const proxy = live[rng.int(0, live.length)]!;
        tree.moveProxy(proxy, randomBox(rng, box), 0, 0.5);
        tree.getFatAabb(proxy, fat.get(proxy)!, 0);
      } else {
        const proxy = live[rng.int(0, live.length)]!;
        tree.destroyProxy(proxy);
        fat.delete(proxy);
      }
    }
    tree.validate();
    for (let q = 0; q < 100; q++) {
      randomBox(rng, box);
      const found = new Set<number>();
      tree.query(box, 0, (proxy) => {
        found.add(proxy);
        return true;
      });
      const expected = new Set([...fat].filter(([, b]) => overlaps(b, box)).map(([p]) => p));
      expect(found).toEqual(expected);
    }
  });

  it("stays balanced for sorted insertion", () => {
    const tree = new DynamicAabbTree();
    const box = new Float64Array(6);
    for (let i = 0; i < 1024; i++) {
      box.set([i, 0, 0, i + 0.5, 1, 1]);
      tree.createProxy(box, 0, 0, i);
    }
    tree.validate();
    expect(tree.height).toBeLessThanOrEqual(2 * Math.log2(1024) + 2);
  });

  it("does not re-insert proxies that stay inside their fat bounds", () => {
    const tree = new DynamicAabbTree();
    const box = new Float64Array([0, 0, 0, 1, 1, 1]);
    const proxy = tree.createProxy(box, 0, 0.2, 7);
    tree.clearMoved(proxy);
    box.set([0.1, 0.1, 0.1, 1.1, 1.1, 1.1]);
    expect(tree.moveProxy(proxy, box, 0, 0.2)).toBe(false);
    box.set([0.5, 0, 0, 1.5, 1, 1]);
    expect(tree.moveProxy(proxy, box, 0, 0.2)).toBe(true);
    expect(tree.wasMoved(proxy)).toBe(true);
    expect(tree.userData(proxy)).toBe(7);
  });

  it("ray casts near-to-far and prunes leaves beyond the clipped bound", () => {
    const tree = new DynamicAabbTree();
    const box = new Float64Array(6);
    for (let i = 0; i < 64; i++) {
      box.set([i * 3, -1, -1, i * 3 + 1, 1, 1]);
      tree.createProxy(box, 0, 0, i);
    }
    // Closest-hit search: clip to each leaf's entry distance.
    const visited: number[] = [];
    let closest = Infinity;
    tree.raycast(-5, 0, 0, 1, 0, 0, 1000, (proxy, bound) => {
      const entry = 5 + tree.userData(proxy) * 3;
      visited.push(tree.userData(proxy));
      closest = Math.min(closest, entry);
      return Math.min(bound, entry);
    });
    expect(closest).toBe(5);
    expect(visited[0]).toBe(0);
    expect(visited.length).toBeLessThan(8);
    let calls = 0;
    tree.raycast(-5, 0, 0, 1, 0, 0, 1000, () => {
      calls++;
      return 0;
    });
    expect(calls).toBe(1);
  });

  it("resumes an outer traversal after a query or ray cast from its callback", () => {
    const tree = new DynamicAabbTree();
    const box = new Float64Array(6);
    for (let i = 0; i < 4; i++) {
      box.set([i * 3, -1, -1, i * 3 + 1, 1, 1]);
      tree.createProxy(box, 0, 0, i);
    }
    const empty = new Float64Array([100, 100, 100, 101, 101, 101]);
    const nested = () => {
      tree.query(empty, 0, () => true);
      tree.raycast(0, 50, 0, 1, 0, 0, 10, (_proxy, bound) => bound);
    };
    // A filter that rejects the nearest leaf and queries the tree from its
    // callback must still reach the next one.
    const rayHits: number[] = [];
    tree.raycast(-5, 0, 0, 1, 0, 0, 1000, (proxy, bound) => {
      const id = tree.userData(proxy);
      rayHits.push(id);
      if (id === 0) {
        nested();
        return bound;
      }
      return Math.min(bound, 5 + id * 3);
    });
    expect(rayHits).toEqual([0, 1]);
    const all = new Float64Array([-10, -10, -10, 100, 10, 10]);
    const found: number[] = [];
    tree.query(all, 0, (proxy) => {
      found.push(tree.userData(proxy));
      nested();
      return true;
    });
    expect(found.sort()).toEqual([0, 1, 2, 3]);
  });
});

describe("TreeBroadPhase", () => {
  it("reports every new overlapping pair exactly once", () => {
    const rng = new SeededRandom(8);
    const broadPhase = new TreeBroadPhase({ margin: 0 });
    const boxes: Float64Array[] = [];
    for (let i = 0; i < 200; i++) {
      const box = randomBox(rng, new Float64Array(6));
      boxes.push(box);
      broadPhase.createProxy(box, 0, i);
    }
    const reported = new Set<string>();
    broadPhase.updatePairs((a, b) => {
      const key = a < b ? `${a}:${b}` : `${b}:${a}`;
      expect(reported.has(key)).toBe(false);
      reported.add(key);
    });
    const expected = new Set<string>();
    for (let i = 0; i < boxes.length; i++) {
      for (let j = i + 1; j < boxes.length; j++) {
        if (overlaps(boxes[i]!, boxes[j]!)) expected.add(`${i}:${j}`);
      }
    }
    expect(reported).toEqual(expected);
    let count = 0;
    broadPhase.updatePairs(() => count++);
    expect(count).toBe(0);
  });

  it("reports the pairs of a touched proxy again, once", () => {
    const broadPhase = new TreeBroadPhase({ margin: 0 });
    const box = new Float64Array([0, 0, 0, 1, 1, 1]);
    const a = broadPhase.createProxy(box, 0, 0);
    broadPhase.createProxy(box, 0, 1);
    broadPhase.updatePairs(() => {});
    broadPhase.touchProxy(a);
    broadPhase.touchProxy(a);
    let count = 0;
    broadPhase.updatePairs(() => count++);
    expect(count).toBe(1);
  });
});

describe("DynamicAabbTree in 2D", () => {
  it("matches brute force with perimeter cost and planar boxes", () => {
    const rng = new SeededRandom(12);
    const tree = new DynamicAabbTree(2);
    const boxes = new Map<number, Float64Array>();
    for (let i = 0; i < 500; i++) {
      const box = randomBox(rng, new Float64Array(6));
      box[2] = 0;
      box[5] = 0;
      const proxy = tree.createProxy(box, 0, 0, i);
      boxes.set(proxy, box);
    }
    tree.validate();
    expect(tree.height).toBeLessThanOrEqual(2 * Math.log2(500) + 2);
    const query = new Float64Array([-10, -10, 0, 10, 10, 0]);
    const found = new Set<number>();
    tree.query(query, 0, (proxy) => found.add(proxy) !== undefined);
    expect(found).toEqual(
      new Set([...boxes].filter(([, b]) => overlaps(b, query)).map(([p]) => p)),
    );
  });

  it("ray casts within the plane and along slab boundaries", () => {
    const tree = new DynamicAabbTree(2);
    tree.createProxy(new Float64Array([2, -1, 0, 3, 1, 0]), 0, 0, 7);
    let hit = -1;
    tree.raycast(0, 0, 0, 1, 0, 0, 100, (proxy, bound) => {
      hit = tree.userData(proxy);
      return bound;
    });
    expect(hit).toBe(7);
    hit = -1;
    // Ray exactly on the box's lower y boundary still enters it.
    tree.raycast(0, -1, 0, 1, 0, 0, 100, (proxy, bound) => {
      hit = tree.userData(proxy);
      return bound;
    });
    expect(hit).toBe(7);
  });
});

describe("broad phase mementos", () => {
  it("restores the exact tree so later operations behave identically", () => {
    const rng = new SeededRandom(11);
    const box = new Float64Array(6);
    const a = new TreeBroadPhase();
    const proxies: number[] = [];
    for (let i = 0; i < 200; i++) proxies.push(a.createProxy(randomBox(rng, box), 0, i));
    const pairs = (bp: TreeBroadPhase) => {
      const out: string[] = [];
      bp.updatePairs((x, y) => out.push(`${x}-${y}`));
      return out;
    };
    pairs(a);
    for (let i = 0; i < 50; i++) a.moveProxy(proxies[i]!, randomBox(rng, box), 0);
    const saved = a.saveState();
    // Continue on `a`, then on a fresh broad phase loaded from the save.
    const script = (bp: TreeBroadPhase, seed: number) => {
      const r = new SeededRandom(seed);
      const b = new Float64Array(6);
      for (let i = 50; i < 120; i++) bp.moveProxy(proxies[i]!, randomBox(r, b), 0);
      bp.destroyProxy(proxies[7]!);
      bp.createProxy(randomBox(r, b), 0, 999);
      return pairs(bp);
    };
    const expected = script(a, 5);
    const b = new TreeBroadPhase();
    b.loadState(saved);
    expect(script(b, 5)).toEqual(expected);
    a.loadState(saved);
    expect(script(a, 5)).toEqual(expected);
    expect(b.tree.saveState().root).toBe(a.tree.saveState().root);
  });

  it("rejects corrupted trees", () => {
    const rng = new SeededRandom(2);
    const box = new Float64Array(6);
    const tree = new DynamicAabbTree();
    for (let i = 0; i < 20; i++) tree.createProxy(randomBox(rng, box), 0, 0.1, i);
    const saved = tree.saveState();
    const corrupt = (
      edit: (rows: Record<string, Float64Array | Int32Array | Uint8Array>) => void,
    ) => {
      const state = tree.saveState();
      const rows = Object.fromEntries(
        Object.entries(state.nodes.rows).map(([k, v]) => [k, v.slice()]),
      ) as Record<string, Float64Array | Int32Array | Uint8Array>;
      edit(rows);
      return { ...state, nodes: { ...state.nodes, rows } };
    };
    const fresh = new DynamicAabbTree();
    const root = saved.root;
    // A child pointing back at the root (cycle).
    expect(() => fresh.loadState(corrupt((r) => (r.child1![root] = root)))).toThrow(
      ValidationError,
    );
    // A child index out of range.
    expect(() => fresh.loadState(corrupt((r) => (r.child2![root] = 10_000)))).toThrow(
      ValidationError,
    );
    // A wrong parent link.
    expect(() =>
      fresh.loadState(corrupt((r) => (r.parent![r.child1![root]!] = r.child2![root]!))),
    ).toThrow(ValidationError);
    // A wrong height.
    expect(() => fresh.loadState(corrupt((r) => (r.height![root] = 99)))).toThrow(ValidationError);
    fresh.loadState(saved);
    expect(fresh.proxyCount).toBe(20);
  });
});
