import { expect, it } from "vitest";
import {
  DynamicAabbTree,
  SpatialHash,
  UniformGrid,
  BvhBroadPhase,
  StaticDynamicPartition,
  PairCache,
  type BroadPhaseBounds,
} from "@ningy/physics-collision";
function data(n: number) {
  let seed = 42;
  const next = () => (seed = (Math.imul(1664525, seed) + 1013904223) >>> 0) / 2 ** 32;
  const coord = () => Float64Array.from({ length: n }, () => 12 * next() - 6),
    extent = () => Float64Array.from({ length: n }, () => 1.3 * next());
  return {
    x: coord(),
    y: coord(),
    z: coord(),
    extentX: extent(),
    extentY: extent(),
    extentZ: extent(),
    motion: Float64Array.from({ length: n }, (_, i) => (i % 3 ? 2 : 0)),
  };
}
function intersect(f: BroadPhaseBounds, a: number, b: number) {
  return (
    Math.abs(f.x[a]! - f.x[b]!) <= f.extentX[a]! + f.extentX[b]! &&
    Math.abs(f.y[a]! - f.y[b]!) <= f.extentY[a]! + f.extentY[b]! &&
    Math.abs(f.z[a]! - f.z[b]!) <= f.extentZ[a]! + f.extentZ[b]!
  );
}
it("matches exhaustive bounds through additions, migrations, swap reuse and large displacements", () => {
  const f = data(140),
    tree = new DynamicAabbTree(0.2),
    grid = new UniformGrid(0.7, 128),
    algorithms = [
      tree,
      new SpatialHash(0.71, 32),
      grid,
      new BvhBroadPhase(3),
      new StaticDynamicPartition(),
    ];
  for (let frame = 0; frame < 35; frame++) {
    const rows = Array.from({ length: 140 }, (_, i) => i).filter((i) => (i + frame) % 13 > 1);
    for (const i of rows) if (i % 3) f.x[i] = f.x[i]! + Math.sin(i + frame) * 0.16;
    f.extentX[2] = 14;
    f.x[3] = frame % 2 ? 1e25 : 1.1;
    const expected: string[] = [];
    for (let i = 0; i < rows.length; i++)
      for (let j = i + 1; j < rows.length; j++)
        if (intersect(f, rows[i]!, rows[j]!)) expected.push(rows[i] + "/" + rows[j]);
    for (const alg of algorithms) {
      const pairs: string[] = [];
      alg.pairs(f, [...rows].reverse(), (a, b) =>
        pairs.push(Math.min(a, b) + "/" + Math.max(a, b)),
      );
      expect(pairs.sort()).toEqual([...expected].sort());
    }
    expect(tree.height).toBeLessThan(2 * Math.ceil(Math.log2(rows.length)) + 1);
    expect(grid.usesSparseStorage).toBe(true);
  }
});
it("refits fat leaves only outside their margin, bounds height and safely nests range queries", () => {
  const f = data(512);
  f.x.forEach((_v, i) => {
    f.x[i] = i;
    f.y[i] = 0;
    f.z[i] = 0;
    f.extentX[i] = f.extentY[i] = f.extentZ[i] = 0.4;
  });
  const rows = Array.from({ length: 512 }, (_, i) => i),
    tree = new DynamicAabbTree(0.25);
  tree.pairs(f, rows, () => {});
  expect(tree.height).toBeLessThan(13);
  f.x[5] = 5.1;
  tree.pairs(f, rows, () => {});
  expect(tree.reinserts).toBe(0);
  f.x[5] = 5.7;
  tree.pairs(f, rows, () => {});
  expect(tree.reinserts).toBe(1);
  const box = { minX: 0, minY: -1, minZ: -1, maxX: 2, maxY: 1, maxZ: 1 },
    hits: number[] = [];
  tree.query(box, (i) => {
    tree.query(box, () => {});
    hits.push(i);
  });
  expect(hits.sort()).toEqual([0, 1, 2]);
  tree.pairs(f, [], () => {});
  expect(tree.size).toBe(0);
  const partition = new StaticDynamicPartition();
  partition.pairs(f, rows, () => {});
  partition.pairs(f, rows, () => {});
  expect(partition.rebuilds).toBe(1);
  f.x[0] = 99;
  partition.pairs(f, rows, () => {});
  expect(partition.rebuilds).toBe(2);
});
it("deduplicates cell-border pairs and reports pair lifetimes", () => {
  const f = data(3);
  f.x.set([0, 2, 4]);
  f.y.fill(0);
  f.z.fill(0);
  f.extentX.fill(1);
  f.extentY.fill(1);
  f.extentZ.fill(0);
  const grid = new UniformGrid(1, 128),
    cache = new PairCache(),
    events: string[] = [];
  const pass = (rows: number[]) => {
    cache.begin();
    grid.pairs(f, rows, (a, b) => events.push(cache.touch(a, b) + a + b));
    cache.end((a, b) => events.push("end" + a + b));
  };
  pass([0, 1, 2]);
  pass([0, 1]);
  expect(grid.usesSparseStorage).toBe(false);
  expect(events).toEqual(["begin01", "begin12", "persist01", "end12"]);
  expect(cache.size).toBe(1);
});
