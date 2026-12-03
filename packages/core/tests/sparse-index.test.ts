import { expect, it } from "vitest";
import { SeededRandom, SparseIndex } from "@ningy/physics-core";
it("matches a reference set across randomized structural edits", () => {
  const rng = new SeededRandom(12345),
    index = new SparseIndex(),
    reference = new Set<number>();
  for (let step = 0; step < 3000; step++) {
    const key = rng.nextUint32() % 128;
    if (reference.has(key)) {
      index.remove(key);
      reference.delete(key);
    } else {
      index.add(key);
      reference.add(key);
    }
    expect(index.size).toBe(reference.size);
    if (step % 100 === 0)
      for (let row = 0; row < index.size; row++) {
        expect(index.rowOf(index.keyAt(row))).toBe(row);
        expect(reference.has(index.keyAt(row))).toBe(true);
      }
  }
});
