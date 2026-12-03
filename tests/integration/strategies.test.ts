import { expect, it } from "vitest";
import { createWorld2D, circle, AllPairs } from "@ningy/physics";
import { solveContacts2D } from "@ningy/physics-solver";
it("supports an independent broad phase and a solver strategy per world", () => {
  let calls = 0;
  const w = createWorld2D(
    { gravity: [0, 0] },
    {
      broadPhase: new AllPairs(),
      solveContacts: (...args) => {
        calls++;
        solveContacts2D(...args);
      },
    },
  );
  const reference = createWorld2D({ gravity: [0, 0] });
  const scene = (world: typeof w) =>
    [0, 1.9, 12].map((x, i) =>
      world.createBody({ shape: circle(1), position: [x, 0], velocity: [i === 0 ? 1 : 0, 0] }),
    );
  const ids = scene(w),
    other = scene(reference);
  w.step();
  reference.step();
  expect(calls).toBe(1);
  expect(w.candidateCount).toBe(3);
  expect(reference.candidateCount).toBe(1);
  expect(ids.map((id) => w.getBody(id))).toEqual(other.map((id) => reference.getBody(id)));
});
