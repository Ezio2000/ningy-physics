import { expect, it } from "vitest";
import { createWorld2D, circle, halfSpace2D } from "@ningy/physics";
function simulate(frames: number[]) {
  const w = createWorld2D({ timeStep: 1 / 120, substeps: 2 });
  w.createBody({ type: "static", shape: halfSpace2D([0, 1]) });
  const ids = Array.from({ length: 12 }, (_, i) =>
    w.createBody({ position: [i % 3, 1 + Math.floor(i / 3) * 0.75], shape: circle(0.4) }),
  );
  for (const delta of frames) w.advance(delta);
  return {
    ticks: w.stepCount,
    bodies: ids.map((id) => w.getBody(id)),
    contacts: w.getContacts().map((c) => [c.a.index, c.b.index, c.normalImpulse]),
  };
}
it("produces identical states across render schedules on the same runtime", () => {
  const regular = simulate(Array<number>(120).fill(1 / 60));
  expect(regular.ticks).toBe(240);
  expect(simulate(Array<number>(240).fill(1 / 120))).toEqual(regular);
  expect(simulate(Array.from({ length: 80 }, () => [1 / 120, 1 / 60]).flat())).toEqual(regular);
});
