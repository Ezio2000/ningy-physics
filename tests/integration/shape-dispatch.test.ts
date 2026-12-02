import { expect, it } from "vitest";
import {
  createWorld2D,
  createWorld3D,
  PhysicsWorld2D,
  CollisionDispatch,
  circle,
  box3D,
  openWorld,
  saveWorld,
  type DispatchShape,
  type PairWitness,
} from "@ningy/physics";
function algorithm(onVisit: () => void) {
  return {
    distance(a: DispatchShape, b: DispatchShape): PairWitness {
      onVisit();
      if (
        a.type !== "wheel" ||
        b.type !== "circle" ||
        a.shape.kind !== "circle" ||
        b.shape.kind !== "circle"
      )
        throw Error("dispatch orientation");
      const [ax, ay] = a.center,
        [bx, by] = b.center,
        dx = bx - ax,
        dy = by - ay,
        n = Math.hypot(dx, dy),
        x = n ? dx / n : 1,
        y = n ? dy / n : 0;
      return {
        feature: 77,
        distance: n - a.shape.radius - b.shape.radius,
        normal: [x, y, 0],
        pointA: [ax + x * a.shape.radius, ay + y * a.shape.radius, 0],
        pointB: [bx - x * b.shape.radius, by - y * b.shape.radius, 0],
      };
    },
  };
}
const positiveRadius = (v: unknown) => {
  if (typeof v !== "number" || !Number.isFinite(v) || v <= 0) throw new RangeError("radius");
  return v;
};
it("mounts one registered shape multiple times and dispatches both ordered permutations", () => {
  for (const reverse of [true, false]) {
    let calls = 0;
    const dispatch = new CollisionDispatch();
    dispatch.register(
      "wheel",
      "circle",
      algorithm(() => calls++),
    );
    const w = createWorld2D({ gravity: [0, 0] }, { dispatch });
    const factory = w.shapes.register("wheel", positiveRadius, circle),
      shape = factory.create(0.5);
    expect(() => w.shapes.create("wheel", -1)).toThrow();
    expect(() =>
      dispatch.register(
        "circle",
        "wheel",
        algorithm(() => {}),
      ),
    ).toThrow();
    if (reverse) w.createBody({ shape: circle(0.5), position: [0.8, 0] });
    w.createBody({ shape });
    if (!reverse) w.createBody({ shape: circle(0.5), position: [0.8, 0] });
    w.createBody({ shape, position: [5, 0] });
    w.step();
    expect(calls).toBe(1);
    const p = w.getContacts()[0]!;
    expect(p.feature).toBe(77);
    expect(p.normal[0]).toBe(reverse ? -1 : 1);
    expect(() => w.snapshot()).toThrow(/algorithm/i);
  }
});
it("uses a custom distance in CCD and reloads compiled shapes and named rules", () => {
  function strategies() {
    const dispatch = new CollisionDispatch();
    let calls = 0;
    dispatch.register(
      "wheel",
      "circle",
      algorithm(() => calls++),
    );
    return {
      dispatch,
      state: {
        name: "custom-contact/1",
        capture: () => calls,
        restore: (n: unknown) => {
          if (typeof n !== "number") throw new TypeError();
          calls = n;
        },
      },
    };
  }
  const rules = strategies(),
    w = createWorld2D({ timeStep: 0.1, gravity: [0, 0], ccdMode: "sweep" }, rules);
  const tag = w.shapes.register("wheel", positiveRadius, circle).create(0.3);
  w.createBody({ type: "static", shape: circle(0.25), collider: { restitution: 1 } });
  const b = w.createBody({ shape: tag, position: [-3, 0], velocity: [70, 0] });
  const snap = saveWorld(w);
  expect(() => openWorld(snap)).toThrow(/matching world algorithms/);
  const next = openWorld(snap, { algorithms2D: strategies() });
  if (!(next instanceof PhysicsWorld2D)) throw Error("dimension");
  next.step();
  w.step();
  expect(w.toiEvents).toBe(1);
  expect(w.getBody(b).velocity[0]).toBeCloseTo(-70, 8);
  expect(rules.state.capture()).toBeGreaterThan(1);
  expect(saveWorld(next)).toEqual(saveWorld(w));
});
it("uses compiled spatial geometry for mass, queries and archives without the construction factory", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] }),
    shape = w.shapes.register("crate", positiveRadius, (h) => box3D([h, 2 * h, h])).create(0.5);
  const b = w.createBody({ shape, density: 2 });
  expect(w.getMassDistribution(b).mass).toBe(4);
  expect(w.queries.raycast([0, 3, 0], [0, -1, 0], 5)?.distance).toBeCloseTo(2);
  const again = openWorld(saveWorld(w));
  expect(again.bodyCount).toBe(1);
  expect(saveWorld(again)).toEqual(saveWorld(w));
});
