import { ConvexProxy, ConvexQuery, portalIntersection } from "@ningy/physics-collision";
import { box3D } from "@ningy/physics-geometry";
import { axisAngle } from "@ningy/physics-math";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkConvex(count = 400) {
  const query = new ConvexQuery(),
    box = box3D([1, 0.5, 0.6]),
    a = ConvexProxy.spatial(box),
    b = Array.from({ length: count }, (_, i) =>
      ConvexProxy.spatial(box, {
        position: [Math.sin(i) * 2.8, Math.cos(i * 0.4) * 1.2, i % 2],
        orientation: axisAngle([1, 0.5, 0.2], i / 9),
      }),
    );
  return [
    measure("collision.gjk-epa", { count }, () => {
      for (const p of b) query.distance(a, p);
    }),
    measure("collision.mpr", { count }, () => {
      for (const p of b) portalIntersection(a, p, query);
    }),
  ];
}
