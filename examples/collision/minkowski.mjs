import { convexHull2D, minkowskiPolygon, createWorld2D, circle } from "@ningy/physics";
const triangle = convexHull2D([
    [-1, -1],
    [1, -1],
    [0, 1],
  ]),
  square = convexHull2D([
    [-0.3, -0.3],
    [0.3, -0.3],
    [0.3, 0.3],
    [-0.3, 0.3],
  ]),
  clearance = minkowskiPolygon(triangle, square, "difference");
const world = createWorld2D({ gravity: [0, 0] });
world.createBody({ type: "static", shape: clearance });
const hit = world.queries.shapeCast(circle(0.05), { position: [-3, 0], angle: 0 }, [6, 0]);
console.log({ clearance: clearance.vertices, firstHit: hit?.fraction });
