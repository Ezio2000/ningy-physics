import { createPositionBackend } from "@ningy/physics-compute";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkPositions(kind, count = 100000) {
  const field = () => new Float64Array(count),
    p = {
      x: field(),
      y: field(),
      z: field(),
      vx: field().fill(0.3),
      vy: field().fill(0.5),
      vz: field().fill(1),
    },
    m = field().fill(1),
    backend = createPositionBackend(kind);
  return measure(
    "compute.positions",
    { backend: backend.kind, rows: count, dimension: 3, includesCopies: true },
    () => backend.advance(p, count, 1 / 60, m),
  );
}
