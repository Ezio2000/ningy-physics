import { Colliders3D } from "@ningy/physics-collision";
import { sphere } from "@ningy/physics-geometry";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkCollision(count) {
  const c = new Colliders3D(),
    shape = sphere(0.5);
  const x = new Float64Array(count),
    y = new Float64Array(count),
    z = new Float64Array(count);
  for (let i = 0; i < count; i++) {
    c.add(i, shape);
    x[i] = i * 0.9;
  }
  c.sync(c.index, { x, y, z });
  let contacts = 0;
  const visit = () => {
    contacts++;
  };
  const result = measure("collision.sweep", { spheres: count, spacing: 0.9, radius: 0.5 }, () =>
    c.detect(visit),
  );
  if (contacts !== (count - 1) * (result.repetitions + result.warmup))
    throw new Error("Incorrect contact count");
  return result;
}
