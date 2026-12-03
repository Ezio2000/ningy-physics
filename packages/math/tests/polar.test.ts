import { expect, it } from "vitest";
import { PolarRotation, axisAngle, Matrix3, Transform3D } from "@ningy/physics-math";
it("extracts the proper rotation under anisotropic stretch, reflection, rank loss and 180 degree rotation", () => {
  const polar = new PolarRotation(),
    out = new Float64Array(9);
  for (const angle of [0, 0.3, 1.5, Math.PI - 1e-12, Math.PI]) {
    const m = Transform3D.matrix({ position: [0, 0, 0], orientation: axisAngle([1, 2, 3], angle) }),
      r: Matrix3 = [m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]];
    for (const z of [0, 0.2, 2.1, -0.1]) {
      const f = Matrix3.multiply(r, [2, 0, 0, 0, 3, 0, 0, 0, z]);
      polar.extract(f, out);
      expect([...out]).toEqual(r.map((x) => expect.closeTo(x, 12)));
    }
  }
  polar.extract(new Float64Array(9), out);
  expect([...out]).toEqual(Matrix3.identity());
});
