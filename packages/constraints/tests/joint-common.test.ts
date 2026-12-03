import { describe, expect, it } from "vitest";
import { writeSoftness } from "@ningy/physics-constraints";

describe("writeSoftness", () => {
  it("gives no force at zero frequency", () => {
    const out = new Float64Array(3);
    writeSoftness(0, 0.7, 1 / 60, out, 0);
    expect([...out]).toEqual([0, 0, 1]);
  });

  it("matches one implicit Euler step of a damped spring", () => {
    // Unit mass on a static anchor, starting with accumulated impulse 0:
    // Δv = −massScale·(v + biasRate·C). Implicit Euler of
    // ẍ = −ω²x − 2ζωẋ with x' = C + h·v' gives v' = (v − hω²C) / (1 + hω(hω + 2ζ)).
    const out = new Float64Array(3);
    for (const [hertz, zeta, h] of [
      [2, 0, 1 / 60],
      [5, 0.7, 1 / 240],
      [30, 1, 1 / 30],
    ] as const) {
      writeSoftness(hertz, zeta, h, out, 0);
      const omega = 2 * Math.PI * hertz;
      const C = 0.3;
      const v = -1.2;
      const next = v - out[1]! * (v + out[0]! * C);
      const implicit = (v - h * omega * omega * C) / (1 + h * omega * (h * omega + 2 * zeta));
      expect(next).toBeCloseTo(implicit, 12);
      expect(out[2]!).toBeCloseTo(1 - out[1]!, 15);
    }
  });
});
