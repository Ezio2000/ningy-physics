import { describe, expect, it } from "vitest";
import { StrictMath as S, fnv1a32 } from "@ningy/physics-core";

/** Distance in units in the last place between two doubles of the same sign. */
function ulps(a: number, b: number): number {
  if (Object.is(a, b)) return 0;
  const view = new DataView(new ArrayBuffer(16));
  view.setFloat64(0, a);
  view.setFloat64(8, b);
  const d = view.getBigInt64(0) - view.getBigInt64(8);
  return Number(d < 0n ? -d : d);
}

function lcg(seed: number): () => number {
  let s = seed;
  return () => {
    s = (Math.imul(s, 1664525) + 1013904223) | 0;
    return (s >>> 0) / 4294967296;
  };
}

describe("StrictMath", () => {
  it("stays within one ulp of the host's Math over typical ranges", () => {
    const rnd = lcg(3);
    const cases: [string, (x: number) => number, (x: number) => number, () => number][] = [
      ["sin", S.sin, Math.sin, () => (rnd() - 0.5) * 200],
      ["cos", S.cos, Math.cos, () => (rnd() - 0.5) * 200],
      ["atan", S.atan, Math.atan, () => (rnd() - 0.5) * 50],
      [
        "atan2",
        (x) => S.atan2(x, 1.3 - 0.7 * x),
        (x) => Math.atan2(x, 1.3 - 0.7 * x),
        () => (rnd() - 0.5) * 20,
      ],
      ["acos", S.acos, Math.acos, () => rnd() * 2 - 1],
      ["log", S.log, Math.log, () => Math.exp((rnd() - 0.5) * 60)],
    ];
    for (const [name, strict, host, input] of cases) {
      let worst = 0;
      for (let i = 0; i < 20000; i++) {
        const x = input();
        worst = Math.max(worst, ulps(strict(x), host(x)));
      }
      expect([name, worst <= 1]).toEqual([name, true]);
    }
    expect(S.hypot(3, 4)).toBe(5);
    expect(S.hypot(1, 2, 2)).toBe(3);
    expect(S.hypot(1, 1, 1, 1)).toBe(2);
    expect(S.powInt(1.5, 3)).toBe(1.5 * 1.5 * 1.5);
    expect(S.powInt(7, 0)).toBe(1);
  });

  it("handles special values like the IEEE conventions of fdlibm", () => {
    expect(Object.is(S.sin(-0), -0)).toBe(true);
    expect(S.cos(0)).toBe(1);
    expect(S.sin(Infinity)).toBeNaN();
    expect(S.cos(NaN)).toBeNaN();
    expect(S.atan2(0, -1)).toBe(Math.PI);
    expect(S.atan2(-0, -1)).toBe(-Math.PI);
    expect(Object.is(S.atan2(-0, 1), -0)).toBe(true);
    expect(S.atan2(1, 0)).toBe(Math.PI / 2);
    expect(S.atan2(Infinity, -Infinity)).toBe((3 * Math.PI) / 4);
    expect(S.acos(-1)).toBe(Math.PI);
    expect(S.acos(1)).toBe(0);
    expect(S.acos(1.5)).toBeNaN();
    expect(S.log(0)).toBe(-Infinity);
    expect(S.log(-1)).toBeNaN();
    expect(S.log(1)).toBe(0);
    expect(S.log(5e-324)).toBe(-744.4400719213812);
  });

  it("keeps sin and cos of huge arguments within [-1, 1] and deterministic", () => {
    const inputs = [2 ** 19 * Math.PI, 1e7, -3.3e9, 1e22, -1e300, Number.MAX_VALUE];
    for (const x of inputs) {
      for (const f of [S.sin, S.cos]) {
        const y = f(x);
        expect([x, Math.abs(y) <= 1]).toEqual([x, true]);
        expect(f(x)).toBe(y);
      }
    }
    // Folding by the double nearest 2π is exact, so huge arguments map to it.
    expect(S.sin(1e22)).toBe(S.sin(1e22 % (2 * Math.PI)));
    expect(S.cos(-1e22)).toBe(S.cos(-1e22 % (2 * Math.PI)));
  });

  it("returns pinned bits on every host (the cross-engine contract)", () => {
    const inputs = [0.5, 1, 2, 3, -7.25, 100, 12345.678, 1e5];
    expect(inputs.map(S.sin)).toEqual([
      0.479425538604203, 0.8414709848078965, 0.9092974268256817, 0.1411200080598672,
      -0.8230808790115054, -0.5063656411097588, -0.7040813137533816, 0.03574879797201651,
    ]);
    expect(inputs.map(S.cos)).toEqual([
      0.8775825618903728, 0.5403023058681398, -0.4161468365471424, -0.9899924966004454,
      0.5679241732886949, 0.8623188722876839, 0.7101193587160628, -0.9993608074382124,
    ]);
    expect(inputs.map((x) => S.atan2(x, 1.5 - x))).toEqual([
      0.4636476090008061, 1.1071487177940904, 1.8157749899217608, 2.0344439357957027,
      -0.6919213822388589, 2.348637958961568, 2.356133736496651, 2.3561869901360946,
    ]);
    expect([0.1, 0.5, 0.75, -0.6, -0.99, 0.999].map(S.acos)).toEqual([
      1.4706289056333368, 1.0471975511965979, 0.7227342478134157, 2.214297435588181,
      3.000053180265366, 0.044725087168733454,
    ]);
    expect([0.001, 0.5, 2, 10, 1e10].map(S.log)).toEqual([
      -6.907755278982137, -0.6931471805599453, 0.6931471805599453, 2.302585092994046,
      23.025850929940457,
    ]);
    // A fingerprint over many inputs (little-endian bytes), so any changed bit is caught.
    const rnd = lcg(11);
    const values = new Float64Array(6000);
    for (let i = 0; i < 1000; i++) {
      const x = (rnd() - 0.5) * 100;
      values.set(
        [S.sin(x), S.cos(x), S.atan(x), S.atan2(x, 0.3), S.acos(x / 50), S.log(Math.abs(x) + 1)],
        i * 6,
      );
    }
    expect(fnv1a32(new Uint8Array(values.buffer)).toString(16)).toBe("118cf318");
  });
});
