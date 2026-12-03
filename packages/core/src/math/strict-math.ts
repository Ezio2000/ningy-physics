/**
 * Deterministic elementary functions (after Java's StrictMath).
 *
 * ECMAScript requires + − × ÷ and `Math.sqrt` to be correctly rounded, but
 * not `sin`, `cos`, `atan2`, `acos`, `log`, `hypot` or `**`: engines use
 * different approximations, and measured V8, SpiderMonkey and
 * JavaScriptCore results differ in the last bits. Simulations that call
 * them then diverge between browsers, which breaks bit-exact snapshots,
 * replays and rollback across hosts.
 *
 * These functions are the fdlibm algorithms (as in musl libc) written with
 * correctly rounded operations only, so every conforming engine returns the
 * same bits. Accuracy is below one ulp like fdlibm's; `sin` and `cos` reduce
 * arguments with a three-part π/2, accurate for |x| < 2^20·π/2. Larger
 * arguments are first folded exactly by the double nearest 2π, which keeps
 * results in [−1, 1] and deterministic but not accurate. Word access uses an explicit little-endian
 * DataView, so results do not depend on the host's byte order either.
 */

const WORDS = new DataView(new ArrayBuffer(8));

function highWord(x: number): number {
  WORDS.setFloat64(0, x, true);
  return WORDS.getUint32(4, true);
}

/** x with its low 32 bits cleared. */
function clearLowWord(x: number): number {
  WORDS.setFloat64(0, x, true);
  WORDS.setUint32(0, 0, true);
  return WORDS.getFloat64(0, true);
}

function fromWords(high: number, low: number): number {
  WORDS.setUint32(4, high >>> 0, true);
  WORDS.setUint32(0, low >>> 0, true);
  return WORDS.getFloat64(0, true);
}

function lowWord(x: number): number {
  WORDS.setFloat64(0, x, true);
  return WORDS.getUint32(0, true);
}

// ------------------------------------------------------------ sin and cos

const S1 = -1.66666666666666324348e-1;
const S2 = 8.33333333332248946124e-3;
const S3 = -1.98412698298579493134e-4;
const S4 = 2.75573137070700676789e-6;
const S5 = -2.50507602534068634195e-8;
const S6 = 1.58969099521155010221e-10;

/** sin(x + y) on [−π/4, π/4]; y is the tail of the reduced argument. */
function kernelSin(x: number, y: number, hasTail: boolean): number {
  const z = x * x;
  const w = z * z;
  const r = S2 + z * (S3 + z * S4) + z * w * (S5 + z * S6);
  const v = z * x;
  if (!hasTail) return x + v * (S1 + z * r);
  return x - (z * (0.5 * y - v * r) - y - v * S1);
}

const C1 = 4.16666666666666019037e-2;
const C2 = -1.38888888888741095749e-3;
const C3 = 2.48015872894767294178e-5;
const C4 = -2.75573143513906633035e-7;
const C5 = 2.0875723212981748279e-9;
const C6 = -1.13596475577881948265e-11;

/** cos(x + y) on [−π/4, π/4]. */
function kernelCos(x: number, y: number): number {
  const z = x * x;
  const w = z * z;
  const r = z * (C1 + z * (C2 + z * C3)) + w * w * (C4 + z * (C5 + z * C6));
  const hz = 0.5 * z;
  const v = 1 - hz;
  return v + (1 - v - hz + (z * r - x * y));
}

const TO_INT = 6755399441055744; // 1.5 / 2^-52: adding and subtracting rounds to an integer.
const INV_PIO2 = 6.36619772367581382433e-1;
const PIO2_1 = 1.57079632673412561417;
const PIO2_2 = 6.0771005063039659766e-11;
const PIO2_3 = 2.0222662487111664558e-21;
const PIO2_3T = 8.47842766036889956997e-32;
const QUARTER_PI = 7.85398163397448278999e-1;
/** Bound of the three-part reduction, which needs round 1 to be exact (|n| < 2^20). */
const EXACT_REDUCTION_LIMIT = 2 ** 19 * Math.PI;
const TWO_PI = 2 * Math.PI;

/** Reduction x = n·π/2 + (y0 + y1); returns n mod 4 and writes y0, y1. */
const REDUCED = new Float64Array(2);
function reduce(input: number): number {
  // Beyond the exact range, round 1 is inexact and y0 is no longer small, so
  // the kernels would leave [−1, 1]. Fold x into (−2π, 2π) first: `%` is exact
  // in IEEE 754, hence identical on every engine, so the result stays bounded
  // and deterministic. It is not accurate: the error of the double nearest 2π
  // grows with x / 2π. Full Payne–Hanek reduction is not needed by the engine.
  const x = Math.abs(input) < EXACT_REDUCTION_LIMIT ? input : input % TWO_PI;
  const fn = x * INV_PIO2 + TO_INT - TO_INT;
  // Three rounds with π/2 split into 33-bit parts: good to 151 bits.
  // Round 1 (x − fn·pio2_1, exact for |fn| < 2^20) is refined by rounds 2 and 3.
  // Round 2 subtracts fn·pio2_2; its tail is superseded by round 3's.
  let r = x - fn * PIO2_1;
  r -= fn * PIO2_2;
  const t = r;
  let w = fn * PIO2_3;
  r = t - w;
  w = fn * PIO2_3T - (t - r - w);
  const y0 = r - w;
  REDUCED[0] = y0;
  REDUCED[1] = r - y0 - w;
  return ((fn % 4) + 4) % 4;
}

function sin(x: number): number {
  const a = Math.abs(x);
  if (a <= QUARTER_PI) return a < 1.4901161193847656e-8 ? x : kernelSin(x, 0, false);
  if (!Number.isFinite(x)) return NaN;
  const n = reduce(x);
  const y0 = REDUCED[0]!;
  const y1 = REDUCED[1]!;
  switch (n) {
    case 0:
      return kernelSin(y0, y1, true);
    case 1:
      return kernelCos(y0, y1);
    case 2:
      return -kernelSin(y0, y1, true);
    default:
      return -kernelCos(y0, y1);
  }
}

function cos(x: number): number {
  const a = Math.abs(x);
  if (a <= QUARTER_PI) return a < 7.450580596923828e-9 ? 1 : kernelCos(x, 0);
  if (!Number.isFinite(x)) return NaN;
  const n = reduce(x);
  const y0 = REDUCED[0]!;
  const y1 = REDUCED[1]!;
  switch (n) {
    case 0:
      return kernelCos(y0, y1);
    case 1:
      return -kernelSin(y0, y1, true);
    case 2:
      return -kernelCos(y0, y1);
    default:
      return kernelSin(y0, y1, true);
  }
}

// ------------------------------------------------------------- atan, atan2

const ATAN_HI = [
  4.63647609000806093515e-1, 7.85398163397448278999e-1, 9.82793723247329054082e-1,
  1.570796326794896558,
] as const;
const ATAN_LO = [
  2.26987774529616870924e-17, 3.06161699786838301793e-17, 1.39033110312309984516e-17,
  6.12323399573676603587e-17,
] as const;
const AT = [
  3.33333333333329318027e-1, -1.99999999998764832476e-1, 1.42857142725034663711e-1,
  -1.1111110405462355788e-1, 9.09088713343650656196e-2, -7.69187620504482999495e-2,
  6.66107313738753120669e-2, -5.83357013379057348645e-2, 4.97687799461593236017e-2,
  -3.6531572744216915527e-2, 1.62858201153657823623e-2,
] as const;

function atan(input: number): number {
  if (Number.isNaN(input)) return NaN;
  const sign = input < 0 || Object.is(input, -0) ? -1 : 1;
  let x = Math.abs(input);
  if (x >= 7.378697629483821e19) return sign * (ATAN_HI[3] + ATAN_LO[3]); // 2^66
  let id: number;
  if (x < 0.4375) {
    if (x < 3.725290298461914e-9) return input; // 2^-28
    id = -1;
  } else if (x < 1.1875) {
    if (x < 0.6875) {
      id = 0;
      x = (2 * x - 1) / (2 + x);
    } else {
      id = 1;
      x = (x - 1) / (x + 1);
    }
  } else if (x < 2.4375) {
    id = 2;
    x = (x - 1.5) / (1 + 1.5 * x);
  } else {
    id = 3;
    x = -1 / x;
  }
  const z = x * x;
  const w = z * z;
  const s1 = z * (AT[0] + w * (AT[2] + w * (AT[4] + w * (AT[6] + w * (AT[8] + w * AT[10])))));
  const s2 = w * (AT[1] + w * (AT[3] + w * (AT[5] + w * (AT[7] + w * AT[9]))));
  if (id < 0) return sign * (x - x * (s1 + s2));
  const result = ATAN_HI[id]! - (x * (s1 + s2) - ATAN_LO[id]! - x);
  return sign * result;
}

const PI = Math.PI;
const PI_LO = 1.2246467991473532e-16;
const PI_O_2 = Math.PI / 2;
const PI_O_4 = Math.PI / 4;

function atan2(y: number, x: number): number {
  if (Number.isNaN(x) || Number.isNaN(y)) return NaN;
  if (x === 1) return atan(y);
  const isYNegative = y < 0 || Object.is(y, -0);
  const isXNegative = x < 0 || Object.is(x, -0);
  if (y === 0) return isXNegative ? (isYNegative ? -PI : PI) : y;
  if (x === 0) return isYNegative ? -PI_O_2 : PI_O_2;
  if (x === Infinity || x === -Infinity) {
    if (y === Infinity || y === -Infinity) {
      const angle = x > 0 ? PI_O_4 : 3 * PI_O_4;
      return isYNegative ? -angle : angle;
    }
    return x > 0 ? (isYNegative ? -0 : 0) : isYNegative ? -PI : PI;
  }
  if (y === Infinity || y === -Infinity) return isYNegative ? -PI_O_2 : PI_O_2;
  const ratio = Math.abs(y / x);
  let z: number;
  if (ratio > 1.152921504606847e18)
    z = PI_O_2 + 0.5 * PI_LO; // 2^60
  else if (isXNegative && ratio < 8.673617379884035e-19)
    z = 0; // 2^-60
  else z = atan(ratio);
  if (!isXNegative) return isYNegative ? -z : z;
  return isYNegative ? z - PI_LO - PI : PI - (z - PI_LO);
}

// -------------------------------------------------------------------- acos

const PIO2_HI = 1.570796326794896558;
const PIO2_LO = 6.12323399573676603587e-17;
const PS0 = 1.66666666666666657415e-1;
const PS1 = -3.25565818622400915405e-1;
const PS2 = 2.01212532134862925881e-1;
const PS3 = -4.00555345006794114027e-2;
const PS4 = 7.91534994289814532176e-4;
const PS5 = 3.4793310759602116757e-5;
const QS1 = -2.40339491173441421878;
const QS2 = 2.02094576023350569471;
const QS3 = -6.8828397160545329303e-1;
const QS4 = 7.70381505559019352791e-2;

function acosRatio(z: number): number {
  const p = z * (PS0 + z * (PS1 + z * (PS2 + z * (PS3 + z * (PS4 + z * PS5)))));
  const q = 1 + z * (QS1 + z * (QS2 + z * (QS3 + z * QS4)));
  return p / q;
}

function acos(x: number): number {
  const a = Math.abs(x);
  if (!(a <= 1)) return NaN;
  if (a === 1) return x > 0 ? 0 : 2 * PIO2_HI;
  if (a < 0.5) {
    if (a <= 6.938893903907228e-18) return PIO2_HI; // 2^-57
    return PIO2_HI - (x - (PIO2_LO - x * acosRatio(x * x)));
  }
  if (x < 0) {
    const z = (1 + x) * 0.5;
    const s = Math.sqrt(z);
    const w = acosRatio(z) * s - PIO2_LO;
    return 2 * (PIO2_HI - (s + w));
  }
  const z = (1 - x) * 0.5;
  const s = Math.sqrt(z);
  const df = clearLowWord(s);
  const c = (z - df * df) / (s + df);
  const w = acosRatio(z) * s + c;
  return 2 * (df + w);
}

// --------------------------------------------------------------------- log

const LN2_HI = 6.9314718036912381649e-1;
const LN2_LO = 1.90821492927058770002e-10;
const LG1 = 6.66666666666673513e-1;
const LG2 = 3.999999999940941908e-1;
const LG3 = 2.857142874366239149e-1;
const LG4 = 2.222219843214978396e-1;
const LG5 = 1.818357216161805012e-1;
const LG6 = 1.531383769920937332e-1;
const LG7 = 1.479819860511658591e-1;

function log(input: number): number {
  let x = input;
  if (Number.isNaN(x) || x < 0) return NaN;
  if (x === 0) return -Infinity;
  if (x === Infinity) return Infinity;
  if (x === 1) return 0;
  let k = 0;
  let hx = highWord(x);
  if (hx < 0x00100000) {
    // Subnormal: scale up by 2^54.
    k -= 54;
    x *= 18014398509481984;
    hx = highWord(x);
  }
  // Reduce x into [√2/2, √2).
  hx += 0x3ff00000 - 0x3fe6a09e;
  k += (hx >>> 20) - 0x3ff;
  hx = (hx & 0x000fffff) + 0x3fe6a09e;
  x = fromWords(hx, lowWord(x));
  const f = x - 1;
  const hfsq = 0.5 * f * f;
  const s = f / (2 + f);
  const z = s * s;
  const w = z * z;
  const t1 = w * (LG2 + w * (LG4 + w * LG6));
  const t2 = z * (LG1 + w * (LG3 + w * (LG5 + w * LG7)));
  const r = t2 + t1;
  return s * (hfsq + r) + k * LN2_LO - hfsq + f + k * LN2_HI;
}

// ---------------------------------------------------------- hypot and pow

/**
 * √(a² + b² + c² + d²) with correctly rounded operations. Unlike
 * `Math.hypot` it does not rescale to avoid overflow (magnitudes beyond
 * about 1e154 overflow), which physics values do not reach.
 */
function hypot(a: number, b: number, c = 0, d = 0): number {
  return Math.sqrt(a * a + b * b + c * c + d * d);
}

/** x^n for an integer n ≥ 0 by repeated multiplication (left to right). */
function powInt(x: number, n: number): number {
  let result = 1;
  for (let i = 0; i < n; i++) result *= x;
  return result;
}

/** Deterministic elementary functions; see the module comment. */
export const StrictMath = Object.freeze({ sin, cos, atan, atan2, acos, log, hypot, powInt });
