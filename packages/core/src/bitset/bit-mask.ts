/**
 * 32-bit masks used for collision layers and small flag sets. Bit `i` of a
 * mask is `1 << i`; results are normalized to unsigned integers.
 */
export function bitMaskOf(...bits: readonly number[]): number {
  let mask = 0;
  for (const bit of bits) mask |= 1 << bit;
  return mask >>> 0;
}

export function bitMaskHas(mask: number, bit: number): boolean {
  return (mask & (1 << bit)) !== 0;
}

export function bitMasksOverlap(a: number, b: number): boolean {
  return (a & b) !== 0;
}

/** Mask with every one of the 32 bits set. */
export const ALL_BITS = 0xffffffff;
