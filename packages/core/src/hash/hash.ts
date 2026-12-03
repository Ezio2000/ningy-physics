import { HANDLE_INDEX_LIMIT } from "../handle/handle.js";

/** MurmurHash3 finalizer: a bijective avalanche mix of a 32-bit integer. */
export function mixInt32(value: number): number {
  let h = value | 0;
  h ^= h >>> 16;
  h = Math.imul(h, 0x85ebca6b);
  h ^= h >>> 13;
  h = Math.imul(h, 0xc2b2ae35);
  h ^= h >>> 16;
  return h >>> 0;
}

/** Combines a running hash with one more 32-bit value (boost::hash_combine). */
export function hashCombine(seed: number, value: number): number {
  return (seed ^ (mixInt32(value) + 0x9e3779b9 + (seed << 6) + (seed >>> 2))) >>> 0;
}

/** FNV-1a over bytes, used for state hashes that must be stable across runs. */
export function fnv1a32(bytes: Uint8Array, seed = 0x811c9dc5): number {
  let h = seed >>> 0;
  for (let i = 0; i < bytes.length; i++) {
    h ^= bytes[i]!;
    h = Math.imul(h, 0x01000193);
  }
  return h >>> 0;
}

/**
 * Exact key for the unordered pair of slot indices `{a, b}` (both < 2^24).
 * The result is below 2^48 and therefore an exact double.
 */
export function unorderedPairKey(a: number, b: number): number {
  return a < b ? a * HANDLE_INDEX_LIMIT + b : b * HANDLE_INDEX_LIMIT + a;
}

/** Lower index of a key produced by {@link unorderedPairKey}. */
export function pairKeyFirst(key: number): number {
  return Math.floor(key / HANDLE_INDEX_LIMIT);
}

/** Higher index of a key produced by {@link unorderedPairKey}. */
export function pairKeySecond(key: number): number {
  return key % HANDLE_INDEX_LIMIT;
}
