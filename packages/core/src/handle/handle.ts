declare const handleKind: unique symbol;

/**
 * Generational identity packed into one IEEE-754 double.
 *
 * Layout: `generation * 2^24 + index`. The low 24 bits address a slot and the
 * remaining 29 bits count how many times that slot has been recycled. The
 * value stays an exact integer below 2^53, so it round-trips through
 * `Float64Array`, JSON and binary snapshots without loss. Handles of
 * generation < 64 fit in a V8 small integer, so freshly created worlds pay no
 * boxing cost.
 *
 * The `Kind` brand separates entity, body, resource and other identities at
 * compile time; it has no runtime representation.
 */
export type Handle<Kind extends string> = number & { readonly [handleKind]: Kind };

/** Number of low bits that store the slot index. */
export const HANDLE_INDEX_BITS = 24;

/** Exclusive upper bound of slot indices. */
export const HANDLE_INDEX_LIMIT = 2 ** HANDLE_INDEX_BITS;

/** Largest usable slot index. */
export const MAX_HANDLE_INDEX = HANDLE_INDEX_LIMIT - 1;

/** Largest generation; a slot that reaches it is retired instead of recycled. */
export const MAX_HANDLE_GENERATION = 2 ** 29 - 1;

/** Sentinel that never compares equal to a live handle. */
export const NULL_HANDLE = -1;

/** Packs a slot index and generation. Callers guarantee both are in range. */
export function packHandle<Kind extends string>(index: number, generation: number): Handle<Kind> {
  return (generation * HANDLE_INDEX_LIMIT + index) as Handle<Kind>;
}

/**
 * Extracts the slot index. Bitwise AND applies ToInt32, i.e. reduction modulo
 * 2^32, which preserves the low 24 bits of any integer below 2^53.
 */
export function handleIndex(handle: number): number {
  return handle & MAX_HANDLE_INDEX;
}

/** Extracts the generation. Division by a power of two is exact for doubles. */
export function handleGeneration(handle: number): number {
  return Math.floor(handle / HANDLE_INDEX_LIMIT);
}
