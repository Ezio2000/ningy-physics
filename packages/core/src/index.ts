export {
  type Handle,
  HANDLE_INDEX_BITS,
  HANDLE_INDEX_LIMIT,
  MAX_HANDLE_INDEX,
  MAX_HANDLE_GENERATION,
  NULL_HANDLE,
  packHandle,
  handleIndex,
  handleGeneration,
} from "./handle/handle.js";
export { HandleTable, type HandleTableState } from "./handle/handle-table.js";
export { SparseSet } from "./collection/sparse-set.js";
export { DenseArray, growTypedArray } from "./collection/dense-array.js";
export { RingBuffer } from "./collection/ring-buffer.js";
export { BinaryHeap, PriorityQueue, type Comparator } from "./collection/binary-heap.js";
export { BitSet, popCount32 } from "./bitset/bit-set.js";
export { bitMaskOf, bitMaskHas, bitMasksOverlap, ALL_BITS } from "./bitset/bit-mask.js";
export {
  mixInt32,
  hashCombine,
  fnv1a32,
  unorderedPairKey,
  pairKeyFirst,
  pairKeySecond,
} from "./hash/hash.js";
export { SeededRandom } from "./random/seeded-random.js";
export { ContractError, ValidationError, assert, unreachable } from "./assertion/assert.js";
export type { Disposable } from "./lifecycle/disposable.js";
export type { NumericTypedArray, TypedArrayConstructor, Mutable } from "./types/typed-array.js";
export type { Entity } from "./types/entity.js";
export {
  encodeState,
  decodeState,
  type StateValue,
  type StateCodecExtension,
} from "./serialization/state-codec.js";
export { encodeUtf8, decodeUtf8 } from "./serialization/utf8.js";
export { StrictMath } from "./math/strict-math.js";
