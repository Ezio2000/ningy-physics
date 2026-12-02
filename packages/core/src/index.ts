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
export { HandleTable } from "./handle/handle-table.js";
export { DenseArray, growTypedArray } from "./collection/dense-array.js";
export { ContractError, ValidationError, assert, unreachable } from "./assertion/assert.js";
export type { Disposable } from "./lifecycle/disposable.js";
export type { NumericTypedArray, TypedArrayConstructor, Mutable } from "./types/typed-array.js";
