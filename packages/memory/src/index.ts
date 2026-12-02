export {
  type ScalarType,
  type ScalarArrayMap,
  type FieldSpec,
  type FieldLayout,
  type SoaSchema,
  type SoaColumns,
  COLUMN_ALIGNMENT,
  describeFields,
  soaByteLength,
  createColumns,
  createView,
  scalarBytes,
  alignUp,
} from "./layout/soa-layout.js";
export { SoaBuffer, type SoaBufferOptions } from "./buffer/soa-buffer.js";
export { MemoryStatistics } from "./buffer/memory-statistics.js";
export { SoaStore } from "./storage/soa-store.js";
export { EntityRows } from "./storage/entity-rows.js";
export { BlockAllocator } from "./allocator/block-allocator.js";
export { LinearAllocator, ALLOCATION_ALIGNMENT } from "./allocator/linear-allocator.js";
export { ArenaAllocator, type ArenaMark } from "./allocator/arena-allocator.js";
export { ObjectPool } from "./pool/object-pool.js";
