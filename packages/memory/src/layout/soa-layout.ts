import type { NumericTypedArray } from "@ningy/physics-core";

/** Element type of one SoA column. */
export type ScalarType = "f64" | "f32" | "i32" | "u32" | "i16" | "u16" | "i8" | "u8";

/** Typed array that backs each scalar type. */
export interface ScalarArrayMap {
  f64: Float64Array;
  f32: Float32Array;
  i32: Int32Array;
  u32: Uint32Array;
  i16: Int16Array;
  u16: Uint16Array;
  i8: Int8Array;
  u8: Uint8Array;
}

/**
 * A field is a scalar type or a fixed-width vector of one (`components`
 * consecutive elements per row, e.g. 3 for a position). Vector fields are
 * stored row-major inside their column: element `c` of row `r` lives at
 * `r * components + c`, keeping one row's vector on one cache line.
 */
export type FieldSpec = ScalarType | { readonly type: ScalarType; readonly components: number };

/** Ordered set of named fields describing one record type. */
export type SoaSchema = Readonly<Record<string, FieldSpec>>;

type FieldScalar<F extends FieldSpec> = F extends ScalarType
  ? F
  : F extends { readonly type: infer T extends ScalarType }
    ? T
    : never;

/** Typed column per field of `S`. */
export type SoaColumns<S extends SoaSchema> = {
  readonly [K in keyof S]: ScalarArrayMap[FieldScalar<S[K]>];
};

const SCALAR_INFO: Readonly<
  Record<
    ScalarType,
    {
      bytes: number;
      create(buffer: ArrayBufferLike, offset: number, length: number): NumericTypedArray;
    }
  >
> = {
  f64: { bytes: 8, create: (b, o, n) => new Float64Array(b, o, n) },
  f32: { bytes: 4, create: (b, o, n) => new Float32Array(b, o, n) },
  i32: { bytes: 4, create: (b, o, n) => new Int32Array(b, o, n) },
  u32: { bytes: 4, create: (b, o, n) => new Uint32Array(b, o, n) },
  i16: { bytes: 2, create: (b, o, n) => new Int16Array(b, o, n) },
  u16: { bytes: 2, create: (b, o, n) => new Uint16Array(b, o, n) },
  i8: { bytes: 1, create: (b, o, n) => new Int8Array(b, o, n) },
  u8: { bytes: 1, create: (b, o, n) => new Uint8Array(b, o, n) },
};

/** Size in bytes of one element of `type`. */
export function scalarBytes(type: ScalarType): number {
  return SCALAR_INFO[type].bytes;
}

/** Typed view of `length` elements of `type` starting at byte `offset`. */
export function createView<K extends ScalarType>(
  type: K,
  buffer: ArrayBufferLike,
  offset: number,
  length: number,
): ScalarArrayMap[K] {
  return SCALAR_INFO[type].create(buffer, offset, length) as ScalarArrayMap[K];
}

/** Column alignment in bytes: one cache line on current desktop and mobile CPUs. */
export const COLUMN_ALIGNMENT = 64;

/** Resolved placement of one field inside the shared buffer. */
export interface FieldLayout {
  readonly name: string;
  readonly type: ScalarType;
  readonly components: number;
  readonly bytesPerElement: number;
}

/** Normalizes a schema into field layouts, validating component counts. */
export function describeFields(schema: SoaSchema): readonly FieldLayout[] {
  return Object.entries(schema).map(([name, spec]) => {
    const type = typeof spec === "string" ? spec : spec.type;
    const components = typeof spec === "string" ? 1 : spec.components;
    if (!Number.isInteger(components) || components < 1) {
      throw new RangeError(`Field "${name}" needs a positive integer component count`);
    }
    return { name, type, components, bytesPerElement: SCALAR_INFO[type].bytes };
  });
}

/** Bytes needed for `capacity` rows with every column aligned to {@link COLUMN_ALIGNMENT}. */
export function soaByteLength(fields: readonly FieldLayout[], capacity: number): number {
  let offset = 0;
  for (const field of fields) {
    offset = alignUp(offset, COLUMN_ALIGNMENT);
    offset += capacity * field.components * field.bytesPerElement;
  }
  return alignUp(offset, COLUMN_ALIGNMENT);
}

/** Creates one typed view per field over `buffer`, laid out for `capacity` rows. */
export function createColumns<S extends SoaSchema>(
  fields: readonly FieldLayout[],
  buffer: ArrayBufferLike,
  capacity: number,
): SoaColumns<S> {
  const columns: Record<string, NumericTypedArray> = {};
  let offset = 0;
  for (const field of fields) {
    offset = alignUp(offset, COLUMN_ALIGNMENT);
    const length = capacity * field.components;
    columns[field.name] = createView(field.type, buffer, offset, length);
    offset += length * field.bytesPerElement;
  }
  return columns as SoaColumns<S>;
}

/** Rounds `value` up to a multiple of the power-of-two `alignment`. */
export function alignUp(value: number, alignment: number): number {
  return (value + alignment - 1) & ~(alignment - 1);
}
