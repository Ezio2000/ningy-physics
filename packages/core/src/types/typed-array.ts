/** Typed arrays whose elements are JavaScript numbers. */
export type NumericTypedArray =
  | Float64Array
  | Float32Array
  | Int32Array
  | Uint32Array
  | Int16Array
  | Uint16Array
  | Int8Array
  | Uint8Array;

/** Constructor that allocates a zero-filled typed array of a given length. */
export interface TypedArrayConstructor<T extends NumericTypedArray> {
  new (length: number): T;
  readonly BYTES_PER_ELEMENT: number;
}

/** Removes `readonly` from every property, for builders that fill frozen shapes. */
export type Mutable<T> = { -readonly [K in keyof T]: T[K] };
