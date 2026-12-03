/** Data-only state shared by the ECS, world mementos and portable codecs. */
export type StateValue =
  | null
  | boolean
  | number
  | string
  | Uint8Array
  | readonly StateValue[]
  | { readonly [key: string]: StateValue };
export interface ValueCodec<T> {
  encode(value: T): StateValue;
  decode(value: StateValue): T;
}
export function stateRecord(value: unknown, name = "state"): Record<string, unknown> {
  if (typeof value !== "object" || value === null)
    throw new TypeError("Expected a record for " + name);
  const prototype = Object.getPrototypeOf(value) as object | null;
  if (prototype !== null && Object.getPrototypeOf(prototype) !== null)
    throw new TypeError("Expected a plain record for " + name);
  return value as Record<string, unknown>;
}
export function stateArray(value: unknown, name = "state"): readonly unknown[] {
  if (!Array.isArray(value)) throw new TypeError("Expected an array for " + name);
  return value;
}
/** Takes independent ownership. Typed resources other than bytes require a domain codec. */
export function copyStateValue(value: unknown): StateValue {
  const parents = new Set<object>();
  function copy(node: unknown): StateValue {
    if (
      node === null ||
      typeof node === "boolean" ||
      typeof node === "number" ||
      typeof node === "string"
    )
      return node;
    if (node instanceof Uint8Array) return new Uint8Array(node);
    if (typeof node !== "object" || node === null)
      throw new TypeError("Unsupported snapshot value");
    if (parents.has(node)) throw new TypeError("Cyclic snapshot value");
    parents.add(node);
    let result: StateValue;
    if (Array.isArray(node)) result = Array.from(node, copy);
    else {
      const record = stateRecord(node);
      result = Object.fromEntries(Object.entries(record).map(([k, v]) => [k, copy(v)]));
    }
    parents.delete(node);
    return result;
  }
  return copy(value);
}
