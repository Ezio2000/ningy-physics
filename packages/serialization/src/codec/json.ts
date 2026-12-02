import { copyStateValue, stateRecord, hasOwnKey, type StateValue } from "@ningy/physics-core";
const TAG = "$ningy";
function wire(v: StateValue): unknown {
  if (typeof v === "number" && (!Number.isFinite(v) || Object.is(v, -0)))
    return { [TAG]: ["float", Object.is(v, -0) ? "-0" : String(v)] };
  if (v instanceof Uint8Array)
    return { [TAG]: ["bytes", Array.from(v, (b) => b.toString(16).padStart(2, "0")).join("")] };
  if (Array.isArray(v)) return v.map(wire);
  if (v === null || typeof v !== "object") return v;
  const obj = v as Readonly<Record<string, StateValue>>,
    entries = Object.keys(obj)
      .sort()
      .map((k) => [k, wire(obj[k]!)]);
  return hasOwnKey(v, TAG) ? { [TAG]: ["record", entries] } : Object.fromEntries(entries);
}
function unpack(v: unknown): StateValue {
  if (Array.isArray(v)) return v.map(unpack);
  if (v === null || typeof v === "string" || typeof v === "number" || typeof v === "boolean")
    return v;
  const obj = stateRecord(v);
  if (!hasOwnKey(obj, TAG))
    return Object.fromEntries(Object.entries(obj).map(([k, value]) => [k, unpack(value)]));
  const pair = obj[TAG];
  if (Object.keys(obj).length !== 1 || !Array.isArray(pair) || pair.length !== 2)
    throw new TypeError("Invalid JSON state tag");
  if (pair[0] === "bytes" && typeof pair[1] === "string" && /^(?:[0-9a-f]{2})*$/i.test(pair[1])) {
    const out = new Uint8Array(pair[1].length / 2);
    for (let i = 0; i < out.length; i++)
      out[i] = Number.parseInt(pair[1].slice(2 * i, 2 * i + 2), 16);
    return out;
  }
  if (pair[0] === "float") {
    switch (pair[1]) {
      case "-0":
        return -0;
      case "NaN":
        return NaN;
      case "Infinity":
        return Infinity;
      case "-Infinity":
        return -Infinity;
    }
  }
  if (pair[0] === "record" && Array.isArray(pair[1])) {
    const result: Record<string, StateValue> = Object.create(null);
    for (const item of pair[1]) {
      if (
        !Array.isArray(item) ||
        item.length !== 2 ||
        typeof item[0] !== "string" ||
        hasOwnKey(result, item[0])
      )
        throw new TypeError("Invalid escaped record");
      result[item[0]] = unpack(item[1]);
    }
    return result;
  }
  throw new TypeError("Unknown JSON state tag");
}
export function encodeJson(value: unknown): string {
  return JSON.stringify(wire(copyStateValue(value)));
}
export function decodeJson(json: string): StateValue {
  return unpack(JSON.parse(json));
}
