import { hashBytes } from "@ningy/physics-core";
import { encodeBinary } from "../codec/binary.js";
/** Reproducibility fingerprint, not an authentication primitive. */
export function byteHash(bytes: Uint8Array): string {
  return (
    bytes.length.toString(16) +
    "-" +
    hashBytes(bytes).toString(16).padStart(8, "0") +
    "-" +
    hashBytes(bytes, 0x9e3779b9).toString(16).padStart(8, "0")
  );
}
export function stateHash(value: unknown): string {
  return byteHash(encodeBinary(value));
}
export interface SnapshotDelta {
  readonly base: string;
  readonly target: string;
  readonly length: number;
  readonly runs: readonly { offset: number; bytes: Uint8Array }[];
}
export function createDelta(base: Uint8Array, target: Uint8Array): SnapshotDelta {
  const runs: { offset: number; bytes: Uint8Array }[] = [];
  let i = 0;
  while (i < target.length) {
    if ((base[i] ?? 0) === target[i]) {
      i++;
      continue;
    }
    const begin = i++;
    while (i < target.length && (base[i] ?? 0) !== target[i]) i++;
    runs.push({ offset: begin, bytes: target.slice(begin, i) });
  }
  return { base: byteHash(base), target: byteHash(target), length: target.length, runs };
}
export function applyDelta(base: Uint8Array, delta: SnapshotDelta): Uint8Array {
  if (byteHash(base) !== delta.base) throw new Error("Snapshot delta base mismatch");
  if (!Number.isSafeInteger(delta.length) || delta.length < 0 || delta.length > 0xffffffff)
    throw new RangeError("Invalid delta length");
  const next = new Uint8Array(delta.length);
  next.set(base.subarray(0, Math.min(base.length, next.length)));
  let end = 0;
  for (const run of delta.runs) {
    if (
      !Number.isInteger(run.offset) ||
      run.offset < end ||
      !(run.bytes instanceof Uint8Array) ||
      !run.bytes.length ||
      run.offset + run.bytes.length > next.length
    )
      throw new RangeError("Invalid delta span");
    next.set(run.bytes, run.offset);
    end = run.offset + run.bytes.length;
  }
  if (byteHash(next) !== delta.target) throw new Error("Snapshot delta target mismatch");
  return next;
}
