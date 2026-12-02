import {
  copyStateValue,
  integer,
  stateArray,
  stateRecord,
  type StateValue,
  type HandleSnapshot,
} from "@ningy/physics-core";
import type { ComponentStorage } from "../component/component.js";
export interface EntitySnapshot {
  readonly handles: HandleSnapshot;
  readonly order: readonly number[];
}
export interface WorldSnapshot {
  readonly format: "ningy-ecs";
  readonly version: 1;
  readonly entities: EntitySnapshot;
  readonly systems: readonly string[];
  readonly stores: readonly { name: string | null; kind: string; state: StateValue }[];
  readonly resources: StateValue;
}
export interface StoreCodec<S extends ComponentStorage> {
  readonly kind: string;
  save(store: S): StateValue;
  load(store: S, state: StateValue, validate: (key: number) => void): void;
}
export interface StatefulStorage extends ComponentStorage {
  readonly stateKind: string;
  captureState(): StateValue;
  loadState(input: StateValue, validate?: (key: number) => void): void;
}
export function decodeIdentity(input: unknown): EntitySnapshot {
  const data = stateRecord(input),
    handle = stateRecord(data.handles);
  const int = (v: unknown) => {
    if (typeof v !== "number") throw new TypeError("Expected a slot number");
    return integer(v, 0, Number.MAX_SAFE_INTEGER, "slot number");
  };
  return {
    handles: {
      slots: int(handle.slots),
      free: stateArray(handle.free).map(int),
      generations: stateArray(handle.generations).map(int),
    },
    order: stateArray(data.order).map(int),
  };
}
export function readWorldSnapshot(input: unknown): WorldSnapshot {
  const s = stateRecord(input);
  if (s.format !== "ningy-ecs" || s.version !== 1) throw new TypeError("Unsupported ECS snapshot");
  const systems = stateArray(s.systems).map((v) => {
    if (typeof v !== "string") throw new TypeError("Invalid system name");
    return v;
  });
  return {
    format: "ningy-ecs",
    version: 1,
    entities: decodeIdentity(s.entities),
    systems,
    resources: copyStateValue(s.resources),
    stores: stateArray(s.stores).map((item) => {
      const e = stateRecord(item);
      if ((e.name !== null && typeof e.name !== "string") || typeof e.kind !== "string")
        throw new TypeError("Invalid component archive");
      return { name: e.name, kind: e.kind, state: copyStateValue(e.state) };
    }),
  };
}
