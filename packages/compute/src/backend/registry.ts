import { integer, stateRecord, copyStateValue, type StateValue } from "@ningy/physics-core";
import type { PositionBackend } from "./positions.js";
export type RegisteredBackendName = `custom/${string}`;
export interface RegisteredBackend extends PositionBackend {
  readonly kind: RegisteredBackendName;
  readonly state?: { capture(): StateValue; restore(data: StateValue): void };
}
interface Factory {
  readonly version: number;
  readonly create: () => RegisteredBackend;
  readonly available: () => boolean;
}
/** Per-owner backend factories. A named version identifies the numerical contract required by an archive. */
export class BackendRegistry {
  /** Copy the registered definitions. Each world builds its own execution state. */
  fork(): BackendRegistry {
    const next = new BackendRegistry();
    for (const [k, v] of this.entries) next.entries.set(k, v);
    return next;
  }
  private readonly entries = new Map<RegisteredBackendName, Factory>();
  register(
    name: RegisteredBackendName,
    version: number,
    create: () => RegisteredBackend,
    available = () => true,
  ): void {
    if (!/^custom\/[a-z][\w.-]*$/i.test(name) || this.entries.has(name))
      throw new RangeError("Invalid or duplicate backend name");
    integer(version, 1, 0x7fffffff, "backend version");
    this.entries.set(name, { version, create, available });
  }
  describe(name: RegisteredBackendName): Factory {
    const f = this.entries.get(name);
    if (!f || !f.available()) throw new RangeError("Unavailable registered backend " + name);
    return f;
  }
  create(name: RegisteredBackendName): RegisteredBackend {
    const backend = this.describe(name).create();
    if (backend.kind !== name || typeof backend.advance !== "function")
      throw new Error("Incorrect registered backend implementation");
    return backend;
  }
  capture(backend: RegisteredBackend): StateValue {
    return {
      name: backend.kind,
      version: this.describe(backend.kind).version,
      state: copyStateValue(backend.state?.capture() ?? null),
    };
  }
  restore(raw: unknown): RegisteredBackend {
    const s = stateRecord(raw);
    if (typeof s.name !== "string" || !s.name.startsWith("custom/"))
      throw new TypeError("Invalid saved compute backend");
    const name = s.name as RegisteredBackendName;
    if (this.describe(name).version !== s.version)
      throw new Error("Incompatible compute backend version");
    const b = this.create(name);
    if (b.state) b.state.restore(copyStateValue(s.state));
    else if (s.state !== null) throw new Error("Unexpected compute state");
    return b;
  }
}
