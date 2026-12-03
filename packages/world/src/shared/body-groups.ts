import { Configuration, type Values } from "@ningy/physics-config";
import { bodyParameters, type BodyParameters } from "@ningy/physics-dynamics";
import { copyStateValue, stateRecord, stateArray, type StateValue } from "@ningy/physics-core";
type Layer = Configuration<typeof bodyParameters>;
interface Member {
  group: string | undefined;
  layer: Layer;
}
/** A named group's effective parameters are compiled into the dense body columns when edited. */
export class BodyGroups {
  private root = new Configuration(bodyParameters, "engine");
  private groups = new Map<string, Layer>();
  private members = new Map<number, Member>();
  constructor(
    private readonly write: (key: number, settings: Values<typeof bodyParameters>) => void,
    private readonly validate: (patch: BodyParameters) => void,
  ) {}
  create(name: string, defaults: BodyParameters = {}): void {
    if (!name || this.groups.has(name)) throw new Error("Invalid or duplicate body group");
    this.validate(defaults);
    const layer = this.root.child("group");
    layer.update(defaults);
    this.groups.set(name, layer);
  }
  configure(name: string, patch: BodyParameters): void {
    this.validate(patch);
    this.parent(name).update(patch);
    for (const [key, m] of this.members) if (m.group === name) this.write(key, m.layer.resolve());
  }
  groupOf(key: number): string | undefined {
    return this.members.get(key)?.group;
  }
  membersOf(name: string): number[] {
    this.parent(name);
    return [...this.members].filter(([, m]) => m.group === name).map(([key]) => key);
  }
  groupSettings(name: string) {
    return this.parent(name).resolve();
  }
  groupOverrides(name: string) {
    return this.parent(name).snapshot().overrides;
  }
  bodyOverrides(key: number): Readonly<BodyParameters> {
    return this.members.get(key)?.layer.snapshot().overrides ?? {};
  }
  replaceGroup(name: string, patch: BodyParameters): void {
    this.validate(patch);
    const l = this.parent(name);
    l.replace(patch);
    for (const [k, m] of this.members) if (m.group === name) this.write(k, m.layer.resolve());
  }
  replaceBody(key: number, patch: BodyParameters): void {
    this.attach(key, this.members.get(key)?.group, patch);
  }
  private parent(group: string | undefined): Layer {
    if (group === undefined) return this.root;
    const layer = this.groups.get(group);
    if (!layer) throw new RangeError("Unknown body group " + group);
    return layer;
  }
  attach(key: number, group: string | undefined, patch: BodyParameters = {}): void {
    const layer = this.parent(group).child("object");
    this.validate(patch);
    layer.update(patch);
    if (group !== undefined || Object.keys(patch).length) this.members.set(key, { group, layer });
    else this.members.delete(key);
    this.write(key, layer.resolve());
  }
  assign(key: number, group: string | undefined): void {
    this.attach(key, group, this.members.get(key)?.layer.snapshot().overrides ?? {});
  }
  edit(key: number, patch: BodyParameters): void {
    this.validate(patch);
    const m = this.members.get(key);
    if (!m) {
      this.attach(key, undefined, patch);
      return;
    }
    m.layer.update(patch);
    this.write(key, m.layer.resolve());
  }
  reset(key: number, fields: (keyof BodyParameters)[]): void {
    const m = this.members.get(key);
    if (!m) return;
    m.layer.reset(...fields);
    this.write(key, m.layer.resolve());
  }
  settings(key: number): Values<typeof bodyParameters> {
    return this.members.get(key)?.layer.resolve() ?? this.root.resolve();
  }
  forget(key: number): void {
    this.members.delete(key);
  }
  capture(): StateValue {
    return copyStateValue({
      groups: [...this.groups].map(([name, l]) => [name, l.snapshot().overrides]),
      members: [...this.members].map(([key, m]) => [
        key,
        m.group ?? null,
        m.layer.snapshot().overrides,
      ]),
    });
  }
  restore(input: unknown, valid: (key: number) => void): void {
    if (input === undefined) return;
    const s = stateRecord(input);
    for (const raw of stateArray(s.groups)) {
      const [name, opts] = stateArray(raw);
      if (typeof name !== "string") throw new TypeError("Invalid body group");
      this.create(name, stateRecord(opts));
    }
    for (const raw of stateArray(s.members)) {
      const [key, g, opts] = stateArray(raw);
      if (typeof key !== "number" || (g !== null && typeof g !== "string") || this.members.has(key))
        throw new TypeError("Invalid group membership");
      valid(key);
      const group = g ?? undefined,
        layer = this.parent(group).child("object");
      layer.update(stateRecord(opts));
      this.validate(layer.resolve());
      this.members.set(key, { group, layer });
    }
  }
}
