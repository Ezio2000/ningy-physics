import { stateRecord, type StateValue } from "@ningy/physics-core";
import {
  ParticleSystem3D,
  ParticleGroupContacts,
  ParticleEmitter,
  type ParticleStageLoader,
} from "@ningy/physics-particles";
import { Fluid3D } from "@ningy/physics-fluid";
import { TetrahedralBody, SoftMesh } from "@ningy/physics-softbody";
import type { PhysicsWorld3D, PhysicsExtension, SavedExtension } from "@ningy/physics-world";
import { ParticleSurface, type ParticleSurfaceOptions } from "@ningy/physics-solver";

export const restoreParticleStage: ParticleStageLoader = (group, kind, state) => {
  switch (kind) {
    case "emitter":
      ParticleEmitter.fromSnapshot(group, state);
      return;
    case "fluid":
      Fluid3D.fromSnapshot(group, state);
      return;
    case "tetrahedral":
      TetrahedralBody.fromSnapshot(group, state);
      return;
    case "soft-mesh":
      SoftMesh.fromSnapshot(group, state);
      return;
    default:
      throw new Error("Unknown particle stage " + kind);
  }
};
function nextName(world: PhysicsWorld3D, prefix: string): string {
  let i = 0;
  while (world.getExtension(prefix + i)) i++;
  return prefix + i;
}
class ParticleConnection implements PhysicsExtension {
  readonly kind = "particle-group";
  readonly stage = "after-substep";
  constructor(
    readonly name: string,
    private readonly world: PhysicsWorld3D,
    public group: ParticleSystem3D,
    private surface: ParticleSurface,
    private readonly loader: ParticleStageLoader,
  ) {}
  step(h: number): void {
    this.group.step(h);
    this.world.resolveParticleContacts(this.group.data, this.surface);
  }
  capture(): StateValue {
    return {
      group: this.group.snapshot(),
      surface: {
        friction: this.surface.friction,
        restitution: this.surface.restitution,
        layer: this.surface.layer,
        mask: this.surface.mask,
      },
    };
  }
  restore(input: StateValue): void {
    const s = stateRecord(input),
      surface = new ParticleSurface(stateRecord(s.surface));
    const group = ParticleSystem3D.fromSnapshot(s.group, this.loader, this.world.backends);
    this.group = group;
    this.surface = surface;
  }
}
/** Attach one material group to the rigid substep clock. Named connections can be referenced by group contacts and restored from archives. */
export function connectParticles(
  world: PhysicsWorld3D,
  particles: ParticleSystem3D,
  options: ParticleSurfaceOptions & {
    readonly name?: string;
    readonly loadStage?: ParticleStageLoader;
  } = {},
): () => void {
  const loader = options.loadStage ?? restoreParticleStage;
  return world.addExtension(
    new ParticleConnection(
      options.name ?? nextName(world, "particles/"),
      world,
      particles,
      new ParticleSurface(options),
      loader,
    ),
    (fresh, entry) => {
      connectParticles(fresh, new ParticleSystem3D(), { name: entry.name, loadStage: loader });
    },
  );
}
export function connectedParticles(world: PhysicsWorld3D, name: string): ParticleSystem3D {
  const e = world.getExtension(name);
  if (!(e instanceof ParticleConnection))
    throw new RangeError("Unknown connected particle group " + name);
  return e.group;
}
interface GroupOptions {
  readonly name?: string;
  readonly friction?: number;
  readonly restitution?: number;
}
class GroupConnection implements PhysicsExtension {
  get dependencies(): readonly string[] {
    return [this.first, this.second];
  }
  readonly kind = "group-contacts";
  readonly stage = "after-substep";
  private contacts: ParticleGroupContacts;
  constructor(
    readonly name: string,
    private readonly world: PhysicsWorld3D,
    private first: string,
    private second: string,
    private friction: number,
    private restitution: number,
  ) {
    this.contacts = this.connect();
  }
  private connect() {
    return new ParticleGroupContacts(
      connectedParticles(this.world, this.first),
      connectedParticles(this.world, this.second),
      { friction: this.friction, restitution: this.restitution },
    );
  }
  step(): void {
    this.contacts.solve();
  }
  capture(): StateValue {
    connectedParticles(this.world, this.first);
    connectedParticles(this.world, this.second);
    return {
      first: this.first,
      second: this.second,
      friction: this.friction,
      restitution: this.restitution,
    };
  }
  restore(input: StateValue): void {
    const s = groupOptions(input);
    this.first = s.first;
    this.second = s.second;
    this.friction = s.friction;
    this.restitution = s.restitution;
    this.contacts = this.connect();
  }
}
function groupOptions(input: StateValue) {
  const s = stateRecord(input);
  if (
    typeof s.first !== "string" ||
    typeof s.second !== "string" ||
    typeof s.friction !== "number" ||
    typeof s.restitution !== "number"
  )
    throw new TypeError("Invalid group coupling state");
  return { first: s.first, second: s.second, friction: s.friction, restitution: s.restitution };
}
export function connectParticleGroups(
  world: PhysicsWorld3D,
  first: string,
  second: string,
  options: GroupOptions = {},
): () => void {
  return world.addExtension(
    new GroupConnection(
      options.name ?? nextName(world, "group-contacts/"),
      world,
      first,
      second,
      options.friction ?? 0.3,
      options.restitution ?? 0,
    ),
    restoreParticleConnection,
  );
}
/** Reinstall a saved particle group or a pair of connected groups. */
export function restoreParticleConnection(world: PhysicsWorld3D, e: SavedExtension): void {
  if (e.kind === "particle-group")
    connectParticles(world, new ParticleSystem3D(), { name: e.name });
  else if (e.kind === "group-contacts") {
    const s = groupOptions(e.state);
    connectParticleGroups(world, s.first, s.second, {
      name: e.name,
      friction: s.friction,
      restitution: s.restitution,
    });
  } else throw new Error("Supply a loader for extension " + e.kind);
}
