import { integer, nonnegative, stateRecord, type StateValue } from "@ningy/physics-core";
import { ParticleSystem2D, PlanarEmitter, type PlanarStageLoader } from "@ningy/physics-particles";
import { Fluid2D } from "@ningy/physics-fluid";
import { couplePlanarEdges, SoftMesh2D } from "@ningy/physics-softbody";
import { ParticleSurface, type ParticleSurfaceOptions } from "@ningy/physics-solver";
import type { PhysicsWorld2D, PhysicsExtension, SavedExtension } from "@ningy/physics-world";
export const restorePlanarStage: PlanarStageLoader = (group, kind, state) => {
  switch (kind) {
    case "planar-emitter":
      PlanarEmitter.fromSnapshot(group, state);
      return;
    case "planar-mesh":
      SoftMesh2D.fromSnapshot(group, state);
      return;
    case "planar-fluid":
      Fluid2D.fromSnapshot(group, state);
      return;
    default:
      throw new RangeError("Unknown planar stage " + kind);
  }
};
class PlanarConnection implements PhysicsExtension {
  readonly kind = "planar-particle-group";
  readonly stage = "after-substep";
  constructor(
    readonly name: string,
    private world: PhysicsWorld2D,
    public group: ParticleSystem2D,
    private surface: ParticleSurface,
    private loader: PlanarStageLoader,
  ) {}
  step(h: number): void {
    this.group.step(h);
    this.world.resolveParticleContacts(this.group.data, this.surface);
  }
  capture(): StateValue {
    const s = this.surface;
    return {
      group: this.group.snapshot(),
      surface: { friction: s.friction, restitution: s.restitution, layer: s.layer, mask: s.mask },
    };
  }
  restore(raw: StateValue): void {
    const s = stateRecord(raw);
    const group = ParticleSystem2D.fromSnapshot(s.group, this.loader, this.world.backends);
    this.surface = new ParticleSurface(stateRecord(s.surface));
    this.group = group;
  }
}
export function connectParticles2D(
  world: PhysicsWorld2D,
  particles: ParticleSystem2D,
  options: ParticleSurfaceOptions & {
    readonly name?: string;
    readonly loader?: PlanarStageLoader;
  } = {},
): () => void {
  let i = 0;
  while (world.getExtension("planar-group-" + i)) i++;
  const loader = options.loader ?? restorePlanarStage;
  return world.addExtension(
    new PlanarConnection(
      options.name ?? "planar-group-" + i,
      world,
      particles,
      new ParticleSurface(options),
      loader,
    ),
    (target, entry) => {
      connectParticles2D(target, new ParticleSystem2D(), { name: entry.name, loader });
    },
  );
}
export function connectedParticles2D(world: PhysicsWorld2D, name: string): ParticleSystem2D {
  const c = world.getExtension(name);
  if (!(c instanceof PlanarConnection)) throw new RangeError("Unknown planar group");
  return c.group;
}
type BoundaryOptions = { meshIndex?: number; thickness?: number; friction?: number };
export function connectPlanarBoundary(
  world: PhysicsWorld2D,
  name: string,
  meshGroup: string,
  otherGroup: string,
  options: BoundaryOptions = {},
): () => void {
  return installBoundary(world, name, meshGroup, otherGroup, options, true);
}
function installBoundary(
  world: PhysicsWorld2D,
  name: string,
  meshGroup: string,
  otherGroup: string,
  options: BoundaryOptions,
  verify: boolean,
): () => void {
  if (meshGroup === otherGroup) throw new RangeError("Boundary requires two groups");
  const meshIndex = integer(options.meshIndex ?? 0, 0, 0x7fffffff, "mesh index"),
    thickness = nonnegative(options.thickness ?? 0, "edge thickness"),
    friction = nonnegative(options.friction ?? 0, "edge friction");
  const mesh = () => {
    const m = connectedParticles2D(world, meshGroup).stagesOf("planar-mesh")[meshIndex];
    if (!(m instanceof SoftMesh2D)) throw new RangeError("Missing planar soft mesh");
    return m;
  };
  if (verify) mesh();
  connectedParticles2D(world, otherGroup);
  return world.addExtension(
    {
      name,
      kind: "planar-edge-boundary",
      stage: "after-substep",
      after: [meshGroup, otherGroup],
      dependencies: [meshGroup, otherGroup],
      step: () => {
        couplePlanarEdges(mesh(), connectedParticles2D(world, otherGroup), thickness, friction);
      },
      capture: () => ({ meshGroup, otherGroup, meshIndex, thickness, friction }),
      restore(raw) {
        mesh();
        const s = stateRecord(raw);
        if (
          s.meshGroup !== meshGroup ||
          s.otherGroup !== otherGroup ||
          s.meshIndex !== meshIndex ||
          s.thickness !== thickness ||
          s.friction !== friction
        )
          throw new RangeError("Planar boundary settings differ");
      },
    },
    (target, entry) => restorePlanarExtensions(target, [entry]),
  );
}
export function restorePlanarExtensions(
  world: PhysicsWorld2D,
  entries: readonly SavedExtension[],
): void {
  for (const e of entries) {
    if (e.kind === "planar-edge-boundary") {
      const s = stateRecord(e.state);
      if (
        typeof s.meshGroup !== "string" ||
        typeof s.otherGroup !== "string" ||
        typeof s.meshIndex !== "number" ||
        typeof s.thickness !== "number" ||
        typeof s.friction !== "number"
      )
        throw new RangeError("Invalid planar boundary settings");
      installBoundary(
        world,
        e.name,
        s.meshGroup,
        s.otherGroup,
        { meshIndex: s.meshIndex, thickness: s.thickness, friction: s.friction },
        false,
      );
      continue;
    }
    if (e.kind !== "planar-particle-group")
      throw new RangeError("Unknown planar extension " + e.kind);
    connectParticles2D(world, new ParticleSystem2D(), { name: e.name });
  }
}
