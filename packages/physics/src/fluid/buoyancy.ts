import {
  copyStateValue,
  stateRecord,
  stateArray,
  nonnegative,
  positive,
  type StateValue,
} from "@ningy/physics-core";
import { checkVector, Transform3D, Vector3 } from "@ningy/physics-math";
import { Fluid3D } from "@ningy/physics-fluid";
import type {
  PhysicsWorld3D,
  BodyId,
  PhysicsExtension,
  SavedExtension,
} from "@ningy/physics-world";
import { connectedParticles } from "../particles/connect.js";
export interface DisplacedVolume {
  readonly localPoint: Vector3;
  readonly volume: number;
}
export interface BuoyancyOptions {
  readonly body: BodyId;
  readonly particleGroup: string;
  readonly fluid: string;
  readonly samples: readonly DisplacedVolume[];
  readonly drag?: number;
}
/** Integrate displaced liquid mass over rigid-body quadrature points and react on the supporting fluid particles. */
export class Buoyancy implements PhysicsExtension {
  readonly kind = "buoyancy";
  readonly stage = "after-substep";
  readonly dependencies: readonly string[];
  readonly bodies: readonly BodyId[];
  private readonly samples: DisplacedVolume[];
  private readonly drag: number;
  private fluid: Fluid3D | undefined;
  private release: (() => void) | undefined;
  private off: (() => void) | undefined;
  displacedVolume = 0;
  force: Vector3 = [0, 0, 0];
  private constructor(
    private readonly world: PhysicsWorld3D,
    readonly name: string,
    private readonly def: BuoyancyOptions,
  ) {
    if (!world.hasBody(def.body) || !def.samples.length)
      throw new RangeError("Buoyancy requires a live body and displaced volumes");
    this.samples = def.samples.map((s) => {
      checkVector(s.localPoint, 3, "quadrature point");
      return { localPoint: [...s.localPoint], volume: positive(s.volume, "quadrature volume") };
    });
    this.drag = nonnegative(def.drag ?? 0, "fluid drag");
    this.dependencies = [def.particleGroup];
    this.bodies = [def.body];
  }
  static create(world: PhysicsWorld3D, name: string, def: BuoyancyOptions): Buoyancy {
    const e = new Buoyancy(world, name, def);
    e.off = world.addExtension(e, Buoyancy.installSaved);
    try {
      e.bind();
    } catch (error) {
      e.off();
      throw error;
    }
    return e;
  }
  static installSaved(world: PhysicsWorld3D, entry: SavedExtension): void {
    const s = stateRecord(entry.state),
      b = stateRecord(s.body);
    if (
      typeof b.index !== "number" ||
      typeof b.generation !== "number" ||
      typeof s.group !== "string" ||
      typeof s.fluid !== "string" ||
      typeof s.drag !== "number"
    )
      throw new TypeError("Invalid saved buoyancy connection");
    const samples = stateArray(s.samples).map((x) => {
      const p = stateRecord(x);
      if (typeof p.volume !== "number") throw new TypeError("Invalid displacement volume");
      return { volume: p.volume, localPoint: stateArray(p.localPoint) as Vector3 };
    });
    const e = new Buoyancy(world, entry.name, {
      body: world.resolveBody(b.index, b.generation),
      particleGroup: s.group,
      fluid: s.fluid,
      samples,
      drag: s.drag,
    });
    e.off = world.addExtension(e, Buoyancy.installSaved);
  }
  private bind(): void {
    const group = connectedParticles(this.world, this.def.particleGroup),
      fluid = group.stageResource(this.def.fluid);
    if (!(fluid instanceof Fluid3D)) throw new RangeError("Missing named fluid material");
    this.fluid = fluid;
    this.release?.();
    this.release = group.onRemoved((e) => {
      if (e === this.def.fluid) {
        this.fluid = undefined;
        this.world.retireExtension(this);
      }
    });
  }
  step(h: number): void {
    if (!this.fluid) return;
    const fluid = this.fluid,
      world = this.world,
      id = this.def.body,
      state = world.getBody(id),
      g = world.effectiveSettings.gravity,
      points = this.samples.map((x) => Transform3D.point(state, x.localPoint)),
      samples = fluid.sample(points),
      rho = fluid.configuration.resolve().restDensity;
    let volume = 0,
      total: Vector3 = [0, 0, 0];
    for (let i = 0; i < samples.length; i++) {
      const s = samples[i]!,
        point = points[i]!,
        displaced = this.samples[i]!.volume * s.volumeFraction;
      if (!displaced) continue;
      const mass = rho * displaced,
        relative = Vector3.subtract(world.velocityAtPoint(id, point), s.velocity),
        force = Vector3.add(Vector3.scale(g, -mass), Vector3.scale(relative, -mass * this.drag));
      volume += displaced;
      total = Vector3.add(total, force);
      const impulse = Vector3.scale(force, h);
      world.applyImpulse(id, impulse, Vector3.subtract(point, state.position));
      for (const c of s.contributors)
        fluid.particles.applyImpulse(c.particle, Vector3.scale(impulse, -c.weight));
    }
    this.displacedVolume = volume;
    this.force = total;
  }
  capture(): StateValue {
    return copyStateValue({
      body: this.def.body,
      group: this.def.particleGroup,
      fluid: this.def.fluid,
      samples: this.samples,
      drag: this.drag,
      displaced: this.displacedVolume,
      force: this.force,
    });
  }
  restore(value: StateValue): void {
    const s = stateRecord(value),
      f = stateArray(s.force) as Vector3;
    checkVector(f, 3, "saved buoyancy force");
    if (typeof s.displaced !== "number") throw new TypeError("Invalid displaced volume");
    this.displacedVolume = nonnegative(s.displaced, "displaced volume");
    this.force = [...f];
    this.bind();
  }
  onDetach(): void {
    this.release?.();
  }
  dispose(): void {
    this.off?.();
  }
}
