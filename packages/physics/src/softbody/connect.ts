import {
  stateRecord,
  stateArray,
  copyStateValue,
  nonnegative,
  integer,
  type StateValue,
} from "@ningy/physics-core";
import { Vector3, Symmetric3, Matrix3, rotateVector, checkVector } from "@ningy/physics-math";
import type {
  BodyId,
  PhysicsExtension,
  PhysicsWorld3D,
  SavedExtension,
} from "@ningy/physics-world";
import { SoftMesh, TetrahedralBody, type SurfaceContactOptions } from "@ningy/physics-softbody";
import type { ParticleId, ParticleSystem3D } from "@ningy/physics-particles";
import { connectedParticles } from "../particles/connect.js";
interface SurfaceDefinition {
  readonly surfaceGroup: string;
  readonly surface: string;
  readonly otherGroup: string;
  readonly options: SurfaceContactOptions;
}
function surfaceDefinition(value: unknown): SurfaceDefinition {
  const s = stateRecord(value);
  if (
    typeof s.surfaceGroup !== "string" ||
    typeof s.surface !== "string" ||
    typeof s.otherGroup !== "string" ||
    s.otherGroup === s.surfaceGroup
  )
    throw new RangeError("Invalid surface connection names");
  const p = stateRecord(s.options),
    num = (k: string, v: number) => {
      const n = p[k] ?? v;
      if (typeof n !== "number") throw new TypeError("Invalid surface " + k);
      return nonnegative(n, k);
    };
  const restitution = num("restitution", 0);
  if (restitution > 1) throw new RangeError("Invalid restitution");
  return {
    surfaceGroup: s.surfaceGroup,
    surface: s.surface,
    otherGroup: s.otherGroup,
    options: { restitution, thickness: num("thickness", 0), friction: num("friction", 0.3) },
  };
}
class SoftSurfaceConnection implements PhysicsExtension {
  readonly stage = "after-substep";
  readonly kind = "soft-surface-contact";
  readonly dependencies: readonly string[];
  private surface: SoftMesh | TetrahedralBody | undefined;
  private other: ParticleSystem3D | undefined;
  private release: (() => void) | undefined;
  constructor(
    private readonly world: PhysicsWorld3D,
    readonly name: string,
    private definition: SurfaceDefinition,
  ) {
    this.dependencies = [definition.surfaceGroup, definition.otherGroup];
  }
  bind(): void {
    const d = this.definition,
      group = connectedParticles(this.world, d.surfaceGroup),
      body = group.stageResource(d.surface);
    if (!(body instanceof SoftMesh || body instanceof TetrahedralBody))
      throw new RangeError("Unknown particle boundary surface " + d.surface);
    this.other = connectedParticles(this.world, d.otherGroup);
    this.surface = body;
    this.release?.();
    this.release = group.onRemoved((value) => {
      if (value === d.surface) {
        this.surface = undefined;
        this.world.retireExtension(this);
      }
    });
  }
  step(): void {
    if (this.surface && this.other) this.surface.couple(this.other, this.definition.options);
  }
  onDetach(): void {
    this.release?.();
  }
  capture(): StateValue {
    return copyStateValue(this.definition);
  }
  restore(value: StateValue): void {
    const s = surfaceDefinition(value);
    if (
      s.surface !== this.definition.surface ||
      s.surfaceGroup !== this.definition.surfaceGroup ||
      s.otherGroup !== this.definition.otherGroup
    )
      throw new Error("Surface binding mismatch");
    this.definition = s;
    this.bind();
  }
}
export function connectSoftSurface(
  world: PhysicsWorld3D,
  name: string,
  surfaceGroup: string,
  surface: string,
  otherGroup: string,
  options: SurfaceContactOptions = {},
): () => void {
  const binding = new SoftSurfaceConnection(
    world,
    name,
    surfaceDefinition({ surfaceGroup, surface, otherGroup, options }),
  );
  const off = world.addExtension(binding, installSoftConnection);
  try {
    binding.bind();
  } catch (e) {
    off();
    throw e;
  }
  return off;
}
export interface AttachmentOptions {
  readonly localAnchor: Vector3;
  readonly compliance?: number;
  readonly damping?: number;
  readonly iterations?: number;
}
interface AttachmentData {
  readonly group: string;
  readonly body: BodyId;
  readonly index: number;
  readonly generation: number;
  readonly anchor: Vector3;
  readonly compliance: number;
  readonly damping: number;
  readonly iterations: number;
}
function readAttachment(world: PhysicsWorld3D, input: unknown): AttachmentData {
  const s = stateRecord(input),
    b = stateRecord(s.body),
    p = stateRecord(s.particle),
    anchor = stateArray(s.anchor) as Vector3;
  checkVector(anchor, 3, "local anchor");
  if (
    typeof s.group !== "string" ||
    typeof b.index !== "number" ||
    typeof b.generation !== "number" ||
    typeof p.index !== "number" ||
    typeof p.generation !== "number" ||
    typeof s.compliance !== "number" ||
    typeof s.damping !== "number" ||
    typeof s.iterations !== "number"
  )
    throw new TypeError("Invalid anchor attachment");
  return {
    group: s.group,
    body: world.resolveBody(b.index, b.generation),
    index: integer(p.index, 0, 0x7fffffff, "particle index"),
    generation: integer(p.generation, 0, 0xffffffff, "particle generation"),
    anchor: [...anchor],
    compliance: nonnegative(s.compliance, "attachment compliance"),
    damping: nonnegative(s.damping, "attachment damping"),
    iterations: integer(s.iterations, 1, 128, "attachment iterations"),
  };
}
/** K = (wₚ + wᵣ)I − [r]× I⁻¹ [r]×. Each column is the relative response to a unit impulse. */
function effective(inverseMass: number, inertia: Symmetric3, r: Vector3, alpha: number): Matrix3 {
  const values = new Array<number>(9);
  for (let c = 0; c < 3; c++) {
    const e: Vector3 = [Number(c === 0), Number(c === 1), Number(c === 2)],
      w = Vector3.cross(Symmetric3.apply(inertia, Vector3.cross(r, e)), r);
    for (let row = 0; row < 3; row++)
      values[3 * row + c] = w[row]! + (row === c ? inverseMass + alpha : 0);
  }
  return values as unknown as Matrix3;
}
class RigidAttachment implements PhysicsExtension {
  readonly kind = "rigid-particle-attachment";
  readonly stage = "after-substep";
  readonly bodies: readonly BodyId[];
  readonly dependencies: readonly string[];
  private group: ParticleSystem3D | undefined;
  private member: ParticleId | undefined;
  private release: (() => void) | undefined;
  constructor(
    private readonly world: PhysicsWorld3D,
    readonly name: string,
    private d: AttachmentData,
  ) {
    this.bodies = [d.body];
    this.dependencies = [d.group];
  }
  bind(): void {
    const group = connectedParticles(this.world, this.d.group),
      p = group.at(this.d.index);
    if (!p || p.generation !== this.d.generation) throw new RangeError("Expired attachment vertex");
    this.group = group;
    this.member = p;
    this.release?.();
    this.release = group.onRemoved((value) => {
      if (value === p) {
        this.member = undefined;
        this.world.retireExtension(this);
      }
    });
  }
  onDetach(): void {
    this.release?.();
  }
  step(h: number): void {
    if (!this.member || !this.group) return;
    const { body, anchor, compliance, damping, iterations } = this.d,
      p = this.group,
      f = p.data.fields,
      i = p.row(this.member),
      wp = f.invMass[i]!,
      alpha = compliance / (h * h);
    let lambda: Vector3 = [0, 0, 0];
    for (let k = 0; k < iterations; k++) {
      const s = this.world.getBody(body),
        mass = this.world.getMassProperties(body),
        w = wp + mass.inverseMass;
      if (!w) return;
      const arm = rotateVector(s.orientation, anchor),
        target = Vector3.add(s.position, arm),
        error: Vector3 = [f.x[i]! - target[0], f.y[i]! - target[1], f.z[i]! - target[2]],
        rhs = Vector3.add(error, Vector3.scale(lambda, alpha));
      if (Vector3.length(rhs) < 1e-12) break;
      const impulse = Vector3.scale(
        Matrix3.transform(Matrix3.inverse(effective(w, mass.inverseInertia, arm, alpha)), rhs),
        -1,
      );
      lambda = Vector3.add(lambda, impulse);
      f.x[i] = f.x[i]! + wp * impulse[0];
      f.y[i] = f.y[i]! + wp * impulse[1];
      f.z[i] = f.z[i]! + wp * impulse[2];
      f.vx[i] = f.vx[i]! + (wp / h) * impulse[0];
      f.vy[i] = f.vy[i]! + (wp / h) * impulse[1];
      f.vz[i] = f.vz[i]! + (wp / h) * impulse[2];
      this.world.applyPositionImpulse(body, Vector3.scale(impulse, -1), arm);
      this.world.applyImpulse(body, Vector3.scale(impulse, -1 / h), arm);
    }
    if (damping) {
      const s = this.world.getBody(body),
        m = this.world.getMassProperties(body),
        arm = rotateVector(s.orientation, anchor),
        point = Vector3.add(s.position, arm),
        rel = Vector3.subtract(
          [f.vx[i]!, f.vy[i]!, f.vz[i]!],
          this.world.velocityAtPoint(body, point),
        );
      const j = Vector3.scale(
        Matrix3.transform(
          Matrix3.inverse(effective(wp + m.inverseMass, m.inverseInertia, arm, 0)),
          rel,
        ),
        Math.expm1(-damping * h),
      );
      f.vx[i] = f.vx[i]! + wp * j[0];
      f.vy[i] = f.vy[i]! + wp * j[1];
      f.vz[i] = f.vz[i]! + wp * j[2];
      this.world.applyImpulse(body, Vector3.scale(j, -1), arm);
    }
  }
  capture(): StateValue {
    const d = this.d;
    return copyStateValue({
      group: d.group,
      body: d.body,
      particle: { index: d.index, generation: d.generation },
      anchor: d.anchor,
      compliance: d.compliance,
      damping: d.damping,
      iterations: d.iterations,
    });
  }
  restore(input: StateValue): void {
    const d = readAttachment(this.world, input);
    if (
      d.body !== this.d.body ||
      d.group !== this.d.group ||
      d.index !== this.d.index ||
      d.generation !== this.d.generation
    )
      throw new RangeError("Attachment endpoint mismatch");
    this.d = d;
    this.bind();
  }
}
export function attachParticleToRigid(
  world: PhysicsWorld3D,
  name: string,
  group: string,
  particle: ParticleId,
  body: BodyId,
  options: AttachmentOptions,
): () => void {
  if (!world.hasBody(body) || !connectedParticles(world, group).has(particle))
    throw new RangeError("Foreign attachment endpoint");
  const data = readAttachment(world, {
    group,
    particle,
    body,
    anchor: options.localAnchor,
    compliance: options.compliance ?? 0,
    damping: options.damping ?? 0,
    iterations: options.iterations ?? 4,
  });
  const e = new RigidAttachment(world, name, data),
    off = world.addExtension(e, installSoftConnection);
  try {
    e.bind();
  } catch (err) {
    off();
    throw err;
  }
  return off;
}
export function installSoftConnection(world: PhysicsWorld3D, e: SavedExtension): void {
  if (e.kind === "soft-surface-contact")
    world.addExtension(
      new SoftSurfaceConnection(world, e.name, surfaceDefinition(e.state)),
      installSoftConnection,
    );
  else
    world.addExtension(
      new RigidAttachment(world, e.name, readAttachment(world, e.state)),
      installSoftConnection,
    );
}
