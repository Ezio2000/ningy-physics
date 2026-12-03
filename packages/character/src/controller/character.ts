import { Configuration } from "@ningy/physics-config";
import {
  copyStateValue,
  finite,
  integer,
  positive,
  stateArray,
  stateRecord,
  type StateValue,
} from "@ningy/physics-core";
import { capsule3D, type Capsule3D } from "@ningy/physics-geometry";
import type { ColliderOptions } from "@ningy/physics-collision";
import {
  checkVector,
  unitQuaternion,
  Vector3,
  rotateVector,
  type Quaternion,
} from "@ningy/physics-math";
import type { PhysicsWorld3D, PhysicsExtension, BodyId, SurfaceHit } from "@ningy/physics-world";
import {
  CapsuleMotion,
  move,
  tangent,
  type CharacterGround,
} from "../locomotion/capsule-motion.js";
import { characterParameters, type CharacterSettings } from "./settings.js";

export interface CharacterOptions {
  readonly mode?: "kinematic" | "dynamic";
  readonly radius?: number;
  readonly halfSegment?: number;
  readonly mass?: number;
  readonly up?: Vector3;
  readonly position?: Vector3;
  readonly collider?: ColliderOptions;
  readonly settings?: Partial<CharacterSettings>;
}
const zero: Vector3 = [0, 0, 0];
function upRotation(up: Vector3): Quaternion {
  return up[1] < -1 + 1e-14 ? [1, 0, 0, 0] : unitQuaternion([up[2], 0, -up[0], 1 + up[1]]);
}
function bodyFromState(world: PhysicsWorld3D, input: unknown): BodyId {
  const s = stateRecord(input);
  if (typeof s.index !== "number" || typeof s.generation !== "number")
    throw new TypeError("Invalid saved character body");
  return world.resolveBody(s.index, s.generation);
}
function vectorValue(input: unknown): Vector3 {
  const v = stateArray(input) as Vector3;
  checkVector(v, 3, "character vector");
  return [v[0], v[1], v[2]];
}
/** Register a capsule and control its locomotion on the rigid-world clock. */
export class CapsuleCharacter implements PhysicsExtension {
  readonly kind = "character";
  readonly stage = "before-substep";
  readonly bodies: readonly BodyId[];
  readonly configuration = new Configuration(characterParameters, "object");
  readonly up: Vector3;
  readonly shape: Capsule3D;
  readonly body: BodyId;
  readonly mode: "kinematic" | "dynamic";
  private readonly queries: CapsuleMotion;
  private readonly mask: number;
  private readonly mass: number;
  private desired: Vector3 = zero;
  private platformDrift: Vector3 = zero;
  private vertical = 0;
  private jumpRequest = 0;
  private support: CharacterGround | undefined;
  private constructor(
    private readonly world: PhysicsWorld3D,
    readonly name: string,
    options: CharacterOptions,
    existing?: BodyId,
  ) {
    if (!name || world.getExtension(name)) throw new Error("Invalid or occupied character name");
    this.mode = options.mode ?? "kinematic";
    if (this.mode !== "kinematic" && this.mode !== "dynamic")
      throw new RangeError("Unknown character motion mode");
    const up = options.up ?? [0, 1, 0],
      unit = Vector3.normalize(up);
    if (existing && Math.abs(Vector3.length(up) - 1) > 1e-9)
      throw new RangeError("Invalid saved character up axis");
    this.up = existing ? [...up] : unit;
    this.shape = capsule3D(options.radius ?? 0.35, options.halfSegment ?? 0.55);
    this.mass = positive(options.mass ?? 70, "character mass");
    this.mask = integer(options.collider?.mask ?? 0xffffffff, 0, 0xffffffff, "character mask");
    if (options.settings) this.configuration.update(options.settings);
    const orientation = upRotation(this.up);
    if (existing && world.getBodyType(existing) !== this.mode)
      throw new RangeError("Saved character body has incorrect motion type");
    this.body =
      existing ??
      world.createBody({
        type: this.mode,
        shape: this.shape,
        orientation,
        position: options.position ?? [0, 0, 0],
        mass: this.mass,
        collider: { friction: 0.35, ...options.collider },
      });
    this.bodies = [this.body];
    this.queries = new CapsuleMotion(world, this.shape, orientation, this.up, this.body, this.mask);
  }
  static create(
    world: PhysicsWorld3D,
    name: string,
    options: CharacterOptions = {},
  ): CapsuleCharacter {
    const c = new CapsuleCharacter(world, name, options);
    try {
      world.addExtension(c, (target, entry) => {
        CapsuleCharacter.installSaved(target, entry.name, entry.state);
      });
    } catch (e) {
      world.destroyBody(c.body);
      throw e;
    }
    return c;
  }
  static installSaved(world: PhysicsWorld3D, name: string, input: unknown): CapsuleCharacter {
    const s = stateRecord(input),
      mode = s.mode;
    if (mode !== "dynamic" && mode !== "kinematic")
      throw new RangeError("Invalid saved character mode");
    for (const k of ["radius", "halfSegment", "mass", "mask"])
      if (typeof s[k] !== "number") throw new TypeError("Invalid saved character shape");
    const c = new CapsuleCharacter(
      world,
      name,
      {
        mode,
        radius: s.radius as number,
        halfSegment: s.halfSegment as number,
        mass: s.mass as number,
        up: vectorValue(s.up),
        collider: { mask: s.mask as number },
      },
      bodyFromState(world, s.body),
    );
    world.addExtension(c, (target, entry) => {
      CapsuleCharacter.installSaved(target, entry.name, entry.state);
    });
    return c;
  }
  get ground(): CharacterGround | undefined {
    return this.support && this.world.hasBody(this.support.body) ? this.support : undefined;
  }
  get position(): Vector3 {
    return this.world.getBody(this.body).position;
  }
  setDesiredVelocity(velocity: Vector3): void {
    checkVector(velocity, 3, "desired velocity");
    this.desired = tangent(velocity, this.up);
  }
  jump(speed: number): void {
    this.jumpRequest = positive(speed, "jump speed");
  }
  destroy(): void {
    if (this.world.hasBody(this.body)) this.world.destroyBody(this.body);
  }
  step(dt: number): void {
    const cfg = this.configuration.resolve(),
      state = this.world.getBody(this.body),
      up = this.up,
      walkable = Math.cos(cfg.slopeLimit);
    let position = state.position;
    if (this.mode === "kinematic") {
      const clear = this.queries.recover(position, cfg);
      if (clear !== position) {
        this.world.setPosition(this.body, clear);
        position = clear;
      }
    }
    const attempted = this.jumpRequest;
    this.jumpRequest = 0;
    const upward = this.mode === "dynamic" ? Vector3.dot(state.velocity, up) : this.vertical;
    const previous = this.ground,
      previousUp = previous
        ? Vector3.dot(this.world.velocityAtPoint(previous.body, previous.point), up)
        : 0;
    const ground =
      upward <= Math.max(0, previousUp) + 0.05
        ? this.queries.ground(position, cfg.probeDistance + cfg.skin, walkable)
        : undefined;
    this.support = ground
      ? { body: ground.body, normal: ground.normal, point: ground.point }
      : undefined;
    const platform = ground ? this.world.velocityAtPoint(ground.body, ground.point) : zero,
      jumping = !!ground && attempted > 0;
    if (ground) this.platformDrift = tangent(platform, up);
    const desired = ground ? tangent(this.desired, ground.normal) : this.desired;
    if (this.mode === "dynamic") {
      const base = tangent(state.velocity, up),
        target = tangent(Vector3.add(desired, platform), up),
        diff = Vector3.subtract(target, base),
        mag = Vector3.length(diff),
        scale = mag ? Math.min(1, (cfg.acceleration * dt) / mag) : 0;
      let impulse = Vector3.scale(diff, this.mass * scale);
      if (jumping) {
        impulse = move(impulse, up, this.mass * (attempted + Vector3.dot(platform, up) - upward));
        this.support = undefined;
      }
      if (Vector3.length(impulse) > 0) this.world.applyImpulse(this.body, impulse);
      const axis = rotateVector(state.orientation, [0, 1, 0]),
        w = tangent(state.angularVelocity, up),
        rate = 2 * Math.PI * cfg.uprightFrequency,
        stiff = Vector3.cross(axis, up);
      const inertia = (this.mass * (this.shape.halfSegment + this.shape.radius) ** 2) / 3,
        imp = Vector3.scale(
          move(Vector3.scale(stiff, rate * rate), w, -2 * rate),
          (inertia * dt) / (1 + rate * dt) ** 2,
        );
      if (Vector3.length(imp) > 0) this.world.applyAngularImpulse(this.body, imp);
      return;
    }
    if (jumping) {
      this.vertical = attempted + Vector3.dot(platform, up);
      this.support = undefined;
    } else if (ground) this.vertical = 0;
    else this.vertical += Vector3.dot(this.world.effectiveSettings.gravity, up) * dt;
    const velocity = move(
      Vector3.add(desired, ground && !jumping ? platform : this.platformDrift),
      up,
      this.vertical,
    );
    let end = this.queries.slide(
      position,
      Vector3.scale(velocity, dt),
      !!ground && !jumping,
      cfg,
      (h) => this.push(h, velocity, dt, cfg.pushForce),
    );
    if (!jumping && this.vertical <= 0) {
      const next = this.queries.ground(end, cfg.probeDistance + cfg.skin, walkable);
      if (next) {
        end = move(end, up, -Math.max(0, next.distance - cfg.skin));
        this.vertical = 0;
        this.support = { body: next.body, point: next.point, normal: next.normal };
      } else this.support = undefined;
    }
    const v = Vector3.scale(Vector3.subtract(end, position), 1 / dt);
    if (this.vertical > 0 && Vector3.dot(v, up) < this.vertical - 0.05)
      this.vertical = Math.max(0, Vector3.dot(v, up));
    this.world.setLinearVelocity(this.body, v);
  }
  private push(hit: SurfaceHit<Vector3>, velocity: Vector3, dt: number, maximum: number): void {
    const target = this.world.getMassProperties(hit.body);
    if (target.inverseMass === 0 || maximum === 0) return;
    const relative = Vector3.subtract(velocity, this.world.velocityAtPoint(hit.body, hit.point)),
      speed = -Vector3.dot(relative, hit.normal);
    if (speed > 0)
      this.world.applyImpulse(
        hit.body,
        Vector3.scale(hit.normal, -Math.min(maximum * dt, speed / target.inverseMass)),
        Vector3.subtract(hit.point, this.world.getBody(hit.body).position),
      );
  }
  capture(): StateValue {
    const g = this.ground;
    return copyStateValue({
      body: this.body,
      mode: this.mode,
      up: this.up,
      mask: this.mask,
      mass: this.mass,
      radius: this.shape.radius,
      halfSegment: this.shape.halfSegment,
      desired: this.desired,
      drift: this.platformDrift,
      vertical: this.vertical,
      jump: this.jumpRequest,
      configuration: this.configuration.snapshot(),
      ground: g ?? null,
    });
  }
  restore(input: StateValue): void {
    const s = stateRecord(input);
    if (
      bodyFromState(this.world, s.body) !== this.body ||
      s.mode !== this.mode ||
      s.mask !== this.mask ||
      s.mass !== this.mass ||
      s.radius !== this.shape.radius ||
      s.halfSegment !== this.shape.halfSegment
    )
      throw new RangeError("Character model mismatch");
    const desired = vectorValue(s.desired),
      up = vectorValue(s.up);
    if (
      Vector3.length(Vector3.subtract(up, this.up)) > 1e-12 ||
      typeof s.vertical !== "number" ||
      typeof s.jump !== "number" ||
      s.jump < 0
    )
      throw new TypeError("Invalid character motion");
    const vertical = finite(s.vertical, "vertical speed"),
      jump = finite(s.jump, "jump"),
      g = s.ground === null ? undefined : stateRecord(s.ground);
    const ground = g
      ? {
          body: bodyFromState(this.world, g.body),
          point: vectorValue(g.point),
          normal: vectorValue(g.normal),
        }
      : undefined;
    if (ground && Math.abs(Vector3.length(ground.normal) - 1) > 1e-8)
      throw new RangeError("Invalid saved ground normal");
    const drift = vectorValue(s.drift);
    this.configuration.restore(s.configuration);
    this.desired = desired;
    this.platformDrift = drift;
    this.vertical = vertical;
    this.jumpRequest = jump;
    this.support = ground;
  }
}
