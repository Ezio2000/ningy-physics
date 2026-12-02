import {
  Articulation,
  type ArticulatedPoint,
  type ArticulationCollider,
} from "@ningy/physics-articulation";
import { mixMaterialCoefficient } from "@ningy/physics-collision";
import {
  Vector3,
  Transform3D,
  Symmetric3,
  orthonormalBasis,
  rotateVector,
} from "@ningy/physics-math";
import type { PhysicsWorld3D, SurfaceHit, BodyId, WorldSettings } from "@ningy/physics-world";

const zero: Vector3 = [0, 0, 0];
type Settings = WorldSettings<Vector3>;

/** One linearized link/rigid contact. The generalized and rigid impulses use the same world point. */
class LinkContact {
  private response!: ArticulatedPoint;
  body!: BodyId;
  link = 0;
  private linkAnchor: Vector3 = zero;
  private bodyAnchor: Vector3 = zero;
  private point: Vector3 = zero;
  private arm: Vector3 = zero;
  private normal: Vector3 = zero;
  private u: Vector3 = zero;
  private v: Vector3 = zero;
  private surface: Vector3 = zero;
  private nMass = 0;
  private uMass = 0;
  private vMass = 0;
  private normalImpulse = 0;
  private uImpulse = 0;
  private vImpulse = 0;
  private staticFriction = 0;
  private dynamicFriction = 0;
  private target = 0;
  private gap = 0;
  constructor(
    private readonly world: PhysicsWorld3D,
    private readonly rig: Articulation,
  ) {}
  private relative(): Vector3 {
    const rigid = Vector3.add(this.world.velocityAtPoint(this.body, this.point), this.surface);
    return Vector3.subtract(this.response.getVelocity(), rigid);
  }
  private inverseMass(axis: Vector3, rigid: Symmetric3): number {
    return this.response.inverseMassAlong(axis) + Vector3.dot(axis, Symmetric3.apply(rigid, axis));
  }
  prepare(
    shape: ArticulationCollider,
    hit: SurfaceHit<Vector3>,
    point: Vector3,
    local: Vector3,
    s: Settings,
    h: number,
  ) {
    this.body = hit.body;
    this.link = shape.link;
    this.point = point;
    this.linkAnchor = local;
    const b = this.world.getBody(this.body);
    this.arm = Vector3.subtract(point, b.position);
    this.bodyAnchor = Transform3D.point(Transform3D.inverse(b), point);
    if (this.response) this.response.prepare(shape.link, local);
    else this.response = this.rig.createPointResponse(shape.link, local);
    [this.u, this.v, this.normal] = orthonormalBasis(hit.normal);
    const rigid = this.world.inverseMassAtPoint(this.body, point),
      n = this.inverseMass(this.normal, rigid),
      u = this.inverseMass(this.u, rigid),
      v = this.inverseMass(this.v, rigid);
    this.nMass = n > 0 ? 1 / n : 0;
    this.uMass = u > 0 ? 1 / u : 0;
    this.vMass = v > 0 ? 1 / v : 0;
    const m = this.world.getMaterialSettings(this.body);
    const belt = rotateVector(b.orientation, m.surfaceVelocity);
    this.surface = Vector3.subtract(
      belt,
      Vector3.scale(this.normal, Vector3.dot(belt, this.normal)),
    );
    this.staticFriction = mixMaterialCoefficient(
      shape.friction,
      m.staticFriction,
      "geometric",
      m.frictionCombineMode,
    );
    this.dynamicFriction = mixMaterialCoefficient(
      shape.friction,
      m.dynamicFriction,
      "geometric",
      m.frictionCombineMode,
    );
    const e = mixMaterialCoefficient(
        shape.restitution,
        m.restitution,
        "maximum",
        m.restitutionCombineMode,
      ),
      threshold =
        m.restitutionThreshold === "inherit" ? s.restitutionThreshold : m.restitutionThreshold,
      incoming = Vector3.dot(this.relative(), this.normal);
    this.gap = hit.separation;
    this.target =
      hit.separation > 0
        ? -hit.separation / h
        : s.restitutionModel === "newton" && incoming < -threshold
          ? -e * incoming
          : 0;
    this.normalImpulse = this.uImpulse = this.vImpulse = 0;
  }
  private push(j: Vector3) {
    this.response.applyImpulse(j);
    this.world.wakeBody(this.body);
    this.world.applyImpulse(this.body, Vector3.scale(j, -1), this.arm);
  }
  velocity(friction: Settings["frictionModel"]): number {
    const prev = this.normalImpulse,
      normal = (this.normalImpulse = Math.max(
        0,
        prev + this.nMass * (this.target - Vector3.dot(this.relative(), this.normal)),
      )),
      change = normal - prev;
    if (change) this.push(Vector3.scale(this.normal, change));
    if (this.gap > 0 || friction === "none" || (!normal && !this.uImpulse && !this.vImpulse))
      return Math.abs(change);
    const v = this.relative();
    let xu = this.uImpulse - Vector3.dot(v, this.u) * this.uMass,
      xv = this.vImpulse - Vector3.dot(v, this.v) * this.vMass;
    const limit = normal * this.dynamicFriction,
      stat = normal * this.staticFriction;
    if (friction === "pyramid") {
      if (Math.abs(xu) > stat) xu = Math.max(-limit, Math.min(limit, xu));
      if (Math.abs(xv) > stat) xv = Math.max(-limit, Math.min(limit, xv));
    } else {
      const total = Math.hypot(xu, xv);
      if (total > stat && total > 0) {
        const k = Math.min(1, limit / total);
        xu *= k;
        xv *= k;
      }
    }
    const du = xu - this.uImpulse,
      dv = xv - this.vImpulse;
    if (du || dv) this.push(Vector3.add(Vector3.scale(this.u, du), Vector3.scale(this.v, dv)));
    this.uImpulse = xu;
    this.vImpulse = xv;
    return Math.max(Math.abs(change), Math.abs(du), Math.abs(dv));
  }
  position(s: Settings): boolean {
    const a = Transform3D.point(this.rig.pose(this.link), this.linkAnchor),
      b = this.world.getBody(this.body),
      p = Transform3D.point(b, this.bodyAnchor),
      gap = this.gap + Vector3.dot(Vector3.subtract(a, p), this.normal),
      error = -gap - s.penetrationSlop;
    if (error <= 0 || !this.nMass) return false;
    this.response.prepare(this.link, this.linkAnchor);
    const arm = Vector3.subtract(p, b.position),
      k = this.inverseMass(this.normal, this.world.inverseMassAtPoint(this.body, p));
    if (k <= 0) return false;
    const j = Vector3.scale(
      this.normal,
      Math.min(s.maxCorrection, s.positionCorrection * error) / k,
    );
    this.response.applyPositionImpulse(j);
    this.world.applyPositionImpulse(this.body, Vector3.scale(j, -1), arm);
    return true;
  }
}
export class ArticulationContacts {
  private readonly rows: LinkContact[] = [];
  constructor(
    private readonly world: PhysicsWorld3D,
    private readonly rig: Articulation,
  ) {}
  solve(h: number): number {
    if (!this.rig.colliders.length || !this.world.colliderCount) return 0;
    const frames = this.rig.forwardKinematics(),
      s = this.world.effectiveSettings;
    let count = 0;
    for (const shape of this.rig.colliders) {
      const frame = frames[shape.link]!,
        pose = Transform3D.compose(frame, shape.frame);
      const hits = this.world.queries.shapeDistance(
        shape.shape,
        pose,
        s.contactOffset,
        { mask: shape.mask, sensors: "exclude" },
        "all",
      );
      for (const hit of hits) {
        if (hit.separation > 0 && s.ccdMode !== "speculative") continue;
        const point = Vector3.scale(Vector3.add(hit.point, hit.queryPoint), 0.5),
          local = Transform3D.point(Transform3D.inverse(frame), point);
        const row = this.rows[count] ?? (this.rows[count] = new LinkContact(this.world, this.rig));
        row.prepare(shape, hit, point, local, s, h);
        count++;
      }
    }
    for (let pass = 0; pass < s.velocityIterations; pass++) {
      let largest = 0;
      for (let i = 0; i < count; i++)
        largest = Math.max(largest, this.rows[i]!.velocity(s.frictionModel));
      if (largest <= 1e-12) break;
    }
    for (let pass = 0; pass < s.positionIterations; pass++) {
      let moved = false;
      for (let i = 0; i < count; i++) if (this.rows[i]!.position(s)) moved = true;
      if (!moved) break;
    }
    return count;
  }
}
