import { Vector3, Symmetric3 } from "@ningy/physics-math";
import type { BodyId, PhysicsWorld3D } from "@ningy/physics-world";
import type { VehicleSettings } from "../vehicle/settings.js";
import type { VehicleWheel } from "../wheel/wheel.js";
export interface WheelSurface {
  readonly body: BodyId;
  readonly point: Vector3;
  readonly normal: Vector3;
  readonly heading: Vector3;
}
export function reaction(
  world: PhysicsWorld3D,
  chassis: BodyId,
  ground: BodyId,
  point: Vector3,
  impulse: Vector3,
): void {
  world.applyImpulse(chassis, impulse, Vector3.subtract(point, world.getBody(chassis).position));
  if (world.getMassProperties(ground).inverseMass)
    world.applyImpulse(
      ground,
      Vector3.scale(impulse, -1),
      Vector3.subtract(point, world.getBody(ground).position),
    );
}
function inverseMass(world: PhysicsWorld3D, id: BodyId, point: Vector3, dir: Vector3): number {
  const p = world.getMassProperties(id);
  if (!p.inverseMass) return 0;
  const arm = Vector3.subtract(point, world.getBody(id).position),
    spin = Vector3.cross(arm, dir);
  return p.inverseMass + Vector3.dot(spin, Symmetric3.apply(p.inverseInertia, spin));
}
export interface TireResponse {
  readonly impulse: Vector3;
  readonly omega: number;
  readonly slip: number;
  readonly sideSlip: number;
  readonly longitudinal: number;
  readonly lateral: number;
}
export function solveTire(
  world: PhysicsWorld3D,
  chassis: BodyId,
  wheel: VehicleWheel,
  contact: WheelSurface,
  omega: number,
  normalForce: number,
  dt: number,
  cfg: VehicleSettings,
  activeWheels: number,
): TireResponse {
  const { body, point, normal, heading } = contact,
    along = Vector3.subtract(heading, Vector3.scale(normal, Vector3.dot(heading, normal))),
    mag = Vector3.length(along);
  if (mag < 1e-8 || !normalForce || !cfg.tireStiffness)
    return { impulse: [0, 0, 0], omega, slip: 0, sideSlip: 0, longitudinal: 0, lateral: 0 };
  const forward = Vector3.scale(along, 1 / mag),
    side = Vector3.cross(normal, forward),
    relative = Vector3.subtract(
      world.velocityAtPoint(chassis, point),
      world.velocityAtPoint(body, point),
    ),
    vx = Vector3.dot(relative, forward),
    vy = Vector3.dot(relative, side);
  const compliance = 1 / (cfg.tireStiffness * dt),
    kx = inverseMass(world, chassis, point, forward) + inverseMass(world, body, point, forward),
    ky = inverseMass(world, chassis, point, side) + inverseMass(world, body, point, side),
    r = wheel.radius;
  const slip = omega * r - vx,
    limitX = cfg.longitudinalGrip * normalForce * dt,
    limitY = cfg.lateralGrip * normalForce * dt;
  let jx = limitX ? slip / (activeWheels * kx + (r * r) / wheel.inertia + compliance) : 0,
    jy = limitY ? -vy / (activeWheels * ky + compliance) : 0;
  const ellipse = Math.hypot(limitX ? jx / limitX : 0, limitY ? jy / limitY : 0);
  if (ellipse > 1) {
    jx /= ellipse;
    jy /= ellipse;
  }
  const impulse = Vector3.add(Vector3.scale(forward, jx), Vector3.scale(side, jy));

  return {
    impulse,
    omega: omega - (jx * r) / wheel.inertia,
    slip: slip / Math.max(1, Math.abs(vx), Math.abs(omega * r)),
    sideSlip: Math.atan2(vy, Math.max(0.1, Math.abs(vx))),
    longitudinal: jx / dt,
    lateral: jy / dt,
  };
}
