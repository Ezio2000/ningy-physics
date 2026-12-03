import { CONTACT_SENSOR, CONTACT_TOUCHING } from "@ningy/physics-collision";
import { rotateVector } from "@ningy/physics-constraints";
import { BODY_AWAKE, BODY_STATIC } from "@ningy/physics-dynamics";
import type { PhysicsWorld2D, PhysicsWorld3D } from "@ningy/physics-world";

/** RGB colours (0xRRGGBB) of the debug primitives. */
export const DEBUG_COLORS = Object.freeze({
  staticBody: 0x7f7f7f,
  awakeBody: 0x4caf50,
  sleepingBody: 0x3f51b5,
  contactPoint: 0xff5722,
  contactNormal: 0xffc107,
  joint: 0x00bcd4,
});

/** What {@link drawWorld3D} / {@link drawWorld2D} emit. */
export interface DebugDrawOptions {
  /** Tight collider bounds, coloured by body state (default true). */
  readonly bounds?: boolean;
  /** Touching contact points and normals (default true). */
  readonly contacts?: boolean;
  /** Joint anchors and the segments joining them to the bodies (default true). */
  readonly joints?: boolean;
  /** Length of drawn contact normals (default 0.2). */
  readonly normalLength?: number;
}

/**
 * Renderer-independent debug geometry: line segments and points in packed
 * `Float32Array`s with one RGB colour each, reused across frames (call
 * `clear` before drawing). 2D primitives have z = 0.
 */
export class DebugDrawBuffer {
  lineCount = 0;
  pointCount = 0;
  lines = new Float32Array(6 * 256);
  lineColors = new Uint32Array(256);
  points = new Float32Array(3 * 256);
  pointColors = new Uint32Array(256);

  clear(): void {
    this.lineCount = 0;
    this.pointCount = 0;
  }

  addLine(
    x1: number,
    y1: number,
    z1: number,
    x2: number,
    y2: number,
    z2: number,
    color: number,
  ): void {
    if (this.lineCount === this.lineColors.length) {
      this.lines = grow(this.lines, this.lines.length * 2);
      this.lineColors = grow(this.lineColors, this.lineColors.length * 2);
    }
    const o = this.lineCount * 6;
    this.lines[o] = x1;
    this.lines[o + 1] = y1;
    this.lines[o + 2] = z1;
    this.lines[o + 3] = x2;
    this.lines[o + 4] = y2;
    this.lines[o + 5] = z2;
    this.lineColors[this.lineCount++] = color;
  }

  addPoint(x: number, y: number, z: number, color: number): void {
    if (this.pointCount === this.pointColors.length) {
      this.points = grow(this.points, this.points.length * 2);
      this.pointColors = grow(this.pointColors, this.pointColors.length * 2);
    }
    const o = this.pointCount * 3;
    this.points[o] = x;
    this.points[o + 1] = y;
    this.points[o + 2] = z;
    this.pointColors[this.pointCount++] = color;
  }
}

function grow<T extends Float32Array | Uint32Array>(array: T, length: number): T {
  const next = new (array.constructor as new (n: number) => T)(length);
  next.set(array);
  return next;
}

function bodyColor(type: number, flags: number): number {
  if (type === BODY_STATIC) return DEBUG_COLORS.staticBody;
  return (flags & BODY_AWAKE) !== 0 ? DEBUG_COLORS.awakeBody : DEBUG_COLORS.sleepingBody;
}

/** The twelve edges of an AABB `[min, max]` at offset `o`. */
function addBox(buffer: DebugDrawBuffer, box: Float64Array, o: number, color: number): void {
  const x = [box[o]!, box[o + 3]!];
  const y = [box[o + 1]!, box[o + 4]!];
  const z = [box[o + 2]!, box[o + 5]!];
  for (let i = 0; i < 2; i++) {
    for (let k = 0; k < 2; k++) {
      buffer.addLine(x[0]!, y[i]!, z[k]!, x[1]!, y[i]!, z[k]!, color);
      buffer.addLine(x[i]!, y[0]!, z[k]!, x[i]!, y[1]!, z[k]!, color);
      buffer.addLine(x[i]!, y[k]!, z[0]!, x[i]!, y[k]!, z[1]!, color);
    }
  }
}

const ANCHOR = new Float64Array(6);

/** Appends debug geometry of a 3D world to `buffer`. */
export function drawWorld3D(
  world: PhysicsWorld3D,
  buffer: DebugDrawBuffer,
  options: DebugDrawOptions = {},
): void {
  const b = world.bodies.columns;
  if (options.bounds !== false) {
    const c = world.colliders.columns;
    for (let row = 0; row < world.colliders.size; row++) {
      const body = world.bodies.rowOf(c.body[row]! as never);
      addBox(buffer, c.aabb, row * 6, bodyColor(b.type[body]!, b.flags[body]!));
    }
  }
  if (options.contacts !== false) {
    const contacts = world.contacts.contacts;
    const k = contacts.columns;
    const stride = k.separation.length / k.flags.length;
    const length = options.normalLength ?? 0.2;
    for (let row = 0; row < contacts.size; row++) {
      if ((k.flags[row]! & (CONTACT_TOUCHING | CONTACT_SENSOR)) !== CONTACT_TOUCHING) continue;
      const nx = k.normal[row * 3]!;
      const ny = k.normal[row * 3 + 1]!;
      const nz = k.normal[row * 3 + 2]!;
      for (let p = 0; p < k.pointCount[row]!; p++) {
        const o = (row * stride + p) * 3;
        const x = k.pointB[o]!;
        const y = k.pointB[o + 1]!;
        const z = k.pointB[o + 2]!;
        buffer.addPoint(x, y, z, DEBUG_COLORS.contactPoint);
        buffer.addLine(
          x,
          y,
          z,
          x + nx * length,
          y + ny * length,
          z + nz * length,
          DEBUG_COLORS.contactNormal,
        );
      }
    }
  }
  if (options.joints !== false) {
    const j = world.joints.columns;
    for (let row = 0; row < world.joints.size; row++) {
      const a = world.bodies.rowOf(j.bodyA[row]! as never);
      const bRow = world.bodies.rowOf(j.bodyB[row]! as never);
      if (a < 0 || bRow < 0) continue;
      for (const [body, local, o] of [
        [a, j.localAnchorA, 0],
        [bRow, j.localAnchorB, 3],
      ] as const) {
        rotateVector(
          b.orientation,
          body * 4,
          local[row * 3]! - b.localCenter[body * 3]!,
          local[row * 3 + 1]! - b.localCenter[body * 3 + 1]!,
          local[row * 3 + 2]! - b.localCenter[body * 3 + 2]!,
          ANCHOR,
          o,
        );
        const cx = b.position[body * 3]!;
        const cy = b.position[body * 3 + 1]!;
        const cz = b.position[body * 3 + 2]!;
        buffer.addLine(
          cx,
          cy,
          cz,
          cx + ANCHOR[o]!,
          cy + ANCHOR[o + 1]!,
          cz + ANCHOR[o + 2]!,
          DEBUG_COLORS.joint,
        );
        buffer.addPoint(
          cx + ANCHOR[o]!,
          cy + ANCHOR[o + 1]!,
          cz + ANCHOR[o + 2]!,
          DEBUG_COLORS.joint,
        );
      }
    }
  }
}

/** Appends debug geometry of a 2D world to `buffer` (z = 0). */
export function drawWorld2D(
  world: PhysicsWorld2D,
  buffer: DebugDrawBuffer,
  options: DebugDrawOptions = {},
): void {
  const b = world.bodies.columns;
  if (options.bounds !== false) {
    const c = world.colliders.columns;
    for (let row = 0; row < world.colliders.size; row++) {
      const body = world.bodies.rowOf(c.body[row]! as never);
      const color = bodyColor(b.type[body]!, b.flags[body]!);
      const o = row * 6;
      const x0 = c.aabb[o]!;
      const y0 = c.aabb[o + 1]!;
      const x1 = c.aabb[o + 3]!;
      const y1 = c.aabb[o + 4]!;
      buffer.addLine(x0, y0, 0, x1, y0, 0, color);
      buffer.addLine(x1, y0, 0, x1, y1, 0, color);
      buffer.addLine(x1, y1, 0, x0, y1, 0, color);
      buffer.addLine(x0, y1, 0, x0, y0, 0, color);
    }
  }
  if (options.contacts !== false) {
    const contacts = world.contacts.contacts;
    const k = contacts.columns;
    const stride = k.separation.length / k.flags.length;
    const length = options.normalLength ?? 0.2;
    for (let row = 0; row < contacts.size; row++) {
      if ((k.flags[row]! & (CONTACT_TOUCHING | CONTACT_SENSOR)) !== CONTACT_TOUCHING) continue;
      const nx = k.normal[row * 2]!;
      const ny = k.normal[row * 2 + 1]!;
      for (let p = 0; p < k.pointCount[row]!; p++) {
        const o = (row * stride + p) * 2;
        const x = k.pointB[o]!;
        const y = k.pointB[o + 1]!;
        buffer.addPoint(x, y, 0, DEBUG_COLORS.contactPoint);
        buffer.addLine(x, y, 0, x + nx * length, y + ny * length, 0, DEBUG_COLORS.contactNormal);
      }
    }
  }
  if (options.joints !== false) {
    const j = world.joints.columns;
    for (let row = 0; row < world.joints.size; row++) {
      for (const [entity, local] of [
        [j.bodyA[row]!, j.localAnchorA],
        [j.bodyB[row]!, j.localAnchorB],
      ] as const) {
        const body = world.bodies.rowOf(entity as never);
        if (body < 0) continue;
        const cos = b.rotation[body * 2]!;
        const sin = b.rotation[body * 2 + 1]!;
        const lx = local[row * 2]! - b.localCenter[body * 2]!;
        const ly = local[row * 2 + 1]! - b.localCenter[body * 2 + 1]!;
        const cx = b.position[body * 2]!;
        const cy = b.position[body * 2 + 1]!;
        const ax = cx + cos * lx - sin * ly;
        const ay = cy + sin * lx + cos * ly;
        buffer.addLine(cx, cy, 0, ax, ay, 0, DEBUG_COLORS.joint);
        buffer.addPoint(ax, ay, 0, DEBUG_COLORS.joint);
      }
    }
  }
}
