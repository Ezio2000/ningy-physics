import { describe, expect, it } from "vitest";
import { type Entity, HandleTable } from "@ningy/physics-core";
import { Vector3 } from "@ningy/physics-math";
import {
  type BodyPoses3,
  BoxShape,
  ColliderStore3,
  ContactManager3,
  SphereShape,
  TreeBroadPhase,
  createDefaultDispatcher3,
  raycastColliders3,
  type Shape3,
  shouldCollide,
} from "@ningy/physics-collision";

/** Minimal harness: each collider sits on its own body at the given position. */
function createScene() {
  const entities = new HandleTable<"entity">();
  const colliders = new ColliderStore3(4);
  const broadPhase = new TreeBroadPhase({ margin: 0.1 });
  const manager = new ContactManager3(colliders, broadPhase, createDefaultDispatcher3());
  const bodies: BodyPoses3 = {
    position: new Float64Array(64 * 3),
    orientation: new Float64Array(64 * 4),
    localCenter: new Float64Array(64 * 3),
  };
  let bodyCount = 0;
  const add = (
    shape: Shape3,
    position: Vector3,
    options: { sensor?: boolean; layer?: number } = {},
  ) => {
    const entity = entities.allocate();
    const body = bodyCount++;
    position.toArray(bodies.position, body * 3);
    bodies.orientation[body * 4 + 3] = 1;
    colliders.insert(
      entity,
      {
        body: entity,
        shape,
        density: 1,
        friction: 0.5,
        restitution: 0,
        isSensor: options.sensor ?? false,
        ...(options.layer === undefined ? {} : { layer: options.layer }),
      },
      0,
    );
    const row = colliders.rowOf(entity);
    colliders.columns.bodyRow[row] = body;
    colliders.updatePose(row, bodies);
    colliders.columns.proxy[row] = broadPhase.createProxy(colliders.columns.aabb, row * 6, entity);
    return { entity, body };
  };
  const move = (collider: { entity: Entity; body: number }, position: Vector3) => {
    position.toArray(bodies.position, collider.body * 3);
    const row = colliders.rowOf(collider.entity);
    colliders.updatePose(row, bodies);
    broadPhase.moveProxy(colliders.columns.proxy[row]!, colliders.columns.aabb, row * 6);
  };
  const step = () => {
    manager.findNewPairs((a, b) => {
      const c = colliders.columns;
      return shouldCollide(
        c.layer[a]!,
        c.mask[a]!,
        c.group[a]!,
        c.layer[b]!,
        c.mask[b]!,
        c.group[b]!,
      );
    });
    manager.collide({
      speculativeDistance: 0.02,
      edgeAxisTolerance: 0.005,
      contactMatchDistance: 0.05,
      frictionCombine: "geometric-mean",
      restitutionCombine: "maximum",
      isActive: () => true,
    });
  };
  return { colliders, broadPhase, manager, add, move, step };
}

describe("ContactManager3", () => {
  it("creates contacts, reports begin/end touching and destroys them on separation", () => {
    const scene = createScene();
    const a = scene.add(new SphereShape(0.5), new Vector3(0, 0, 0));
    const b = scene.add(new SphereShape(0.5), new Vector3(1.05, 0, 0));
    scene.step();
    expect(scene.manager.contacts.size).toBe(1);
    expect(scene.manager.beginEvents).toHaveLength(0);
    scene.move(b, new Vector3(0.95, 0, 0));
    scene.step();
    expect(scene.manager.beginEvents).toEqual([
      { colliderA: a.entity, colliderB: b.entity, isSensor: false },
    ]);
    // Warm-start data survives a refresh with the same feature.
    scene.manager.contacts.columns.normalImpulse[0] = 3;
    scene.step();
    expect(scene.manager.contacts.columns.normalImpulse[0]).toBe(3);
    expect(scene.manager.contacts.columns.friction[0]).toBeCloseTo(0.5, 12);
    scene.move(b, new Vector3(5, 0, 0));
    scene.step();
    expect(scene.manager.endEvents).toHaveLength(1);
    expect(scene.manager.contacts.size).toBe(0);
    expect(scene.manager.pairCount).toBe(0);
  });

  it("filters pairs by layer and treats sensors as overlap-only", () => {
    const scene = createScene();
    scene.add(new SphereShape(0.5), new Vector3(0, 0, 0), { layer: 2 });
    const masked = scene.add(new SphereShape(0.5), new Vector3(0.5, 0, 0), { layer: 4 });
    expect(shouldCollide(2, 0xffffffff, 0, 4, ~2 >>> 0, 0)).toBe(false);
    scene.colliders.columns.mask[scene.colliders.rowOf(masked.entity)] = ~4 >>> 0;
    scene.add(new BoxShape(new Vector3(1, 1, 1)), new Vector3(0, 3, 0), { sensor: true });
    const probe = scene.add(new SphereShape(0.5), new Vector3(0, 1.6, 0));
    scene.step();
    expect(scene.manager.beginEvents.some((e) => e.isSensor && e.colliderB === probe.entity)).toBe(
      true,
    );
    expect(shouldCollide(1, 1, 3, 1, 1, 3)).toBe(true);
    expect(shouldCollide(1, 1, -3, 1, 1, -3)).toBe(false);
  });

  it("removes contacts of destroyed colliders", () => {
    const scene = createScene();
    const a = scene.add(new SphereShape(0.5), new Vector3(0, 0, 0));
    scene.add(new SphereShape(0.5), new Vector3(0.9, 0, 0));
    scene.step();
    expect(scene.manager.beginEvents).toHaveLength(1);
    scene.manager.removeContactsOf(a.entity);
    expect(scene.manager.contacts.size).toBe(0);
    expect(scene.manager.endEvents).toHaveLength(1);
  });

  it("removes contacts by pair predicate and re-pairs touched proxies", () => {
    const scene = createScene();
    const a = scene.add(new SphereShape(0.5), new Vector3(0, 0, 0));
    const b = scene.add(new SphereShape(0.5), new Vector3(0.9, 0, 0));
    scene.add(new SphereShape(0.5), new Vector3(-0.9, 0, 0));
    scene.step();
    expect(scene.manager.contacts.size).toBe(2);
    const isAB = (x: Entity, y: Entity) =>
      (x === a.entity && y === b.entity) || (x === b.entity && y === a.entity);
    scene.manager.removeContactsWhere(isAB);
    expect(scene.manager.contacts.size).toBe(1);
    expect(scene.manager.endEvents).toHaveLength(1);
    // The pair is not reported again until one proxy is touched.
    scene.step();
    expect(scene.manager.contacts.size).toBe(1);
    const proxy = scene.colliders.columns.proxy[scene.colliders.rowOf(a.entity)]!;
    scene.broadPhase.touchProxy(proxy);
    scene.step();
    expect(scene.manager.contacts.size).toBe(2);
  });
});

describe("raycastColliders3", () => {
  it("returns the closest hit and honours filters", () => {
    const scene = createScene();
    const near = scene.add(new SphereShape(0.5), new Vector3(3, 0, 0));
    const far = scene.add(new BoxShape(new Vector3(0.5, 0.5, 0.5)), new Vector3(6, 0, 0));
    const origin = new Vector3();
    const direction = new Vector3(2, 0, 0);
    const hit = raycastColliders3(scene.broadPhase, scene.colliders, origin, direction, 100);
    expect(hit?.collider).toBe(near.entity);
    expect(hit?.distance).toBeCloseTo(2.5, 12);
    expect(hit?.normal.equals(new Vector3(-1, 0, 0), 1e-12)).toBe(true);
    const skipped = raycastColliders3(scene.broadPhase, scene.colliders, origin, direction, 100, {
      filter: (collider) => collider !== near.entity,
    });
    expect(skipped?.collider).toBe(far.entity);
    expect(skipped?.point.x).toBeCloseTo(5.5, 12);
    expect(
      raycastColliders3(scene.broadPhase, scene.colliders, origin, direction, 2),
    ).toBeUndefined();
  });
});
