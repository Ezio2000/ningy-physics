import { expandedAabb, type Aabb } from "@ningy/physics-geometry";
import type { ColliderStore, ContactGeometry, ContactVisitor } from "../shared/colliders.js";
import { boundsAt } from "../broadphase/proxy-bounds.js";
import { convexContacts } from "../narrowphase/contact-patch.js";
import { convexPlaneContacts } from "../narrowphase/convex-contact.js";
import { convexBounds, type SubshapeVisitor } from "./compound-collider.js";
/** Rebase leaf-local lever arms to the owning rigid centers and retain both subshape ids. */
export function visitCollider(
  store: ColliderStore,
  row: number,
  area: Aabb | undefined,
  other: number,
  visitor: SubshapeVisitor,
): void {
  const s = store.aggregateAt(row),
    f = store.data.fields;
  if (s)
    s.visit(
      area,
      visitor,
      store.groupForces(row, other) ? {} : { mask: f.mask[other]!, layer: f.layer[other]! },
    );
  else visitor(store.convexAt(row), 0);
}
export function subshapePairAllowed(
  store: ColliderStore,
  a: number,
  ida: number,
  b: number,
  idb: number,
): boolean {
  if (
    store.hooks.subshape &&
    !store.hooks.subshape(store.index.keyAt(a), ida, store.index.keyAt(b), idb)
  )
    return false;
  const f = store.data.fields,
    pa = store.aggregateAt(a)?.filterAt(ida),
    pb = store.aggregateAt(b)?.filterAt(idb);
  const la = pa && pa.layer !== 0xffffffff ? pa.layer : f.layer[a]!,
    lb = pb && pb.layer !== 0xffffffff ? pb.layer : f.layer[b]!;
  if (store.groupForces(a, b)) return (!pa || !!(lb & pa.mask)) && (!pb || !!(la & pb.mask));
  return (
    !!(la & f.mask[b]! & (pb?.mask ?? 0xffffffff)) && !!(lb & f.mask[a]! & (pa?.mask ?? 0xffffffff))
  );
}
export function compositeContacts(
  store: ColliderStore,
  a: number,
  b: number,
  plane: boolean,
  c: ContactGeometry,
  visit: ContactVisitor,
  margin = 0,
): void {
  const f = store.data.fields,
    area = plane ? undefined : expandedAabb(boundsAt(f, b), margin);
  visitCollider(store, a, area, b, (pa, idA) => {
    const ax = pa.x - f.x[a]!,
      ay = pa.y - f.y[a]!,
      az = pa.z - f.z[a]!;
    if (plane) {
      if (!subshapePairAllowed(store, a, idA, b, 0)) return;
      convexPlaneContacts(
        pa,
        store.planeAt(b),
        c,
        (p) => {
          visit({
            ...p,
            subshapeA: idA,
            subshapeB: 0,
            rax: p.rax + ax,
            ray: p.ray + ay,
            raz: p.raz + az,
          });
        },
        margin,
      );
      return;
    }
    visitCollider(store, b, convexBounds(pa, margin), a, (pb, idB) => {
      if (!subshapePairAllowed(store, a, idA, b, idB)) return;
      const w = store.convexQuery.distance(pa, pb);
      if (w.distance > margin) return;
      const bx = pb.x - f.x[b]!,
        by = pb.y - f.y[b]!,
        bz = pb.z - f.z[b]!;
      convexContacts(pa, pb, w, c, (p) =>
        visit({
          ...p,
          subshapeA: idA,
          subshapeB: idB,
          rax: p.rax + ax,
          ray: p.ray + ay,
          raz: p.raz + az,
          rbx: p.rbx + bx,
          rby: p.rby + by,
          rbz: p.rbz + bz,
        }),
      );
    });
  });
}
