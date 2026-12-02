import { convexContacts } from "../narrowphase/contact-patch.js";
import type { SparseIndex } from "@ningy/physics-core";

import type { ConvexProxy } from "../narrowphase/support.js";
import { planeWitness, convexPlaneContacts } from "../narrowphase/convex-contact.js";
import {
  createContactGeometry,
  type ColliderStore,
  type ContactGeometry,
} from "../shared/colliders.js";
import {
  approaching,
  type ConvexImpact,
  type RotationPath,
  type SweepSettings,
} from "./box-sweep.js";
import type { SweepMotion } from "./linear-sweep.js";
/** Continuous GJK distance along the actual integrator trajectory, bounded by linear and angular closing speed. */
export class SupportSweep {
  private readonly orientation = new Float64Array(4);
  search(
    proxies: ColliderStore,
    a: number,
    b: number,
    index: SparseIndex,
    motion: SweepMotion,
    path: RotationPath,
    limit: number,
    settings: SweepSettings,
  ): ConvexImpact | undefined {
    const ka = proxies.index.keyAt(a),
      kb = proxies.index.keyAt(b),
      ia = index.rowOf(ka),
      ib = index.rowOf(kb),
      f = proxies.data.fields;
    const pa = proxies.convexAt(a).copy(),
      pb = f.radius[b] ? proxies.convexAt(b).copy() : undefined,
      plane = pb ? undefined : proxies.planeAt(b),
      out = createContactGeometry(),
      q = this.orientation;
    const vx = motion.vx[ib]! - motion.vx[ia]!,
      vy = motion.vy[ib]! - motion.vy[ia]!,
      vz = (motion.vz?.[ib] ?? 0) - (motion.vz?.[ia] ?? 0);
    const angular =
      (pa.radius - pa.margin) * path.angularSweepBound(ia, limit) +
      (pb ? (pb.radius - pb.margin) * path.angularSweepBound(ib, limit) : 0);
    const predict = (p: ConvexProxy, row: number, i: number, t: number) => {
      path.predictOrientation(row, t, q);
      p.setSpatial(
        f.x[i]! + t * motion.vx[row]!,
        f.y[i]! + t * motion.vy[row]!,
        f.z[i]! + t * (motion.vz?.[row] ?? 0),
        q[0]!,
        q[1]!,
        q[2]!,
        q[3]!,
      );
    };
    out.a = ka;
    out.b = kb;
    out.friction = Math.sqrt(f.friction[a]!) * Math.sqrt(f.friction[b]!);
    out.restitution = Math.max(f.restitution[a]!, f.restitution[b]!);
    let time = 0;
    for (let j = 0; j < settings.toiIterations; j++) {
      predict(pa, ia, a, time);
      if (pb) predict(pb, ib, b, time);
      const w = pb ? proxies.convexQuery.distance(pa, pb) : planeWitness(pa, plane!);
      if (w.distance <= settings.toiTolerance) {
        const contacts: ContactGeometry[] = [];
        if (plane)
          convexPlaneContacts(
            pa,
            plane,
            out,
            (p) => contacts.push({ ...p }),
            settings.toiTolerance,
          );
        else {
          convexContacts(pa, pb!, w, out, (p) => contacts.push({ ...p }));
        }
        if (time === 0 && !approaching(contacts, motion, ia, ib, vx, vy, vz)) return;
        return { time, contacts, clamped: false };
      }
      const closing = angular - vx * w.normal[0] - vy * w.normal[1] - vz * w.normal[2];
      if (closing <= 0) return;
      const advance = w.lowerBound / closing;
      if (!(advance > 0)) break;
      const next = time + advance;
      if (next > limit) return;
      if (next === time) break;
      time = next;
    }
    return { time, contacts: [], clamped: true };
  }
}
