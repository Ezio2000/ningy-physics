import { ConstraintRows, type FrameConstraints, type RowFields } from "@ningy/physics-constraints";
import { Bodies2D, Bodies3D } from "@ningy/physics-dynamics";
import type { Transform3D } from "@ningy/physics-math";
import type { SolverSettings } from "../shared/settings.js";
export interface FrictionCone {
  readonly normal: number;
  readonly u: number;
  readonly v?: number;
  readonly coefficient: number;
  readonly staticCoefficient?: number;
  readonly scaleU?: number;
  readonly scaleV?: number;
  readonly pyramid: boolean;
}
export interface RowSolverOptions {
  readonly cones?: readonly FrictionCone[];
  readonly method?: "pgs" | "jacobi";
  readonly iterations: number;
  readonly relaxation?: number;
  readonly tolerance?: number;
  readonly warmFactor?: number;
}
export interface ConstraintConvergence {
  readonly iterations: number;
  readonly residual: number;
}
/** Cached M⁻¹Jᵀ columns let repeated iterations run on dense, scalar numeric rows in either dimension. */
export class RigidRowSolver {
  readonly rows: ConstraintRows;
  private readonly planar: Bodies2D | undefined;
  private readonly spatial: Bodies3D | undefined;
  private degree = new Uint32Array(0);
  constructor(
    private readonly bodies: Bodies2D | Bodies3D,
    options?: import("@ningy/physics-memory").ColumnOptions,
  ) {
    this.rows = new ConstraintRows(options);
    if (bodies instanceof Bodies2D) this.planar = bodies;
    else this.spatial = bodies;
  }
  readonly bodyFrame = (i: number): Transform3D => {
    if (this.planar) {
      const f = this.planar.data.fields,
        a = f.angle[i]! / 2;
      return { position: [f.x[i]!, f.y[i]!, 0], orientation: [0, 0, Math.sin(a), Math.cos(a)] };
    }
    const f = this.spatial!.data.fields;
    return {
      position: [f.x[i]!, f.y[i]!, f.z[i]!],
      orientation: [f.qx[i]!, f.qy[i]!, f.qz[i]!, f.qw[i]!],
    };
  };
  private prepare(rows: ConstraintRows): void {
    const c = rows.data.fields,
      f = this.bodies.data.fields,
      p = this.planar?.data.fields,
      g = this.spatial?.data.fields;
    for (let i = 0; i < rows.size; i++) {
      const a = c.a[i]!,
        b = c.b[i]!,
        wa = f.invMass[a]! * c.scaleA[i]!,
        wb = f.invMass[b]! * c.scaleB[i]!;
      if ((!wa || f.sleeping[a]) && (!wb || f.sleeping[b])) {
        c.mass[i] = 0;
        continue;
      }
      c.max[i] = wa * c.lax[i]!;
      c.may[i] = wa * c.lay[i]!;
      c.maz[i] = wa * c.laz[i]!;
      c.mbx[i] = wb * c.lbx[i]!;
      c.mby[i] = wb * c.lby[i]!;
      c.mbz[i] = wb * c.lbz[i]!;
      const ma = f.linearLock[a]!,
        mb = f.linearLock[b]!;
      if (ma & 1) c.max[i] = 0;
      if (ma & 2) c.may[i] = 0;
      if (ma & 4) c.maz[i] = 0;
      if (mb & 1) c.mbx[i] = 0;
      if (mb & 2) c.mby[i] = 0;
      if (mb & 4) c.mbz[i] = 0;
      if (p) {
        c.wax[i] = c.way[i] = c.wbx[i] = c.wby[i] = 0;
        c.waz[i] = (p.angularLock[a]! & 4 ? 0 : p.invInertia[a]!) * c.aaz[i]!;
        c.wbz[i] = (p.angularLock[b]! & 4 ? 0 : p.invInertia[b]!) * c.abz[i]!;
      } else if (g) {
        const ax = c.aax[i]!,
          ay = c.aay[i]!,
          az = c.aaz[i]!,
          bx = c.abx[i]!,
          by = c.aby[i]!,
          bz = c.abz[i]!;
        c.wax[i] = g.inverseXX[a]! * ax + g.inverseXY[a]! * ay + g.inverseXZ[a]! * az;
        c.way[i] = g.inverseXY[a]! * ax + g.inverseYY[a]! * ay + g.inverseYZ[a]! * az;
        c.waz[i] = g.inverseXZ[a]! * ax + g.inverseYZ[a]! * ay + g.inverseZZ[a]! * az;
        c.wbx[i] = g.inverseXX[b]! * bx + g.inverseXY[b]! * by + g.inverseXZ[b]! * bz;
        c.wby[i] = g.inverseXY[b]! * bx + g.inverseYY[b]! * by + g.inverseYZ[b]! * bz;
        c.wbz[i] = g.inverseXZ[b]! * bx + g.inverseYZ[b]! * by + g.inverseZZ[b]! * bz;
        if (g.angularLock[a]) {
          const m = this.spatial!.inverseInertia(a);
          c.wax[i] = m[0] * ax + m[3] * ay + m[4] * az;
          c.way[i] = m[3] * ax + m[1] * ay + m[5] * az;
          c.waz[i] = m[4] * ax + m[5] * ay + m[2] * az;
        }
        if (g.angularLock[b]) {
          const m = this.spatial!.inverseInertia(b);
          c.wbx[i] = m[0] * bx + m[3] * by + m[4] * bz;
          c.wby[i] = m[3] * bx + m[1] * by + m[5] * bz;
          c.wbz[i] = m[4] * bx + m[5] * by + m[2] * bz;
        }
      }
      c.wax[i] = c.wax[i]! * c.scaleA[i]!;
      c.way[i] = c.way[i]! * c.scaleA[i]!;
      c.waz[i] = c.waz[i]! * c.scaleA[i]!;
      c.wbx[i] = c.wbx[i]! * c.scaleB[i]!;
      c.wby[i] = c.wby[i]! * c.scaleB[i]!;
      c.wbz[i] = c.wbz[i]! * c.scaleB[i]!;
      const k =
        c.max[i]! * c.lax[i]! +
        c.may[i]! * c.lay[i]! +
        c.maz[i]! * c.laz[i]! +
        c.mbx[i]! * c.lbx[i]! +
        c.mby[i]! * c.lby[i]! +
        c.mbz[i]! * c.lbz[i]! +
        c.wax[i]! * c.aax[i]! +
        c.way[i]! * c.aay[i]! +
        c.waz[i]! * c.aaz[i]! +
        c.wbx[i]! * c.abx[i]! +
        c.wby[i]! * c.aby[i]! +
        c.wbz[i]! * c.abz[i]!;
      c.effectiveSoftness[i] = c.softness[i]! + k * c.normalizedSoftness[i]!;
      c.mass[i] = k > 0 ? 1 / (k + c.effectiveSoftness[i]!) : 0;
    }
  }
  private speed(c: RowFields, i: number): number {
    const f = this.bodies.data.fields,
      a = c.a[i]!,
      b = c.b[i]!,
      p = this.planar?.data.fields,
      g = this.spatial?.data.fields;
    const linear =
      f.vx[a]! * c.lax[i]! + f.vy[a]! * c.lay[i]! + f.vx[b]! * c.lbx[i]! + f.vy[b]! * c.lby[i]!;
    if (p) return linear + p.omega[a]! * c.aaz[i]! + p.omega[b]! * c.abz[i]!;
    return (
      linear +
      g!.vz[a]! * c.laz[i]! +
      g!.vz[b]! * c.lbz[i]! +
      g!.wx[a]! * c.aax[i]! +
      g!.wy[a]! * c.aay[i]! +
      g!.wz[a]! * c.aaz[i]! +
      g!.wx[b]! * c.abx[i]! +
      g!.wy[b]! * c.aby[i]! +
      g!.wz[b]! * c.abz[i]!
    );
  }
  private apply(c: RowFields, i: number, v: number, position: boolean): void {
    if (!v) return;
    const f = this.bodies.data.fields,
      a = c.a[i]!,
      b = c.b[i]!,
      p = this.planar?.data.fields,
      g = this.spatial?.data.fields;
    const x = position ? f.x : f.vx,
      y = position ? f.y : f.vy;
    x[a] = x[a]! + c.max[i]! * v;
    y[a] = y[a]! + c.may[i]! * v;
    x[b] = x[b]! + c.mbx[i]! * v;
    y[b] = y[b]! + c.mby[i]! * v;
    if (p) {
      const w = position ? p.angle : p.omega;
      w[a] = w[a]! + c.waz[i]! * v;
      w[b] = w[b]! + c.wbz[i]! * v;
    } else if (g) {
      const z = position ? g.z : g.vz;
      z[a] = z[a]! + c.maz[i]! * v;
      z[b] = z[b]! + c.mbz[i]! * v;
      if (position) {
        if (g.invMass[a]) this.spatial!.rotateBy(a, c.wax[i]! * v, c.way[i]! * v, c.waz[i]! * v);
        if (g.invMass[b]) this.spatial!.rotateBy(b, c.wbx[i]! * v, c.wby[i]! * v, c.wbz[i]! * v);
      } else {
        g.wx[a] = g.wx[a]! + c.wax[i]! * v;
        g.wy[a] = g.wy[a]! + c.way[i]! * v;
        g.wz[a] = g.wz[a]! + c.waz[i]! * v;
        g.wx[b] = g.wx[b]! + c.wbx[i]! * v;
        g.wy[b] = g.wy[b]! + c.wby[i]! * v;
        g.wz[b] = g.wz[b]! + c.wbz[i]! * v;
      }
    }
  }
  private projectCone(f: RowFields, g: FrictionCone, apply: boolean, sliding = false): void {
    const load = Math.max(0, f.impulse[g.normal]!),
      u = f.impulse[g.u]!,
      v = g.v === undefined ? 0 : f.impulse[g.v]!,
      su = g.scaleU ?? 1,
      sv = g.scaleV ?? 1;
    const size = g.pyramid
      ? Math.max(Math.abs(u / su), Math.abs(v / sv))
      : Math.hypot(u / su, v / sv);
    const max = load * (sliding ? g.coefficient : (g.staticCoefficient ?? g.coefficient));
    if (size <= max) return;
    const limitU = max * su,
      limitV = max * sv;
    let nu: number, nv: number;
    if (g.pyramid || !limitU || g.v === undefined) {
      nu = Math.max(-limitU, Math.min(limitU, u));
      nv = Math.max(-limitV, Math.min(limitV, v));
    } else if (Math.abs(su - sv) < 1e-12) {
      const scale = Math.min(1, max / size);
      nu = u * scale;
      nv = v * scale;
    } else {
      // Euclidean projection onto the kinetic ellipse. A radial clamp can eliminate valid traction on the strong axis.
      const au = limitU * limitU,
        av = limitV * limitV;
      let low = 0,
        high = Math.hypot(u * limitU, v * limitV);
      for (let k = 0; k < 32; k++) {
        const mid = (low + high) / 2;
        if (((u * limitU) / (au + mid)) ** 2 + ((v * limitV) / (av + mid)) ** 2 > 1) low = mid;
        else high = mid;
      }
      nu = (u * au) / (au + high);
      nv = (v * av) / (av + high);
    }
    f.impulse[g.u] = nu;
    f.delta[g.u] = f.delta[g.u]! + nu - u;
    if (apply) this.apply(f, g.u, nu - u, false);
    if (g.v !== undefined) {
      f.impulse[g.v] = nv;
      f.delta[g.v] = f.delta[g.v]! + nv - v;
      if (apply) this.apply(f, g.v, nv - v, false);
    }
  }
  solveVelocity(rows: ConstraintRows, o: RowSolverOptions): ConstraintConvergence {
    if (
      !Number.isSafeInteger(o.iterations) ||
      o.iterations < 1 ||
      !((o.relaxation ?? 1) > 0 && (o.relaxation ?? 1) <= 1) ||
      !((o.tolerance ?? 0) >= 0)
    )
      throw new RangeError("Invalid row solver settings");
    if (
      (o.method !== undefined && o.method !== "pgs" && o.method !== "jacobi") ||
      !Number.isFinite(o.warmFactor ?? 1) ||
      (o.warmFactor ?? 1) < 0
    )
      throw new RangeError("Invalid velocity solver strategy");
    for (let i = 0; i < rows.size; i++)
      if (rows.data.fields.a[i]! >= this.bodies.size || rows.data.fields.b[i]! >= this.bodies.size)
        throw new RangeError("Foreign constraint row endpoint");
    if (!rows.size) return { iterations: 0, residual: 0 };
    this.prepare(rows);
    const f = rows.data.fields,
      body = this.bodies.data.fields,
      n = this.bodies.size,
      jacobi = o.method === "jacobi",
      factor = o.warmFactor ?? 1;
    if (jacobi) {
      if (this.degree.length < n) this.degree = new Uint32Array(n);
      else this.degree.fill(0, 0, n);
    }
    for (let i = 0; i < rows.size; i++)
      if (f.mass[i]) {
        const a = f.a[i]!,
          b = f.b[i]!;
        if (jacobi) {
          if (body.invMass[a]) this.degree[a] = this.degree[a]! + 1;
          if (body.invMass[b]) this.degree[b] = this.degree[b]! + 1;
        }
        const j = Math.min(f.upper[i]!, Math.max(f.lower[i]!, factor * f.impulse[i]!));
        f.impulse[i] = j;
        this.apply(f, i, j, false);
      }
    if (o.cones) for (const g of o.cones) this.projectCone(f, g, true);
    let residual = 0,
      iterations = 0;
    const budgets = this.bodies.hasConstrainedRows ? new Uint16Array(rows.size) : undefined;
    let passes = o.iterations;
    if (budgets)
      for (let i = 0; i < rows.size; i++) {
        const n = Math.max(
          o.iterations,
          body.solverIterationOverride[f.a[i]!]!,
          body.solverIterationOverride[f.b[i]!]!,
        );
        passes = Math.max(passes, n);
        budgets[i] = n;
      }
    const iterate = (sliding?: ReadonlySet<FrictionCone>) => {
      for (let pass = 0; pass < passes; pass++) {
        residual = 0;
        let coneIndex = 0;
        for (let i = 0; i < rows.size; i++) {
          if (budgets && pass >= budgets[i]!) {
            f.delta[i] = 0;
            continue;
          }
          const m = f.mass[i]!;
          if (!m) continue;
          const old = f.impulse[i]!,
            violation = f.target[i]! - this.speed(f, i) - f.effectiveSoftness[i]! * old,
            projected = Math.min(f.upper[i]!, Math.max(f.lower[i]!, old + m * violation)) - old;
          residual = Math.max(residual, Math.abs(projected) / m);
          const scale =
              (o.relaxation ?? 1) /
              (jacobi ? Math.max(1, this.degree[f.a[i]!]!, this.degree[f.b[i]!]!) : 1),
            dl = scale * projected;
          f.impulse[i] = old + dl;
          f.delta[i] = dl;
          if (!jacobi) {
            this.apply(f, i, dl, false);
            while (o.cones?.[coneIndex] && (o.cones[coneIndex]!.v ?? o.cones[coneIndex]!.u) < i)
              coneIndex++;
            const cone = o.cones?.[coneIndex];
            if (cone && (cone.v ?? cone.u) === i) {
              this.projectCone(f, cone, true, sliding?.has(cone));
              coneIndex++;
            }
          }
        }
        if (o.cones) {
          if (jacobi)
            for (const cone of o.cones) this.projectCone(f, cone, false, sliding?.has(cone));
          residual = 0;
          for (let i = 0; i < rows.size; i++)
            if (f.mass[i])
              residual = Math.max(
                residual,
                (Math.abs(f.delta[i]!) / (f.mass[i]! * (o.relaxation ?? 1))) *
                  (jacobi ? Math.max(1, this.degree[f.a[i]!]!, this.degree[f.b[i]!]!) : 1),
              );
        }
        if (jacobi)
          for (let i = 0; i < rows.size; i++) if (f.mass[i]) this.apply(f, i, f.delta[i]!, false);
        iterations++;
        if (residual <= (o.tolerance ?? 0)) break;
      }
    };
    iterate();
    if (o.cones) {
      const sliding = new Set<FrictionCone>();
      for (const cone of o.cones) {
        if (cone.staticCoefficient === undefined || cone.staticCoefficient === cone.coefficient)
          continue;
        const u = cone.u,
          v = cone.v,
          load = f.impulse[cone.normal]!,
          limit = cone.staticCoefficient * load;
        const tu = f.impulse[u]! / (cone.scaleU ?? 1),
          tv = v === undefined ? 0 : f.impulse[v]! / (cone.scaleV ?? 1);
        if (
          (cone.pyramid ? Math.max(Math.abs(tu), Math.abs(tv)) : Math.hypot(tu, tv)) <
          limit * (1 - 1e-5)
        )
          continue;
        const slip = Math.hypot(
          this.speed(f, u) - f.target[u]!,
          v === undefined ? 0 : this.speed(f, v) - f.target[v]!,
        );
        if (load > 0 && slip > Math.max(1e-6, 2 * residual)) sliding.add(cone);
      }
      if (sliding.size) iterate(sliding);
    }
    return { iterations, residual };
  }
  /** Integrate the displacement belonging to a compliant normal's solved impulse. */
  driftImpulse(rows: ConstraintRows, row: number, h: number): void {
    const f = rows.data.fields;
    this.apply(f, row, h * f.impulse[row]!, true);
  }
  project(rows: ConstraintRows, rate: number, maximum: number, parallel = false): void {
    this.prepare(rows);
    const f = rows.data.fields;
    if (parallel) {
      if (this.degree.length < this.bodies.size) this.degree = new Uint32Array(this.bodies.size);
      else this.degree.fill(0, 0, this.bodies.size);
      for (let i = 0; i < rows.size; i++)
        if (f.positional[i] && f.mass[i]) {
          const a = f.a[i]!,
            b = f.b[i]!;
          if (this.bodies.data.fields.invMass[a]) this.degree[a] = this.degree[a]! + 1;
          if (this.bodies.data.fields.invMass[b]) this.degree[b] = this.degree[b]! + 1;
        }
    }
    for (let i = 0; i < rows.size; i++)
      if (f.positional[i] && f.mass[i]) {
        const dl =
          (-Math.max(-maximum, Math.min(maximum, rate * f.error[i]!)) * f.mass[i]!) /
          (parallel ? Math.max(1, this.degree[f.a[i]!]!, this.degree[f.b[i]!]!) : 1);
        this.apply(f, i, Math.max(f.lower[i]!, Math.min(f.upper[i]!, dl)), true);
      }
  }
  solveJoints(
    joints: FrameConstraints,
    dt: number,
    settings: SolverSettings,
    ratio: number,
    extensions?: import("@ningy/physics-constraints").CustomConstraints,
  ): ConstraintConvergence {
    const batch = this.rows;
    let nativeEnd = 0;
    const compile = () => {
      joints.compile(
        batch,
        this.bodies.index,
        this.bodyFrame,
        dt,
        settings.baumgarteFactor,
        settings.maximumBiasVelocity,
      );
      nativeEnd = batch.size;
      extensions?.appendRows(
        batch,
        this.bodies.index,
        this.bodyFrame,
        dt,
        settings.baumgarteFactor,
        settings.maximumBiasVelocity,
      );
    };
    compile();
    const result = this.solveVelocity(batch, {
      iterations: settings.velocityIterations,
      method: settings.solverStrategy === "jacobi" ? "jacobi" : "pgs",
      relaxation: settings.relaxation,
      tolerance: settings.convergenceThreshold,
      warmFactor: settings.warmStarting ? settings.warmStartFactor * ratio : 0,
    });
    joints.finish(batch, dt, nativeEnd);
    extensions?.finish(batch, dt, nativeEnd);
    for (
      let pass = 0;
      pass < settings.positionIterations && (joints.size || extensions?.size);
      pass++
    ) {
      compile();
      this.project(batch, settings.positionCorrection, settings.maxCorrection);
    }
    return result;
  }
}
