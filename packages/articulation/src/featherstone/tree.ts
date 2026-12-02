import { type Vector3 } from "@ningy/physics-math";
import { LinkState } from "../link/link.js";
import {
  addTransformedInertia,
  addTranspose6,
  crossForce,
  crossMotion,
  factorJoint,
  mul6,
  solveJoint,
} from "../spatial-vector/spatial.js";
export interface ArticulationEnvironment {
  readonly gravity?: Vector3;
  /** Six link-frame entries per link, moment about link origin followed by force. */
  readonly wrenches?: ArrayLike<number>;
}
const earth: Vector3 = [0, -9.81, 0],
  zero: Vector3 = [0, 0, 0];
export class TreeDynamics {
  private readonly scratch = new Float64Array(6);
  private readonly jointWork = new Float64Array(6);
  private readonly matrix = new Float64Array(36);
  private readonly product = new Float64Array(36);
  private readonly frame = new Float64Array(7);
  private readonly base = new Float64Array(6);
  constructor(readonly links: readonly LinkState[]) {}
  frames(q: Float64Array): void {
    for (const l of this.links) l.updateFrame(q, this.links[l.parent], this.frame);
  }
  private velocityBias(
    q: Float64Array,
    v: ArrayLike<number> | undefined,
    environment: ArticulationEnvironment,
    inertias: boolean,
  ): void {
    this.frames(q);
    const ext = environment.wrenches;
    for (let i = 0; i < this.links.length; i++) {
      const l = this.links[i]!,
        parent = this.links[l.parent],
        n = l.degrees;
      if (parent) mul6(l.x, parent.v, l.v);
      else l.v.fill(0);
      for (let r = 0; r < 6; r++) {
        let a = 0;
        if (v) for (let j = 0; j < n; j++) a += l.s[r * n + j]! * v[l.vOffset + j]!;
        l.vj[r] = a;
        l.v[r] = l.v[r]! + a;
      }
      crossMotion(l.v, l.vj, l.c);
      mul6(l.inertia, l.v, this.scratch);
      crossForce(l.v, this.scratch, l.p);
      if (ext) for (let k = 0; k < 6; k++) l.p[k] = l.p[k]! - ext[6 * i + k]!;
      if (inertias) l.ia.set(l.inertia);
    }
    const g = environment.gravity ?? earth;
    this.base[3] = -g[0];
    this.base[4] = -g[1];
    this.base[5] = -g[2];
  }
  /** Three ABA passes visit each edge a bounded number of times, for fixed maximum joint width six. */
  forward(
    q: Float64Array,
    v: ArrayLike<number> | undefined,
    effort: ArrayLike<number>,
    env: ArticulationEnvironment,
    out: Float64Array,
  ): void {
    this.velocityBias(q, v, env, true);
    for (let k = this.links.length - 1; k >= 0; k--) {
      const l = this.links[k]!,
        n = l.degrees,
        parent = this.links[l.parent];
      for (let r = 0; r < 6; r++)
        for (let j = 0; j < n; j++) {
          let a = 0;
          for (let c = 0; c < 6; c++) a += l.ia[r * 6 + c]! * l.s[c * n + j]!;
          l.u[r * n + j] = a;
        }
      for (let j = 0; j < n; j++) {
        let force = effort[l.vOffset + j]!;
        for (let r = 0; r < 6; r++) force -= l.s[r * n + j]! * l.p[r]!;
        l.rhs[j] = force;
        for (let h = 0; h <= j; h++) {
          let a = 0;
          for (let r = 0; r < 6; r++) a += l.s[r * n + j]! * l.u[r * n + h]!;
          l.d[j * n + h] = a;
        }
      }
      factorJoint(l.d, n);
      if (!parent) continue;
      for (let r = 0; r < 6; r++) {
        for (let j = 0; j < n; j++) this.jointWork[j] = l.u[r * n + j]!;
        solveJoint(l.d, n, this.jointWork);
        for (let j = 0; j < n; j++) l.w[r * n + j] = this.jointWork[j]!;
      }
      for (let r = 0; r < 6; r++)
        for (let c = r; c < 6; c++) {
          let a = l.ia[r * 6 + c]!;
          for (let j = 0; j < n; j++) a -= l.w[r * n + j]! * l.u[c * n + j]!;
          this.matrix[r * 6 + c] = a;
          this.matrix[c * 6 + r] = a;
        }
      mul6(this.matrix, l.c, this.scratch);
      for (let r = 0; r < 6; r++) {
        let a = l.p[r]! + this.scratch[r]!;
        for (let j = 0; j < n; j++) a += l.w[r * n + j]! * l.rhs[j]!;
        this.scratch[r] = a;
      }
      addTranspose6(l.x, this.scratch, parent.p);
      addTransformedInertia(this.matrix, l.x, parent.ia, this.product);
    }
    for (const l of this.links) {
      const n = l.degrees;
      mul6(l.x, this.links[l.parent]?.a ?? this.base, l.a);
      for (let r = 0; r < 6; r++) l.a[r] = l.a[r]! + l.c[r]!;
      for (let j = 0; j < n; j++) {
        let a = l.rhs[j]!;
        for (let r = 0; r < 6; r++) a -= l.u[r * n + j]! * l.a[r]!;
        this.jointWork[j] = a;
      }
      solveJoint(l.d, n, this.jointWork);
      for (let j = 0; j < n; j++) {
        const a = this.jointWork[j]!;
        out[l.vOffset + j] = a;
        for (let r = 0; r < 6; r++) l.a[r] = l.a[r]! + l.s[r * n + j]! * a;
      }
    }
  }
  /** Recursive Newton–Euler inverse dynamics with the same frame and wrench convention. */
  inverse(
    q: Float64Array,
    v: ArrayLike<number>,
    acceleration: ArrayLike<number>,
    env: ArticulationEnvironment,
    out: Float64Array,
  ): void {
    this.velocityBias(q, v, env, false);
    for (const l of this.links) {
      mul6(l.x, this.links[l.parent]?.a ?? this.base, l.a);
      const n = l.degrees;
      for (let r = 0; r < 6; r++) {
        let a = l.a[r]! + l.c[r]!;
        for (let j = 0; j < n; j++) a += l.s[r * n + j]! * acceleration[l.vOffset + j]!;
        l.a[r] = a;
      }
      mul6(l.inertia, l.a, this.scratch);
      for (let r = 0; r < 6; r++) l.p[r] = l.p[r]! + this.scratch[r]!;
    }
    for (let i = this.links.length - 1; i >= 0; i--) {
      const l = this.links[i]!,
        n = l.degrees,
        parent = this.links[l.parent];
      for (let j = 0; j < n; j++) {
        let force = 0;
        for (let r = 0; r < 6; r++) force += l.s[r * n + j]! * l.p[r]!;
        out[l.vOffset + j] = force;
      }
      if (parent) addTranspose6(l.x, l.p, parent.p);
    }
  }
  impulse(q: Float64Array, load: ArrayLike<number>, out: Float64Array): void {
    this.forward(q, undefined, load, { gravity: zero }, out);
  }
}
