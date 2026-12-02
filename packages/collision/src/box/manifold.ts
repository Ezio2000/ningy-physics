import type { OrientedBox } from "@ningy/physics-geometry";
import type { ContactGeometry, ContactVisitor } from "../shared/colliders.js";

/** SAT over all face normals and 3D edge cross products, then clipping on the chosen feature. Scratch is reused per world. */
export class BoxManifold {
  axisTolerance = 1e-12;
  private nx = 0;
  private ny = 0;
  private nz = 0;
  private depth = 0;
  private owner = 0;
  get normalX(): number {
    return this.nx;
  }
  get normalY(): number {
    return this.ny;
  }
  get normalZ(): number {
    return this.nz;
  }
  private edgeA = 0;
  private edgeB = 0;
  private readonly first = new Float64Array(48);
  private readonly second = new Float64Array(48);
  private readonly depths = new Float64Array(16);
  private readonly selected = new Int32Array(4);
  private readonly surface = new Float64Array(6);
  round(
    box: OrientedBox,
    r: number,
    x: number,
    y: number,
    z: number,
    roundFirst: boolean,
    c: ContactGeometry,
    visit: ContactVisitor,
    margin = 0,
  ): void {
    // x,y,z point from the box center to the ball center.
    const s = this.surface,
      d = box.surface(x, y, z, s);
    if (d > r + margin) return;
    const sign = roundFirst ? -1 : 1;
    c.nx = sign * s[0]!;
    c.ny = sign * s[1]!;
    c.nz = sign * s[2]!;
    c.depth = Math.max(0, r - d);
    const rx = -r * s[0]!,
      ry = -r * s[1]!,
      rz = -r * s[2]!;
    if (roundFirst) {
      c.rax = rx;
      c.ray = ry;
      c.raz = rz;
      c.rbx = s[3]!;
      c.rby = s[4]!;
      c.rbz = s[5]!;
    } else {
      c.rax = s[3]!;
      c.ray = s[4]!;
      c.raz = s[5]!;
      c.rbx = rx;
      c.rby = ry;
      c.rbz = rz;
    }
    c.feature = box.feature(s[3]!, s[4]!, s[5]!);
    visit(c);
  }
  plane(
    box: OrientedBox,
    dx: number,
    dy: number,
    dz: number,
    nx: number,
    ny: number,
    nz: number,
    c: ContactGeometry,
    visit: ContactVisitor,
    margin = 0,
  ): void {
    // The reference plane center is at d relative to the box center.
    const axis = box.dominantAxis(nx, ny, nz),
      sign = box.dotAxis(axis, nx, ny, nz) > 0 ? -1 : 1,
      vertices = this.first;
    const count = box.writeFace(axis, sign, 0, 0, 0, vertices);
    for (let j = 0; j < count; j++) {
      const x = vertices[3 * j]!,
        y = vertices[3 * j + 1]!,
        z = vertices[3 * j + 2]!;
      const depth = (dx - x) * nx + (dy - y) * ny + (dz - z) * nz;
      if (depth < -margin) continue;
      c.nx = -nx;
      c.ny = -ny;
      c.nz = -nz;
      c.depth = Math.max(0, depth);
      c.rax = x;
      c.ray = y;
      c.raz = z;
      c.rbx = x - dx + depth * nx;
      c.rby = y - dy + depth * ny;
      c.rbz = z - dz + depth * nz;
      c.feature = box.feature(x, y, z);
      visit(c);
    }
  }
  /** Signed SAT separation, positive outside. The selected axis points from A to B. */
  separation(a: OrientedBox, b: OrientedBox, dx: number, dy: number, dz: number): number {
    this.depth = Infinity;
    const dim = a.dimension,
      ua = a.axes,
      ub = b.axes;
    for (let k = 0; k < dim; k++)
      this.axis(a, b, dx, dy, dz, ua[3 * k]!, ua[3 * k + 1]!, ua[3 * k + 2]!, 0, k, 0);
    for (let k = 0; k < dim; k++)
      this.axis(a, b, dx, dy, dz, ub[3 * k]!, ub[3 * k + 1]!, ub[3 * k + 2]!, 1, 0, k);
    if (dim === 3)
      for (let i = 0; i < 3; i++)
        for (let j = 0; j < 3; j++) {
          const x = ua[3 * i + 1]! * ub[3 * j + 2]! - ua[3 * i + 2]! * ub[3 * j + 1]!,
            y = ua[3 * i + 2]! * ub[3 * j]! - ua[3 * i]! * ub[3 * j + 2]!,
            z = ua[3 * i]! * ub[3 * j + 1]! - ua[3 * i + 1]! * ub[3 * j]!,
            length = Math.hypot(x, y, z);
          if (length > this.axisTolerance)
            this.axis(a, b, dx, dy, dz, x / length, y / length, z / length, 2, i, j);
        }
    return -this.depth;
  }
  private axis(
    a: OrientedBox,
    b: OrientedBox,
    dx: number,
    dy: number,
    dz: number,
    x: number,
    y: number,
    z: number,
    owner: number,
    ia: number,
    ib: number,
  ): void {
    const projection = dx * x + dy * y + dz * z,
      depth = a.projectionRadius(x, y, z) + b.projectionRadius(x, y, z) - Math.abs(projection);
    if (depth >= this.depth) return;
    // Near-parallel faces have several nearly identical SAT axes. Preserve the face
    // patch across small rotations; even a tiny positive separation still rejects the pair.
    if (depth >= 0 && Number.isFinite(this.depth) && owner > this.owner) {
      const thickness = Math.min(
        a.half[0]!,
        a.half[1]!,
        b.half[0]!,
        b.half[1]!,
        a.dimension === 3 ? a.half[2]! : Infinity,
        b.dimension === 3 ? b.half[2]! : Infinity,
      );
      if (depth + 0.001 * thickness >= 0.98 * this.depth) return;
    }
    const sign = projection < 0 ? -1 : 1;
    this.nx = sign * x;
    this.ny = sign * y;
    this.nz = sign * z;
    this.depth = depth;
    this.owner = owner;
    this.edgeA = ia;
    this.edgeB = ib;
  }
  boxes(
    a: OrientedBox,
    b: OrientedBox,
    dx: number,
    dy: number,
    dz: number,
    c: ContactGeometry,
    visit: ContactVisitor,
    margin = 0,
  ): void {
    if (this.separation(a, b, dx, dy, dz) > margin) return;
    c.nx = this.nx;
    c.ny = this.ny;
    c.nz = this.nz;
    if (this.owner === 2) {
      this.edges(a, b, dx, dy, dz, c, visit);
      return;
    }
    const refA = this.owner === 0,
      ref = refA ? a : b,
      incident = refA ? b : a,
      axis = refA ? this.edgeA : this.edgeB;
    const sign = refA ? 1 : -1,
      rx = sign * this.nx,
      ry = sign * this.ny,
      rz = sign * this.nz;
    // Clip in reference-center coordinates, keeping absolute world offsets small.
    const ix = sign * dx,
      iy = sign * dy,
      iz = sign * dz,
      ia = incident.dominantAxis(rx, ry, rz);
    let src = this.first,
      dst = this.second,
      count = incident.writeFace(
        ia,
        incident.dotAxis(ia, rx, ry, rz) > 0 ? -1 : 1,
        ix,
        iy,
        iz,
        src,
      );
    for (let k = 0; k < ref.dimension; k++) {
      if (k === axis) continue;
      for (let side = -1; side <= 1; side += 2) {
        count = this.clip(
          src,
          count,
          dst,
          side * ref.axes[3 * k]!,
          side * ref.axes[3 * k + 1]!,
          side * ref.axes[3 * k + 2]!,
          ref.half[k]!,
          ref.dimension === 2,
        );
        if (!count) return;
        const swap = src;
        src = dst;
        dst = swap;
      }
    }
    let inside = 0;
    const tolerance =
      64 * Number.EPSILON * Math.max(ref.half[axis]!, Math.abs(ix), Math.abs(iy), Math.abs(iz));
    for (let j = 0; j < count; j++) {
      const x = src[3 * j]!,
        y = src[3 * j + 1]!,
        z = src[3 * j + 2]!,
        d = ref.half[axis]! - (x * rx + y * ry + z * rz);
      if (d < -Math.max(margin, tolerance)) continue;
      dst[3 * inside] = x;
      dst[3 * inside + 1] = y;
      dst[3 * inside + 2] = z;
      this.depths[inside++] = Math.max(0, d);
    }
    const kept = this.reduce(dst, inside, ref.dimension === 2 ? 2 : 4);
    for (let k = 0; k < kept; k++) {
      const i = this.selected[k]!,
        x = dst[3 * i]!,
        y = dst[3 * i + 1]!,
        z = dst[3 * i + 2]!,
        d = this.depths[i]!;
      const ax = x + d * rx,
        ay = y + d * ry,
        az = z + d * rz,
        bx = x - ix,
        by = y - iy,
        bz = z - iz;
      c.rax = refA ? ax : bx;
      c.ray = refA ? ay : by;
      c.raz = refA ? az : bz;
      c.rbx = refA ? bx : ax;
      c.rby = refA ? by : ay;
      c.rbz = refA ? bz : az;
      c.depth = d;
      c.feature = a.feature(c.rax, c.ray, c.raz) * 32 + b.feature(c.rbx, c.rby, c.rbz);
      visit(c);
    }
  }
  private clip(
    src: Float64Array,
    count: number,
    dst: Float64Array,
    nx: number,
    ny: number,
    nz: number,
    h: number,
    line: boolean,
  ): number {
    let n = 0;
    const start = line ? 0 : count - 1;
    let ax = src[3 * start]!,
      ay = src[3 * start + 1]!,
      az = src[3 * start + 2]!,
      da = ax * nx + ay * ny + az * nz - h;
    for (let j = 0; j < count; j++) {
      const x = src[3 * j]!,
        y = src[3 * j + 1]!,
        z = src[3 * j + 2]!,
        d = x * nx + y * ny + z * nz - h;
      if ((da < 0 && d > 0) || (da > 0 && d < 0)) {
        const t = da / (da - d);
        dst[3 * n] = ax + t * (x - ax);
        dst[3 * n + 1] = ay + t * (y - ay);
        dst[3 * n + 2] = az + t * (z - az);
        n++;
      }
      if (d <= 0) {
        dst[3 * n] = x;
        dst[3 * n + 1] = y;
        dst[3 * n + 2] = z;
        n++;
      }
      ax = x;
      ay = y;
      az = z;
      da = d;
    }
    return n;
  }
  private reduce(points: Float64Array, count: number, limit: number): number {
    if (count <= limit) {
      for (let i = 0; i < count; i++) this.selected[i] = i;
      return count;
    }
    let first = 0;
    for (let i = 1; i < count; i++) if (this.depths[i]! > this.depths[first]!) first = i;
    this.selected[0] = first;
    // Keep the deepest feature, then maximize the spacing of the retained support points.
    for (let k = 1; k < limit; k++) {
      let best = -1,
        score = -1;
      for (let i = 0; i < count; i++) {
        let nearest = Infinity;
        for (let j = 0; j < k; j++) {
          const t = this.selected[j]!;
          if (t === i) {
            nearest = -1;
            break;
          }
          const x = points[3 * i]! - points[3 * t]!,
            y = points[3 * i + 1]! - points[3 * t + 1]!,
            z = points[3 * i + 2]! - points[3 * t + 2]!;
          nearest = Math.min(nearest, x * x + y * y + z * z);
        }
        if (nearest > score) {
          score = nearest;
          best = i;
        }
      }
      this.selected[k] = best;
    }
    return limit;
  }
  private edgeCenter(box: OrientedBox, axis: number, sign: number, out: Float64Array): void {
    out[0] = out[1] = out[2] = 0;
    for (let k = 0; k < 3; k++) {
      if (k === axis) continue;
      const h = (box.dotAxis(k, this.nx, this.ny, this.nz) * sign >= 0 ? 1 : -1) * box.half[k]!;
      for (let d = 0; d < 3; d++) out[d] = out[d]! + h * box.axes[3 * k + d]!;
    }
  }
  private edges(
    a: OrientedBox,
    b: OrientedBox,
    dx: number,
    dy: number,
    dz: number,
    c: ContactGeometry,
    visit: ContactVisitor,
  ): void {
    const ia = this.edgeA,
      ib = this.edgeB,
      u = a.axes,
      v = b.axes,
      p = this.first,
      q = this.second;
    this.edgeCenter(a, ia, 1, p);
    this.edgeCenter(b, ib, -1, q);
    const x = dx + q[0]! - p[0]!,
      y = dy + q[1]! - p[1]!,
      z = dz + q[2]! - p[2]!,
      du = a.dotAxis(ia, x, y, z),
      dv = b.dotAxis(ib, x, y, z);
    const uv = a.dotAxis(ia, v[3 * ib]!, v[3 * ib + 1]!, v[3 * ib + 2]!),
      ha = a.half[ia]!,
      hb = b.half[ib]!;
    let s = Math.min(ha, Math.max(-ha, (du - uv * dv) / Math.max(Number.EPSILON, 1 - uv * uv)));
    const t = Math.min(hb, Math.max(-hb, s * uv - dv));
    s = Math.min(ha, Math.max(-ha, du + t * uv));
    c.rax = p[0]! + s * u[3 * ia]!;
    c.ray = p[1]! + s * u[3 * ia + 1]!;
    c.raz = p[2]! + s * u[3 * ia + 2]!;
    c.rbx = q[0]! + t * v[3 * ib]!;
    c.rby = q[1]! + t * v[3 * ib + 1]!;
    c.rbz = q[2]! + t * v[3 * ib + 2]!;
    c.depth = Math.max(0, this.depth);
    c.feature = a.feature(c.rax, c.ray, c.raz) * 32 + b.feature(c.rbx, c.rby, c.rbz);
    visit(c);
  }
}
