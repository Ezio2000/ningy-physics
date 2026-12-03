import type { NormalBlock, ContactBatch, ContactFields } from "@ningy/physics-constraints";
/** Active-set LCP of order ≤ 4. A tiny relative diagonal regularizer resolves redundant coplanar normals. */
export function solveNormalComplementarity(block: NormalBlock): boolean {
  const { matrix: k, bias: b, solution: x, factors: l, active, work: y } = block,
    n = block.rows.length;
  let scale = 0;
  for (let i = 0; i < n; i++) scale = Math.max(scale, Math.abs(b[i]!));
  const tol = 1e-9 * Math.max(1e-8, scale);
  for (let mask = (1 << n) - 1; mask >= 0; mask--) {
    let count = 0;
    for (let j = 0; j < n; j++) if (mask & (1 << j)) active[count++] = j;
    let feasible = true;
    for (let i = 0; i < count && feasible; i++) {
      const row = active[i]!;
      for (let j = 0; j <= i; j++) {
        let value = k[4 * row + active[j]!]!;
        for (let p = 0; p < j; p++) value -= l[4 * i + p]! * l[4 * p + p]! * l[4 * j + p]!;
        if (i === j) {
          const pivot = value + 1e-11 * k[4 * row + row]!;
          if (!(pivot > 0)) {
            feasible = false;
            break;
          }
          l[4 * i + i] = pivot;
        } else l[4 * i + j] = value / l[4 * j + j]!;
      }
      let rhs = -b[row]!;
      for (let j = 0; j < i; j++) rhs -= l[4 * i + j]! * y[j]!;
      y[i] = rhs;
    }
    if (!feasible) continue;
    x.fill(0, 0, n);
    for (let i = count - 1; i >= 0; i--) {
      const row = active[i]!;
      let value = y[i]! / l[4 * i + i]!;
      for (let j = i + 1; j < count; j++) value -= l[4 * j + i]! * x[active[j]!]!;
      if (value * k[4 * row + row]! < -tol) {
        feasible = false;
        break;
      }
      x[row] = Math.max(0, value);
    }
    if (!feasible) continue;
    for (let i = 0; i < n; i++) {
      let residual = b[i]!;
      for (let j = 0; j < n; j++) residual += k[4 * i + j]! * x[j]!;
      if (residual < -tol || ((mask & (1 << i)) !== 0 && Math.abs(residual) > tol)) {
        feasible = false;
        break;
      }
    }
    if (feasible) return true;
  }
  return false;
}
/**
 * Assembles each manifold's Gram matrix and elects its leader row. A manifold containing an inactive
 * row (sensor, zero normal mass) gets leader −1: its solid rows fall back to scalar projection.
 */
export function prepareNormalBlocks(
  batch: ContactBatch,
  gram: (i: number, j: number) => number,
): void {
  const mass = batch.data.fields.normalMass;
  for (let i = 0; i < batch.size; i++) {
    const block = batch.blockAt(i);
    if (!block || block.rows[0] !== i) continue;
    const rows = block.rows;
    block.leader = i;
    for (let r = 0; r < rows.length; r++) {
      if (!mass[rows[r]!]) {
        block.leader = -1;
        break;
      }
      block.leader = Math.min(block.leader, rows[r]!);
      for (let t = 0; t <= r; t++) {
        const value = gram(rows[r]!, rows[t]!);
        block.matrix[4 * r + t] = block.matrix[4 * t + r] = value;
      }
    }
  }
}
export function solveBlockNormals(
  block: NormalBlock,
  c: ContactFields,
  speed: (i: number) => number,
  apply: (i: number, delta: number) => void,
): void {
  const rows = block.rows;
  for (let r = 0; r < rows.length; r++) {
    const i = rows[r]!;
    let v = speed(i) - c.targetVelocity[i]!;
    for (let j = 0; j < rows.length; j++)
      v -= block.matrix[4 * r + j]! * c.normalImpulse[rows[j]!]!;
    block.bias[r] = v;
  }
  if (solveNormalComplementarity(block)) {
    for (let r = 0; r < rows.length; r++) {
      const i = rows[r]!,
        delta = block.solution[r]! - c.normalImpulse[i]!;
      c.normalImpulse[i] = block.solution[r]!;
      if (delta) apply(i, delta);
    }
  } else {
    // Scalar projection remains well-defined for extremely ill-conditioned blocks.
    for (const i of rows) {
      const old = c.normalImpulse[i]!,
        next = Math.max(0, old + (c.targetVelocity[i]! - speed(i)) * c.normalMass[i]!);
      c.normalImpulse[i] = next;
      apply(i, next - old);
    }
  }
}
