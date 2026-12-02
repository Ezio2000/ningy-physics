/** LU with row-scaled partial pivoting. Reuse the factors for multiple right-hand sides. */
export class LinearSystem {
  private constructor(
    readonly order: number,
    private readonly lu: Float64Array,
    private readonly perm: Int32Array,
    private readonly sign: number,
  ) {}
  static factor(
    matrix: ArrayLike<number>,
    order: number,
    relativeTolerance = Number.EPSILON * order,
  ): LinearSystem | undefined {
    if (!Number.isSafeInteger(order) || order < 1 || matrix.length !== order * order)
      throw new RangeError("Invalid square matrix dimensions");
    if (!Number.isFinite(relativeTolerance) || relativeTolerance < 0)
      throw new RangeError("Invalid pivot tolerance");
    const lu = Float64Array.from(matrix),
      perm = new Int32Array(order),
      scales = new Float64Array(order);
    let sign = 1;
    for (let r = 0; r < order; r++) {
      perm[r] = r;
      let scale = 0;
      for (let c = 0; c < order; c++) {
        const x = lu[r * order + c]!;
        if (!Number.isFinite(x)) throw new RangeError("Nonfinite matrix entry");
        scale = Math.max(scale, Math.abs(x));
      }
      scales[r] = scale;
    }
    for (let k = 0; k < order; k++) {
      let best = k,
        score = 0;
      for (let r = k; r < order; r++) {
        const i = perm[r]!,
          s = scales[i]!,
          ratio = s ? Math.abs(lu[i * order + k]!) / s : 0;
        if (ratio > score) {
          score = ratio;
          best = r;
        }
      }
      if (score <= relativeTolerance) return undefined;
      if (best !== k) {
        const entry = perm[k]!;
        perm[k] = perm[best]!;
        perm[best] = entry;
        sign = -sign;
      }
      const pivot = perm[k]! * order;
      for (let r = k + 1; r < order; r++) {
        const row = perm[r]! * order,
          factor = lu[row + k]! / lu[pivot + k]!;
        lu[row + k] = factor;
        for (let c = k + 1; c < order; c++) lu[row + c] = lu[row + c]! - factor * lu[pivot + c]!;
      }
    }
    return new LinearSystem(order, lu, perm, sign);
  }
  determinant(): number {
    let value = this.sign;
    for (let i = 0; i < this.order; i++) value *= this.lu[this.perm[i]! * this.order + i]!;
    return value;
  }
  /** The output may alias rhs. Forward substitution uses the original equation ordering. */
  solveInto(
    rhs: ArrayLike<number>,
    out: Float64Array = new Float64Array(this.order),
  ): Float64Array {
    const n = this.order;
    if (rhs.length !== n || out.length < n)
      throw new RangeError("Invalid linear solution dimensions");
    const source =
      ArrayBuffer.isView(rhs) && rhs.buffer === out.buffer ? Float64Array.from(rhs) : rhs;
    for (let r = 0; r < n; r++) {
      const index = this.perm[r]!,
        start = index * n;
      let value = source[index]!;
      if (!Number.isFinite(value)) throw new RangeError("Nonfinite right-hand side");
      for (let c = 0; c < r; c++) value -= this.lu[start + c]! * out[c]!;
      out[r] = value;
    }
    for (let r = n - 1; r >= 0; r--) {
      const start = this.perm[r]! * n;
      let value = out[r]!;
      for (let c = r + 1; c < n; c++) value -= this.lu[start + c]! * out[c]!;
      out[r] = value / this.lu[start + r]!;
    }
    return out;
  }
}
