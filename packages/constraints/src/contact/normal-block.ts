/** Reusable contact-space Gram matrix and active-set scratch for up to four manifold points. */
export class NormalBlock {
  readonly matrix = new Float64Array(16);
  readonly bias = new Float64Array(4);
  readonly solution = new Float64Array(4);
  readonly factors = new Float64Array(16);
  readonly active = new Int32Array(4);
  readonly work = new Float64Array(4);
  leader = 0;
  constructor(readonly rows: readonly number[]) {}
}
