/** Greedy shortest-first symmetric neighborhood. Candidate and degree buffers persist across rebuilds. */
export class CappedPairs {
  private a = new Uint32Array(0);
  private b = new Uint32Array(0);
  private distance = new Float64Array(0);
  private order = new Uint32Array(0);
  private degree = new Uint32Array(0);
  private count = 0;
  private kept = 0;
  begin(points: number): void {
    this.count = this.kept = 0;
    if (points > this.degree.length)
      this.degree = new Uint32Array(Math.max(points, 2 * this.degree.length));
    this.degree.fill(0, 0, points);
  }
  add(a: number, b: number, d2: number): void {
    const i = this.count++;
    if (i === this.a.length) {
      const cap = Math.max(16, 2 * i),
        left = new Uint32Array(cap),
        right = new Uint32Array(cap),
        distance = new Float64Array(cap);
      left.set(this.a);
      right.set(this.b);
      distance.set(this.distance);
      this.a = left;
      this.b = right;
      this.distance = distance;
      this.order = new Uint32Array(cap);
    }
    this.a[i] = a;
    this.b[i] = b;
    this.distance[i] = d2;
  }
  select(maximum: number): void {
    const order = this.order.subarray(0, this.count);
    for (let i = 0; i < order.length; i++) order[i] = i;
    order.sort(
      (i, j) =>
        this.distance[i]! - this.distance[j]! || this.a[i]! - this.a[j]! || this.b[i]! - this.b[j]!,
    );
    for (let i = 0; i < order.length; i++) {
      const pair = order[i]!,
        a = this.a[pair]!,
        b = this.b[pair]!;
      if (this.degree[a]! >= maximum || this.degree[b]! >= maximum) continue;
      this.degree[a] = this.degree[a]! + 1;
      this.degree[b] = this.degree[b]! + 1;
      order[this.kept++] = pair;
    }
  }
  visit(fn: (a: number, b: number) => void): void {
    for (let i = 0; i < this.kept; i++) {
      const p = this.order[i]!;
      fn(this.a[p]!, this.b[p]!);
    }
  }
}
