import { createContactGeometry, type ContactGeometry, type ContactVisitor } from "./geometry.js";
function d2(a: ContactGeometry, b: ContactGeometry): number {
  return (a.rax - b.rax) ** 2 + (a.ray - b.ray) ** 2 + (a.raz - b.raz) ** 2;
}
/** Reduce each subshape patch. A single anchor takes the patch centroid to avoid an artificial moment. */
export class ContactReduction {
  private readonly points = Array.from({ length: 4 }, createContactGeometry);
  private size = 0;
  private maximum = 4;
  private visit: ContactVisitor = () => {};
  run(maximum: number, visit: ContactVisitor, generate: (emit: ContactVisitor) => void): void {
    this.maximum = maximum;
    this.visit = visit;
    this.size = 0;
    generate(this.take);
    this.flush();
  }
  private readonly take = (c: Readonly<ContactGeometry>) => {
    const first = this.points[0]!;
    if (
      this.size &&
      (first.subshapeA !== c.subshapeA || first.subshapeB !== c.subshapeB || this.size === 4)
    )
      this.flush();
    const out = this.points[this.size++]!;
    if (c.restGap === undefined) delete out.restGap;
    if (!c.material) delete out.material;
    Object.assign(out, c);
  };
  private flush(): void {
    const n = this.size;
    if (!n) return;
    this.size = 0;
    const a = this.points;
    if (n <= this.maximum) {
      for (let i = 0; i < n; i++) this.visit(a[i]!);
      return;
    }
    if (this.maximum === 1) {
      const p = a[0]!;
      for (const key of ["rax", "ray", "raz", "rbx", "rby", "rbz", "depth"] as const) {
        let sum = 0;
        for (let i = 0; i < n; i++) sum += a[i]![key];
        p[key] = sum / n;
      }
      this.visit(p);
      return;
    }
    let first = 0,
      second = 1,
      max = -1;
    for (let i = 0; i < n; i++)
      for (let j = i + 1; j < n; j++) {
        const d = d2(a[i]!, a[j]!);
        if (d > max) {
          max = d;
          first = i;
          second = j;
        }
      }
    this.visit(a[first]!);
    this.visit(a[second]!);
    if (this.maximum === 2) return;
    let next = 0;
    max = -1;
    for (let i = 0; i < n; i++)
      if (i !== first && i !== second) {
        const d = Math.min(d2(a[i]!, a[first]!), d2(a[i]!, a[second]!));
        if (d > max) {
          max = d;
          next = i;
        }
      }
    this.visit(a[next]!);
  }
}
