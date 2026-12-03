import { withNumericGuides } from "@ningy/physics-config";
import {
  copyStateValue,
  integer,
  SeededRandom,
  stateRecord,
  type StateValue,
} from "@ningy/physics-core";
import { Configuration, vectorParameter, numberParameter, type Patch } from "@ningy/physics-config";
import type { Vector2 } from "@ningy/physics-math";
import { ParticleSystem2D, type PlanarStage } from "../system/planar.js";
export const planarEmitterParameters = withNumericGuides(
  {
    origin: vectorParameter<Vector2>([0, 0], { description: "Emission center", unit: "m" }),
    velocity: vectorParameter<Vector2>([0, 0], { description: "Emission velocity", unit: "m/s" }),
    spread: numberParameter(0, 0, 1e7, { description: "Emission disk radius", unit: "m" }),
    rate: numberParameter(1, 0, 1e7, { description: "New particles per second" }),
    lifetime: numberParameter(1, 1e-9, 1e10, { description: "Particle lifetime", unit: "s" }),
    maximum: numberParameter(
      10000,
      0,
      1e7,
      { description: "Active group population cap" },
      "integer",
    ),
  },
  { spread: [[0, 2], [0, 10], 0.01] },
);
export class PlanarEmitter implements PlanarStage {
  readonly kind = "planar-emitter";
  readonly configuration = new Configuration(planarEmitterParameters, "system");
  private remainder = 0;
  private random: SeededRandom;
  constructor(
    readonly particles: ParticleSystem2D,
    settings: Patch<typeof planarEmitterParameters> = {},
    seed = 1,
  ) {
    this.configuration.update(settings);
    this.random = new SeededRandom(seed);
    particles.addStage(this);
  }
  emit(h: number): void {
    const c = this.configuration.resolve(),
      total = this.remainder + h * c.rate,
      count = Math.floor(total + 1e-12);
    this.remainder = Math.max(0, total - count);
    const available = Math.min(count, Math.max(0, c.maximum - this.particles.size));
    for (let i = 0; i < available; i++) this.spawn(c);
  }
  private spawn(c: ReturnType<typeof this.configuration.resolve>): void {
    const angle = this.random.next() * 2 * Math.PI,
      r = c.spread * Math.sqrt(this.random.next());
    this.particles.create({
      position: [c.origin[0] + r * Math.cos(angle), c.origin[1] + r * Math.sin(angle)],
      velocity: c.velocity,
      lifetime: c.lifetime,
    });
  }
  capture(): StateValue {
    return copyStateValue({
      settings: this.configuration.snapshot(),
      remainder: this.remainder,
      seed: this.random.state,
    });
  }
  static fromSnapshot(p: ParticleSystem2D, raw: StateValue): PlanarEmitter {
    const s = stateRecord(raw),
      cfg = new Configuration(planarEmitterParameters, "system");
    cfg.restore(s.settings);
    if (
      typeof s.remainder !== "number" ||
      !(s.remainder >= 0 && s.remainder < 1) ||
      typeof s.seed !== "number"
    )
      throw new RangeError("Invalid planar emission state");
    const e = new PlanarEmitter(
      p,
      cfg.snapshot().overrides,
      integer(s.seed, 1, 0xffffffff, "seed"),
    );
    e.remainder = s.remainder;
    return e;
  }
}
