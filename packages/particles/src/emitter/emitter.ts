import { withNumericGuides } from "@ningy/physics-config";
import {
  SeededRandom,
  integer,
  copyStateValue,
  stateRecord,
  type StateValue,
} from "@ningy/physics-core";
import { Configuration, numberParameter, vectorParameter, type Patch } from "@ningy/physics-config";
import type { Vector3 } from "@ningy/physics-math";
import type { ParticleSystem3D } from "../system/particle-system.js";
export const emitterParameters = withNumericGuides(
  {
    rate: numberParameter(10, 0, 1e7, { description: "Particles emitted per second", unit: "1/s" }),
    origin: vectorParameter<Vector3>([0, 0, 0], { description: "Emitter position", unit: "m" }),
    velocity: vectorParameter<Vector3>([0, 1, 0], {
      description: "Mean emission velocity",
      unit: "m/s",
    }),
    spread: numberParameter(0, 0, 1e6, {
      description: "Uniform velocity spread per axis",
      unit: "m/s",
    }),
    lifetime: numberParameter(1, 1e-9, 1e9, {
      description: "Emitted particle lifetime",
      unit: "s",
    }),
  },
  { spread: [[0, 2], [0, 10], 0.01] },
);
/** Fixed-rate emitter. Fractional particle count and PRNG state belong to this emitter. */
export class ParticleEmitter {
  readonly configuration = new Configuration(emitterParameters, "group");
  private random: SeededRandom;
  private carry = 0;
  private count = 0;
  private readonly detach: () => void;
  constructor(
    readonly particles: ParticleSystem3D,
    options: Patch<typeof emitterParameters> = {},
    seed = 1,
  ) {
    this.configuration.update(options);
    this.random = new SeededRandom(seed);
    this.detach = particles.addStage({
      archive: { kind: "emitter", capture: () => this.snapshot() },
      emit: (_, dt) => {
        const amount = this.carry + this.configuration.get("rate") * dt,
          nearest = Math.round(amount),
          n =
            Math.abs(amount - nearest) <= 8 * Number.EPSILON * Math.max(1, amount)
              ? nearest
              : Math.floor(amount);
        this.burst(n);
        this.carry = Math.max(0, amount - n);
      },
    });
  }
  get emitted(): number {
    return this.count;
  }
  burst(n: number): void {
    integer(n, 0, 0x7fffffff, "burst count");
    const s = this.configuration.resolve();
    for (let i = 0; i < n; i++) {
      const velocity: Vector3 = [
        s.velocity[0] + s.spread * (2 * this.random.next() - 1),
        s.velocity[1] + s.spread * (2 * this.random.next() - 1),
        s.velocity[2] + s.spread * (2 * this.random.next() - 1),
      ];
      this.particles.create({ position: s.origin, velocity, lifetime: s.lifetime });
      this.count++;
    }
  }
  snapshot(): StateValue {
    return {
      configuration: copyStateValue(this.configuration.snapshot()),
      random: this.random.state,
      carry: this.carry,
      emitted: this.count,
    };
  }
  static fromSnapshot(particles: ParticleSystem3D, value: StateValue): ParticleEmitter {
    const s = stateRecord(value);
    if (
      typeof s.random !== "number" ||
      typeof s.carry !== "number" ||
      !(s.carry >= 0 && s.carry < 1) ||
      typeof s.emitted !== "number"
    )
      throw new TypeError("Invalid emitter state");
    const count = integer(s.emitted, 0, Number.MAX_SAFE_INTEGER, "emitted count"),
      out = new ParticleEmitter(particles, {}, s.random);
    try {
      out.configuration.restore(s.configuration);
      out.carry = s.carry;
      out.count = count;
      return out;
    } catch (error) {
      out.dispose();
      throw error;
    }
  }
  dispose(): void {
    this.detach();
  }
}
