import { ContractError } from "@ningy/physics-core";
import type { Shape3 } from "../../shape/shapes3.js";
import type { ManifoldBuilder3, Pose3 } from "../manifold-builder3.js";

/** Tolerances shared by all contact generators. */
export interface NarrowPhaseSettings {
  /** Points with separation up to this distance are reported (speculative contacts). */
  readonly speculativeDistance: number;
  /** See `collisionSchema.edgeAxisTolerance`. */
  readonly edgeAxisTolerance: number;
}

/**
 * Computes the contact manifold of two shapes, writing into `out` (already
 * reset). Generators are pure functions of their inputs, which keeps the
 * narrow phase deterministic and independently testable.
 */
export type ContactGenerator3 = (
  shapeA: Shape3,
  poseA: Pose3,
  shapeB: Shape3,
  poseB: Pose3,
  settings: NarrowPhaseSettings,
  out: ManifoldBuilder3,
) => void;

interface Entry {
  readonly generate: ContactGenerator3;
  readonly isSwapped: boolean;
}

/**
 * Dispatch table indexed by the shape type pair. Registering (A, B) also
 * serves (B, A) by swapping inputs and flipping the result, so each pair is
 * implemented once. New shape types extend the table without touching
 * existing generators.
 */
export class ContactDispatcher3 {
  private readonly table = new Map<number, Entry>();

  register(typeA: number, typeB: number, generate: ContactGenerator3): this {
    this.table.set(key(typeA, typeB), { generate, isSwapped: false });
    if (typeA !== typeB) this.table.set(key(typeB, typeA), { generate, isSwapped: true });
    return this;
  }

  supports(typeA: number, typeB: number): boolean {
    return this.table.has(key(typeA, typeB));
  }

  /** Fills `out` with the manifold of the pair; throws when the pair has no generator. */
  generate(
    shapeA: Shape3,
    poseA: Pose3,
    shapeB: Shape3,
    poseB: Pose3,
    settings: NarrowPhaseSettings,
    out: ManifoldBuilder3,
  ): void {
    const entry = this.table.get(key(shapeA.type, shapeB.type));
    if (entry === undefined) {
      throw new ContractError(
        `No contact generator for shape types ${shapeA.type} and ${shapeB.type}`,
      );
    }
    out.reset();
    if (entry.isSwapped) {
      entry.generate(shapeB, poseB, shapeA, poseA, settings, out);
      out.flip();
    } else {
      entry.generate(shapeA, poseA, shapeB, poseB, settings, out);
    }
    out.reduce();
  }
}

function key(a: number, b: number): number {
  return a * 65536 + b;
}
