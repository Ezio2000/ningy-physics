import { ContractError } from "@ningy/physics-core";

/** Tolerances shared by all contact generators. */
export interface NarrowPhaseSettings {
  /** Points with separation up to this distance are reported (speculative contacts). */
  readonly speculativeDistance: number;
  /** Box SAT bias in 3D (see `collisionSchema.edgeAxisTolerance`); unused in 2D. */
  readonly edgeAxisTolerance: number;
}

/** Manifold scratch the dispatcher drives. */
export interface ManifoldOutput {
  reset(): void;
  /** Swaps the roles of A and B. */
  flip(): void;
  /** Reduces candidate points to the manifold capacity. */
  reduce(): void;
}

/**
 * Computes the contact manifold of two shapes into `out` (already reset).
 * Generators are pure functions of their inputs, which keeps the narrow
 * phase deterministic and independently testable.
 */
export type ContactGenerator<TShape, TPose, TOut> = (
  shapeA: TShape,
  poseA: TPose,
  shapeB: TShape,
  poseB: TPose,
  settings: NarrowPhaseSettings,
  out: TOut,
) => void;

interface Entry<TShape, TPose, TOut> {
  readonly generate: ContactGenerator<TShape, TPose, TOut>;
  readonly isSwapped: boolean;
}

/**
 * Dispatch table indexed by the shape type pair. Registering (A, B) also
 * serves (B, A) by swapping inputs and flipping the result, so each pair is
 * implemented once. New shape types extend the table without touching
 * existing generators. Used by both dimensions with their own shape, pose
 * and manifold types.
 */
export class ContactDispatcher<
  TShape extends { readonly type: number },
  TPose,
  TOut extends ManifoldOutput,
> {
  private readonly table = new Map<number, Entry<TShape, TPose, TOut>>();

  register(typeA: number, typeB: number, generate: ContactGenerator<TShape, TPose, TOut>): this {
    this.table.set(key(typeA, typeB), { generate, isSwapped: false });
    if (typeA !== typeB) this.table.set(key(typeB, typeA), { generate, isSwapped: true });
    return this;
  }

  supports(typeA: number, typeB: number): boolean {
    return this.table.has(key(typeA, typeB));
  }

  /** Fills `out` with the manifold of the pair; throws when the pair has no generator. */
  generate(
    shapeA: TShape,
    poseA: TPose,
    shapeB: TShape,
    poseB: TPose,
    settings: NarrowPhaseSettings,
    out: TOut,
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
