import type { BroadPhase } from "@ningy/physics-collision";
import type { ContactBatch } from "@ningy/physics-constraints";
import type { SolverSettings } from "@ningy/physics-solver";
export type WorldContactSolver<Bodies> = (
  bodies: Bodies,
  contacts: ContactBatch,
  settings: SolverSettings,
  dtRatio: number,
  dt: number,
) => void | import("@ningy/physics-solver").ConstraintConvergence;

/** Per-world executable strategies. Both ordinary contacts and CCD impacts use the selected solver. */
export interface WorldAlgorithms<Bodies> {
  readonly backends?: import("@ningy/physics-compute").BackendRegistry;
  readonly constraintRegistry?: import("@ningy/physics-constraints").ConstraintRegistry;
  readonly dispatch?: import("@ningy/physics-collision").CollisionDispatch;
  readonly collisionHooks?: import("@ningy/physics-collision").CollisionHooks;
  readonly fieldRegistry?: import("@ningy/physics-dynamics").ForceFieldRegistry;
  readonly integrator?: import("@ningy/physics-dynamics").MotionIntegrator;
  readonly state?: import("./snapshot.js").StateParticipant;
  readonly broadPhase?: BroadPhase;
  readonly solveContacts?: WorldContactSolver<Bodies>;
}
