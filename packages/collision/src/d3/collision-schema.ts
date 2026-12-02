import { defineSchema, enumeration, float } from "@ningy/physics-config";

/** Broad- and narrow-phase tuning shared by all 3D colliders. */
export const collisionSchema = defineSchema("collision", {
  broadPhase: enumeration(["dynamic-aabb-tree"], {
    default: "dynamic-aabb-tree",
    description: "Broad-phase strategy.",
    update: "restart",
  }),
  aabbMargin: float({
    default: 0.1,
    min: 0,
    recommended: [0.02, 0.5],
    unit: "m",
    description:
      "Fat AABB margin. Larger margins re-insert moving proxies less often but report more candidate pairs.",
    update: "rebuild",
  }),
  speculativeDistance: float({
    default: 0.02,
    min: 0,
    recommended: [0.005, 0.1],
    unit: "m",
    description:
      "Contact offset: points closer than this are kept as speculative contacts, which stops fast approach without CCD.",
  }),
  contactMatchDistance: float({
    default: 0.05,
    min: 0,
    recommended: [0.01, 0.1],
    unit: "m",
    description:
      "Contact persistence: a new manifold point within this distance of an old one inherits its impulses when feature ids differ.",
  }),
  edgeAxisTolerance: float({
    default: 0.005,
    min: 0,
    unit: "m",
    description:
      "Box SAT bias: an edge axis replaces the best face axis only when it separates by more than this, keeping face manifolds stable.",
  }),
});
