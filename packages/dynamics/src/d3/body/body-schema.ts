import { boolean, defineSchema, float } from "@ningy/physics-config";

/**
 * Per-body parameters. They can be set for the world, for a named body group
 * or for one body; the world resolves them into the body store's columns
 * whenever they change, so integration reads plain numbers.
 */
export const bodySchema = defineSchema("body", {
  linearDamping: float({
    default: 0,
    min: 0,
    recommended: [0, 1],
    display: [0, 5],
    unit: "1/s",
    description: "Linear velocity damping rate c in v ← v / (1 + c·dt).",
    scopes: ["world", "group", "object"],
  }),
  angularDamping: float({
    default: 0.05,
    min: 0,
    recommended: [0, 1],
    display: [0, 5],
    unit: "1/s",
    description: "Angular velocity damping rate c in ω ← ω / (1 + c·dt).",
    scopes: ["world", "group", "object"],
  }),
  gravityFactor: float({
    default: 1,
    recommended: [0, 2],
    display: [-2, 4],
    description: "Multiplier applied to the world gravity for this body.",
    scopes: ["world", "group", "object"],
  }),
  maxLinearSpeed: float({
    default: 400,
    min: 0,
    unit: "m/s",
    description: "Upper bound on linear speed; guards against numerical blow-up.",
    scopes: ["world", "group", "object"],
  }),
  maxAngularSpeed: float({
    default: 50 * Math.PI,
    min: 0,
    unit: "rad/s",
    description: "Upper bound on angular speed.",
    scopes: ["world", "group", "object"],
  }),
  allowSleep: boolean({
    default: true,
    description: "Whether the body may be put to sleep when it comes to rest.",
    scopes: ["world", "group", "object"],
  }),
});
