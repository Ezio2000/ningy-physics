import { boolean, defineSchema, float, integer, vector } from "@ningy/physics-config";

/** Time stepping and global forces of a physics world. */
export const worldSchema = defineSchema("world", {
  gravity: vector(3, {
    default: [0, -9.81, 0],
    unit: "m/s^2",
    description: "Uniform gravitational acceleration.",
  }),
  timeStep: float({
    default: 1 / 60,
    min: 1e-5,
    max: 1,
    recommended: [1 / 240, 1 / 30],
    unit: "s",
    description: "Fixed simulation step consumed by step().",
  }),
  substeps: integer({
    default: 1,
    min: 1,
    max: 64,
    recommended: [1, 8],
    description:
      "Full simulation sub-steps per fixed step; more sub-steps improve stiffness and high-speed accuracy.",
  }),
  maxStepsPerFrame: integer({
    default: 8,
    min: 1,
    max: 1024,
    description:
      "Upper bound on fixed steps per step() call; excess time is dropped to avoid a spiral of death.",
  }),
  maxFrameDelta: float({
    default: 0.25,
    min: 0,
    unit: "s",
    description: "Frame time is clamped to this before accumulation.",
  }),
  timeScale: float({
    default: 1,
    min: 0,
    recommended: [0, 4],
    description: "Multiplier applied to frame time (slow motion, fast forward, pause at 0).",
  }),
});

/** Body sleeping: bodies resting for long enough are removed from simulation until disturbed. */
export const sleepSchema = defineSchema("sleep", {
  enabled: boolean({ default: true, description: "Whether resting islands may sleep." }),
  linearThreshold: float({
    default: 0.05,
    min: 0,
    unit: "m/s",
    description: "Linear speed below which a body counts as resting.",
  }),
  angularThreshold: float({
    default: 0.05,
    min: 0,
    unit: "rad/s",
    description: "Angular speed below which a body counts as resting.",
  }),
  timeToSleep: float({
    default: 0.5,
    min: 0,
    unit: "s",
    description: "Time every body of an island must rest before the island sleeps.",
  }),
});
