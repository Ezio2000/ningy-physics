import type { Preset } from "@ningy/physics-config";

/**
 * Built-in presets. Values are starting points chosen from solver
 * convergence and cost trade-offs; they are refined as benchmark data
 * accumulates (see BENCHMARKS.md).
 */
export const BUILTIN_PRESETS: readonly Preset[] = [
  { name: "default", description: "Engine defaults.", values: {} },
  {
    name: "performance",
    description: "Fewer iterations and a larger broad-phase margin.",
    values: {
      solver: { velocityIterations: 4, positionIterations: 1 },
      collision: { aabbMargin: 0.2 },
    },
  },
  {
    name: "balanced",
    description: "Defaults stated explicitly.",
    values: { solver: { velocityIterations: 8, positionIterations: 3 } },
  },
  {
    name: "high-precision",
    description: "More iterations, two sub-steps and a tighter slop.",
    values: {
      world: { substeps: 2 },
      solver: { velocityIterations: 20, positionIterations: 8, penetrationSlop: 0.002 },
    },
  },
  {
    name: "mobile",
    extends: ["performance"],
    description: "Performance preset with fewer catch-up steps per frame.",
    values: { world: { maxStepsPerFrame: 4 } },
  },
  { name: "desktop", extends: ["balanced"], description: "Balanced settings.", values: {} },
  {
    name: "stable-stacking",
    description: "Extra iterations for tall stacks and faster sleeping.",
    values: {
      solver: { velocityIterations: 16, positionIterations: 6 },
      sleep: { timeToSleep: 0.3 },
    },
  },
  {
    name: "high-speed",
    description: "Sub-steps and a larger speculative distance for fast bodies.",
    values: { world: { substeps: 4 }, collision: { speculativeDistance: 0.1 } },
  },
  {
    name: "large-world",
    description: "Larger broad-phase margin for big, sparse scenes.",
    values: { collision: { aabbMargin: 0.5 } },
  },
  {
    name: "debug",
    description: "Disables sleeping so every body stays observable.",
    values: { sleep: { enabled: false } },
  },
];
