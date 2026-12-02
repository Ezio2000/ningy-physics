import { withNumericGuides } from "@ningy/physics-config";
import { numberParameter, type Values } from "@ningy/physics-config";
const length = (v: number, desc: string) =>
  numberParameter(v, 0, 1000, { description: desc, unit: "m" });
export const characterParameters = withNumericGuides(
  {
    skin: length(0.002, "Normal clearance on solid surfaces"),
    probeDistance: length(0.08, "Maximum step-down snap"),
    stepOffset: length(0.3, "Maximum walkable riser"),
    slopeLimit: numberParameter(Math.PI / 4, 0, Math.PI / 2, {
      description: "Maximum walkable slope angle",
      unit: "rad",
    }),
    iterations: numberParameter(
      6,
      1,
      32,
      { description: "Sweep and recovery iterations" },
      "integer",
    ),
    pushForce: numberParameter(400, 0, 1e9, {
      description: "Maximum kinematic push force",
      unit: "N",
    }),
    acceleration: numberParameter(35, 0, 1e6, {
      description: "Dynamic horizontal control acceleration",
      unit: "m/s²",
    }),
    uprightFrequency: numberParameter(4, 0, 100, {
      description: "Dynamic upright control frequency",
      unit: "Hz",
    }),
  } as const,
  {
    stepOffset: [[0.1, 0.35], [0, 0.6], 0.01],
    slopeLimit: [
      [0.39269908169872414, 1.0471975511965976],
      [0, 1.5707963267948966],
      0.017453292519943295,
    ],
    skin: [[0.001, 0.01], [0.0001, 0.05], 0.0001],
    probeDistance: [[0.03, 0.15], [0, 0.5], 0.001],
  },
);
export type CharacterSettings = Values<typeof characterParameters>;
