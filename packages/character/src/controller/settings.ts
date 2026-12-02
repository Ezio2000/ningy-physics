import { numberParameter, type Values } from "@ningy/physics-config";
const length = (v: number, desc: string) =>
  numberParameter(v, 0, 1000, { description: desc, unit: "m" });
export const characterParameters = {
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
} as const;
export type CharacterSettings = Values<typeof characterParameters>;
