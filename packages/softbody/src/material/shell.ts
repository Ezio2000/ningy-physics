import { withNumericGuides } from "@ningy/physics-config";
import {
  booleanParameter,
  numberParameter,
  type Parameter,
  type Values,
} from "@ningy/physics-config";
const compliance = numberParameter(0, 0, Number.MAX_VALUE, {
  description: "Axial stretch compliance",
  unit: "m/N",
});
function optionalCompliance<T extends string>(
  mode: T,
  description: string,
  unit: string,
): Parameter<number | T> {
  return {
    type: "compliance",
    unit,
    description,
    defaultValue: mode,
    parse: (v) => (v === mode ? mode : compliance.parse(v)),
  };
}
export const shellParameters = withNumericGuides(
  {
    stretchCompliance: compliance,
    shearCompliance: optionalCompliance(
      "stretch",
      "Diagonal stretch compliance, or inherit axial stretch",
      "m/N",
    ),
    bendingCompliance: optionalCompliance(
      "disabled",
      "Rope spanning-edge or surface dihedral compliance",
      "m/N or rad/(N·m)",
    ),
    iterations: numberParameter(
      8,
      1,
      256,
      { description: "Constraint projection passes" },
      "integer",
    ),
    pressure: numberParameter(0, -1e9, 1e9, {
      description: "Pressure difference across oriented faces",
      unit: "Pa",
    }),
    drag: numberParameter(0, 0, 1e6, {
      description: "Normal aerodynamic drag coefficient",
      unit: "kg/m³",
    }),
    selfCollision: booleanParameter(false, {
      description: "Enable vertex to nonadjacent face contact",
    }),
    thickness: numberParameter(0.02, 0, 1e3, { description: "Contact thickness", unit: "m" }),
    yieldStrain: numberParameter(0.1, 0, 1e6, {
      description: "Rest-length creep strain threshold",
    }),
    plasticRate: numberParameter(0, 0, 1e5, { description: "Edge creep rate", unit: "1/s" }),
    fractureEnabled: booleanParameter(false, {
      description: "Tear overstretched edges and retire affected triangles",
    }),
    fractureStrain: numberParameter(0.6, 0, 1e6, { description: "Tensile fracture threshold" }),
  },
  {
    stretchCompliance: [[0, 0.001], [0, 0.1], 0.00001],
    pressure: [[-10, 10], [-100, 100], 0.1],
    drag: [[0, 2], [0, 10], 0.01],
    plasticRate: [[0, 1], [0, 5], 0.01],
    iterations: [[4, 16], [1, 32], 1],
  },
);

export type ShellSettings = Values<typeof shellParameters>;
