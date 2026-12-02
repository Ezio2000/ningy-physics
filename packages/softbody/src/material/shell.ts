import { booleanParameter, numberParameter } from "@ningy/physics-config";
export const shellParameters = {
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
  yieldStrain: numberParameter(0.1, 0, 1e6, { description: "Rest-length creep strain threshold" }),
  plasticRate: numberParameter(0, 0, 1e5, { description: "Edge creep rate", unit: "1/s" }),
  fractureEnabled: booleanParameter(false, {
    description: "Tear overstretched edges and retire affected triangles",
  }),
  fractureStrain: numberParameter(0.6, 0, 1e6, { description: "Tensile fracture threshold" }),
};
