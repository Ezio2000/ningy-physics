import { numberParameter, booleanParameter, type Values } from "@ningy/physics-config";
const parameter = (v: number, max: number, description: string, unit: string) =>
  numberParameter(v, 0, max, { description, unit });
export const vehicleParameters = {
  spring: parameter(32000, 1e8, "Wheel suspension spring rate", "N/m"),
  damper: parameter(3800, 1e7, "Wheel suspension damping", "N s/m"),
  bumpStiffness: parameter(100000, 1e9, "Extra spring rate beyond compression travel", "N/m"),
  antiRoll: parameter(8000, 1e8, "Axle roll coupling", "N/m"),
  longitudinalGrip: parameter(1.15, 10, "Longitudinal tire friction coefficient", "1"),
  lateralGrip: parameter(1.2, 10, "Lateral tire friction coefficient", "1"),
  tireStiffness: parameter(100000, 1e9, "Longitudinal and lateral slip stiffness", "N s/m"),
  rollingResistance: parameter(0.012, 1, "Rolling resistance coefficient", "1"),
  peakTorque: parameter(280, 1e6, "Peak engine torque", "N m"),
  brakeTorque: parameter(1800, 1e7, "Maximum service brake torque per wheel", "N m"),
  differentialLock: parameter(
    0.4,
    1000,
    "Limited-slip coupling per shaft speed difference",
    "N m s/rad",
  ),
  tractionSlip: parameter(0.2, 10, "Traction-control slip threshold", "1"),
  tractionControl: booleanParameter(true, {
    description: "Limit drive torque at excessive wheel slip",
  }),
  maxSteer: parameter(0.5, 1.4, "Maximum individual wheel steer angle", "rad"),
  automatic: booleanParameter(true, { description: "Shift forward gears using engine speed" }),
};
export type VehicleSettings = Values<typeof vehicleParameters>;
