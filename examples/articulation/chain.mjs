import { Articulation, MassProperties3D } from "@ningy/physics";
const link = { ...MassProperties3D.box([0.5, 0.07, 0.07], 1), center: [0.5, 0, 0] };
const arm = new Articulation([
  { name: "upper", parent: -1, joint: { kind: "revolute", axis: [0, 0, 1] }, properties: link },
  {
    name: "forearm",
    parent: 0,
    joint: { kind: "revolute", axis: [0, 0, 1] },
    frame: { position: [1, 0, 0], orientation: [0, 0, 0, 1] },
    properties: link,
  },
]);
arm.positions.set([0.1, -0.1]);
const ik = arm.inverseKinematics("forearm", [1, 0, 0], [1, 0.7, 0]);
const holding = arm.inverseDynamics([0, 0]);
arm.efforts.set(holding);
for (let i = 0; i < 240; i++) arm.step(1 / 240);
console.log({ ik, holdingTorques: [...holding], endAngles: [...arm.positions] });
