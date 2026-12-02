import { createWorld3D, box3D, halfSpace3D, RaycastVehicle, fourWheelLayout } from "@ningy/physics";
const world = createWorld3D({ timeStep: 1 / 120 });
world.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
const chassis = world.createBody({
  mass: 1000,
  shape: box3D([0.8, 0.2, 1.4]),
  position: [0, 0.8, 0],
});
const car = RaycastVehicle.create(world, "car", { chassis, wheels: fourWheelLayout() });
for (let i = 0; i < 240; i++) world.step();
car.setInput({ throttle: 1 });
for (let i = 0; i < 360; i++) world.step();
console.log({
  velocity: world.getBody(chassis).velocity,
  gear: car.drivetrain.gear,
  rpm: car.drivetrain.rpm,
  frontWheel: car.wheelState(0),
});
