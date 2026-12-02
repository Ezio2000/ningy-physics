import { expect, it } from "vitest";
import {
  RaycastVehicle,
  createWorld3D,
  box3D,
  halfSpace3D,
  fourWheelLayout,
  saveWorld,
  openWorld,
  PhysicsWorld3D,
} from "@ningy/physics";
it("restores the chassis, wheel rotation, suspension, gearbox and pending controls bit for bit", () => {
  const w = createWorld3D({ timeStep: 1 / 120 }),
    id = w.createBody({ mass: 1000, shape: box3D([0.8, 0.2, 1.4]), position: [0, 0.7, 0] });
  w.createBody({ shape: halfSpace3D([0, 1, 0]), type: "static" });
  const v = RaycastVehicle.create(w, "car", { chassis: id, wheels: fourWheelLayout() });
  v.setInput({ throttle: 0.8, steer: 0.12 });
  for (let i = 0; i < 150; i++) w.step();
  const archive = saveWorld(w),
    other = openWorld(archive);
  if (!(other instanceof PhysicsWorld3D)) throw new Error("dimension");
  expect(saveWorld(other)).toEqual(archive);
  for (let i = 0; i < 100; i++) {
    w.step();
    other.step();
  }
  expect(saveWorld(other)).toEqual(saveWorld(w));
});
