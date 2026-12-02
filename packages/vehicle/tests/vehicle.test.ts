import { expect, it } from "vitest";
import {
  fourWheelLayout,
  Powertrain,
  RaycastVehicle,
  vehicleParameters,
} from "@ningy/physics-vehicle";
import { createWorld3D } from "@ningy/physics-world";
import { halfSpace3D, box3D } from "@ningy/physics-geometry";
import { Configuration } from "@ningy/physics-config";
import { Vector3 } from "@ningy/physics-math";
function car(contact: "ray" | "wheel") {
  const w = createWorld3D({ timeStep: 1 / 120, sleepingEnabled: false });
  w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  const id = w.createBody({ mass: 1000, shape: box3D([0.8, 0.2, 1.4]), position: [0, 0.8, 0] });
  return {
    w,
    id,
    v: RaycastVehicle.create(w, "car", {
      chassis: id,
      wheels: fourWheelLayout().map((d) => ({ ...d, contact })),
    }),
  };
}
it("balances the analytic spring load, accelerates straight, turns and brakes with either wheel backend", () => {
  for (const kind of ["ray", "wheel"] as const) {
    const { w, id, v } = car(kind);
    for (let i = 0; i < 360; i++) w.step();
    expect(w.getBody(id).position[1]).toBeCloseTo(0.4 + 0.32 - (1000 * 9.81) / (4 * 32000), 8);
    for (let i = 0; i < 4; i++)
      expect(v.wheelState(i).normalForce).toBeCloseTo((1000 * 9.81) / 4, 5);
    v.setInput({ throttle: 1 });
    for (let i = 0; i < 360; i++) w.step();
    expect(w.getBody(id).velocity[2]).toBeGreaterThan(8);
    expect(Math.abs(w.getBody(id).position[0])).toBeLessThan(1e-8);
    v.setInput({ steer: 0.3, throttle: 0.4 });
    for (let i = 0; i < 120; i++) w.step();
    expect(w.getBody(id).position[0]).toBeGreaterThan(2);
    expect(v.wheelState(1).steer).toBeGreaterThan(v.wheelState(0).steer);
    for (let i = 0; i < 4; i++) {
      const s = v.wheelState(i);
      expect(Math.hypot(s.longitudinalForce / 1.15, s.lateralForce / 1.2)).toBeLessThanOrEqual(
        s.normalForce + 1e-6,
      );
    }
    v.setInput({ throttle: 0, brake: 1, steer: 0 });
    for (let i = 0; i < 300; i++) w.step();
    expect(Vector3.length(w.getBody(id).velocity)).toBeLessThan(0.01);
  }
});
it("exchanges opposite suspension impulses with a free platform and tears down on chassis removal", () => {
  const w = createWorld3D({ timeStep: 1 / 240, gravity: [0, 0, 0] }),
    platform = w.createBody({ shape: box3D([4, 0.15, 5]), mass: 2500 }),
    chassis = w.createBody({ shape: box3D([0.7, 0.1, 1.2]), mass: 1000, position: [0, 0.75, 0] });
  RaycastVehicle.create(w, "vehicle", { chassis, wheels: fourWheelLayout() });
  w.step();
  const a = w.getBody(chassis).velocity,
    b = w.getBody(platform).velocity;
  expect(a[1]).toBeGreaterThan(0);
  expect(Vector3.length(Vector3.add(Vector3.scale(a, 1000), Vector3.scale(b, 2500)))).toBeLessThan(
    1e-9,
  );
  w.destroyBody(chassis);
  expect(w.getExtension("vehicle")).toBeUndefined();
});
it("lets a finite-width wheel find a narrow support outside a center ray", () => {
  const w = createWorld3D({ gravity: [0, 0, 0] });
  w.createBody({ type: "static", shape: box3D([0.025, 0.1, 1]), position: [0.08, 0, 0] });
  const id = w.createBody({ shape: box3D([0.1, 0.1, 0.1]), position: [0, 0.8, 0], mass: 30 }),
    v = RaycastVehicle.create(w, "wheel", {
      chassis: id,
      wheels: [
        { axle: 0, anchor: [0, 0, 0], contact: "wheel", width: 0.25 },
        { axle: 1, anchor: [0, 0, 0], contact: "ray" },
      ],
    });
  w.step();
  expect(v.wheelState(0).contact).toBeDefined();
  expect(v.wheelState(1).contact).toBeUndefined();
});
it("respects neutral, reverse, gearbox ratios, shift delay and zero engine output", () => {
  const settings = new Configuration(vehicleParameters).resolve(),
    d = new Powertrain({ forward: [3, 2], reverse: 2.7, finalDrive: 4 });
  expect(d.torqueFactor(d.redlineRpm * 0.55)).toBe(1);
  d.setGear(0);
  for (let i = 0; i < 40; i++) expect(d.step(1 / 120, 1, 0, settings)).toBe(0);
  d.setGear(-1);
  let torque = 0;
  for (let i = 0; i < 60; i++) torque = d.step(1 / 120, 1, 0, settings);
  expect(torque).toBeLessThan(0);
  const zero = new Powertrain();
  expect(zero.step(1 / 60, 1, 0, { ...settings, peakTorque: 0 })).toBe(0);
  const auto = new Powertrain();
  auto.restore({ gear: 1, omega: (auto.redlineRpm * 0.95 * 2 * Math.PI) / 60, shiftTime: 0 });
  auto.step(1 / 120, 0.5, 50, settings);
  expect(auto.gear).toBe(2);
});
