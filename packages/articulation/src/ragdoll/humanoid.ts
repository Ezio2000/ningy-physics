import { capsule3D } from "@ningy/physics-geometry";
import { positive } from "@ningy/physics-core";
import { MassProperties3D } from "@ningy/physics-dynamics";
import { Vector3 } from "@ningy/physics-math";
import { Articulation } from "../articulation/articulation.js";
import { type ArticulationLink, type ReducedJoint } from "../link/link.js";

/** Floating-root eleven-link humanoid with ball joints, elbow and knee hinges. Dimensions scale with stature. */
export function createRagdoll(height = 1.75, mass = 72): Articulation {
  positive(height, "height");
  positive(mass, "mass");
  const links: ArticulationLink[] = [],
    ball: ReducedJoint = { kind: "spherical" },
    elbow: ReducedJoint = { kind: "revolute", axis: [1, 0, 0], limits: [-2.5, 0.05] },
    knee: ReducedJoint = { kind: "revolute", axis: [1, 0, 0], limits: [-0.05, 2.6] };
  function add(
    name: string,
    parent: number,
    joint: ReducedJoint,
    offset: Vector3,
    axisLength: number,
    width: number,
    fraction: number,
    up = 1,
  ): number {
    const half = (axisLength * height) / 2,
      rad = width * height,
      p = MassProperties3D.capsule(rad, Math.max(0, half - rad), fraction * mass);
    return (
      links.push({
        name,
        parent,
        joint,
        frame: { position: Vector3.scale(offset, height), orientation: [0, 0, 0, 1] },
        properties: { ...p, center: [0, up * half, 0] },
        collider: {
          shape: capsule3D(rad, Math.max(0, half - rad)),
          frame: { position: [0, up * half, 0], orientation: [0, 0, 0, 1] },
        },
      }) - 1
    );
  }
  const pelvis = add("pelvis", -1, { kind: "free" }, [0, 0, 0], 0.12, 0.075, 0.16),
    torso = add("torso", pelvis, ball, [0, 0.12, 0], 0.27, 0.085, 0.32);
  add("head", torso, ball, [0, 0.27, 0], 0.14, 0.065, 0.08);
  for (const [side, sign] of [
    ["left", -1],
    ["right", 1],
  ] as const) {
    const upper = add(
      side + "-upper-arm",
      torso,
      ball,
      [sign * 0.12, 0.24, 0],
      0.18,
      0.031,
      0.032,
      -1,
    );
    add(side + "-forearm", upper, elbow, [0, -0.18, 0], 0.17, 0.025, 0.028, -1);
    const thigh = add(side + "-thigh", pelvis, ball, [sign * 0.055, 0, 0], 0.235, 0.045, 0.1, -1);
    add(side + "-shin", thigh, knee, [0, -0.235, 0], 0.235, 0.035, 0.06, -1);
  }
  const rig = new Articulation(links);
  rig.positions[1] = height * 0.47;
  return rig;
}
