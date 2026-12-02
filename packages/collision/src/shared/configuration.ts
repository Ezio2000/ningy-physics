import {
  enumParameter,
  numberParameter,
  booleanParameter,
  type Values,
} from "@ningy/physics-config";
import { broadPhaseKinds } from "../broadphase/registry.js";
const metric = (
  v: number,
  lo: number,
  hi: number,
  description: string,
  policy: "next-step" | "rebuild" = "next-step",
) => numberParameter(v, lo, hi, { description, unit: "m", updatePolicy: policy });
export const collisionParameters = {
  broadPhaseStrategy: enumParameter(
    ["world-default", ...broadPhaseKinds] as const,
    "world-default",
    { description: "Broad phase strategy", updatePolicy: "rebuild" },
  ),
  fatAabbMargin: metric(0.05, 0, 1e6, "Dynamic tree fat leaf margin", "rebuild"),
  aabbExtension: metric(0, 0, 1e5, "Extra broad phase extent"),
  spatialHashCellSize: metric(1, 1e-8, 1e8, "Spatial hash cell length", "rebuild"),
  gridCellSize: metric(1, 1e-8, 1e8, "Uniform grid cell length", "rebuild"),
  bvhLeafCapacity: numberParameter(
    4,
    1,
    4096,
    { description: "BVH primitives per leaf", updatePolicy: "rebuild" },
    "integer",
  ),
  bvhRebuildThreshold: numberParameter(2, 1, 100, {
    description: "Refitted BVH internal area cost relative to its build cost",
    updatePolicy: "rebuild",
  }),
  collisionMargin: metric(0, 0, 1e3, "Additional contact generation skin"),
  contactOffset: metric(0, 0, 1e3, "Accept contacts within this separation"),
  restOffset: numberParameter(0, -1e3, 1e3, {
    description: "Target separation of contacting surfaces",
    unit: "m",
  }),
  contactBreakingThreshold: metric(
    0.002,
    0,
    1e3,
    "Discard a temporal manifold beyond this separation",
  ),
  contactPersistence: booleanParameter(true, {
    description: "Carry manifold impulses between steps",
  }),
  maximumManifoldPoints: numberParameter(
    4,
    1,
    4,
    { description: "Maximum patch points per pair of subshapes" },
    "integer",
  ),
  satTolerance: metric(0, 0, 1, "Box separating-axis contact tolerance"),
  degenerateGeometryTolerance: numberParameter(1e-12, 1e-16, 0.01, {
    description: "Minimum sine between independent SAT edge axes",
  }),
  gjkIterations: numberParameter(
    96,
    1,
    4096,
    { description: "GJK iteration limit", updatePolicy: "rebuild" },
    "integer",
  ),
  gjkTolerance: metric(1e-8, 1e-14, 1, "GJK separation tolerance", "rebuild"),
  epaIterations: numberParameter(
    192,
    1,
    4096,
    { description: "EPA expansion limit", updatePolicy: "rebuild" },
    "integer",
  ),
  epaTolerance: metric(1e-6, 1e-14, 1, "EPA support-plane tolerance", "rebuild"),
};
export type CollisionSettings = Values<typeof collisionParameters>;
