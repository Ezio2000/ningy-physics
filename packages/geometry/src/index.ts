export * from "./shared/shapes.js";
export * from "./shared/distance.js";
export * from "./shared/oriented-box.js";
export * from "./shared/convex.js";
export * from "./d2/polygon.js";
export * from "./d3/triangle.js";
export {
  convexHull3D,
  hullFaces,
  expandHull,
  type ConvexPolyhedron,
  type HullFace,
} from "./d3/hull.js";
export { indexedConvexPolyhedron } from "./d3/hull.js";
export * from "./shared/shape-codec.js";
