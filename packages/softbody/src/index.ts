export * from "./mesh/soft-mesh.js";
export { TetrahedralBody, type TetrahedralOptions } from "./volumetric/body.js";
export { elasticTetrahedron, type Tet, type TetPoints } from "./fem/tetrahedron.js";
export * from "./material/deformable.js";
export * from "./collision/surface-contacts.js";
export * from "./material/shell.js";
export { dihedral } from "./constraint/dihedral.js";

export * from "./d2/soft-mesh.js";

export { couplePlanarEdges } from "./d2/edge-contact.js";
