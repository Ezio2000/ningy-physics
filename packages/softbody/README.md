# @ningy/physics-softbody

Rope and cloth topology with pinned vertices and compliant stretch, shear and bending constraints.

TetrahedralBody simulates volumetric finite elements, XPBD and PBD strain constraints, springs or shape-matching clusters. Runtime materials include Young modulus, Poisson ratio, compliance, pressure, drag, plastic creep, fracture and self contact. A continuous boundary can exchange impulses with another particle group at triangle interiors.

SoftMesh.fromTriangles creates a membrane from an oriented surface. Internal edge hinges constrain the signed dihedral angle. Stretch, shear, bend compliance, pressure, drag, yield, tear and self contact are independently tunable. Names resolve within one particle group and round-trip in stage archives.
