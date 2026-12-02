# @ningy/physics-geometry

Immutable analytic shapes and independently usable planar and spatial geometry kernels. `convexHull2D` returns a counterclockwise boundary. `convexHull3D` returns a compact outward-wound triangle surface. `decomposePolygon2D` triangulates a simple concave boundary. Capsules, cones, cylinders, triangles and hulls expose local support points and signed distances. `closestOnTriangle` reports the witness point, its barycentric coordinates and the closest Voronoi region.

Triangle meshes use a refittable static BVH implementation. Height fields restrict candidate triangles by grid cell and ray traversal. Nested compound shapes flatten local transformations and filter masks into stable leaf ids. Closed concave surfaces can be partitioned into convex pieces by their face planes and classified by winding number. This preprocessing accepts an explicit cell budget.
