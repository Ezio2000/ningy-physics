# @ningy/physics-articulation

Build reduced-coordinate rigid trees in parent-before-child order. Each link supplies its mass, center of mass, tensor about the center, joint and rest frame. Revolute and prismatic joints use one coordinate. Spherical joints store xyzw quaternions. Floating roots store xyz translation and an xyzw quaternion, with angular then linear velocity in the body frame.

`forwardDynamics` maps efforts and external wrenches to generalized accelerations. `inverseDynamics` returns the efforts for a prescribed acceleration. `forwardKinematics`, `pointJacobian` and `inverseKinematics` support link poses and world-point targets. `applyPointImpulse` impulses the entire tree through its effective mass. `createRagdoll` builds an eleven-link floating assembly with 28 degrees of freedom. A named `connectArticulation` connection in the main package joins the rigid world clock and its state archives.

See the executable arm example in `examples/articulation/chain.mjs`.

Links can define a convex collider in a local frame. The eleven-link ragdoll supplies a capsule for every link. A world connection resolves link contacts against static, kinematic and dynamic rigid surfaces, with Coulomb friction and restitution. The solver uses a point Jacobian and the inverse generalized mass, so a foot impulse changes the motion of the whole tree. Numeric scratch is rebuilt from the archived model on restore.
