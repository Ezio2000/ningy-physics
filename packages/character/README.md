# @ningy/physics-character

`CapsuleCharacter.create(world, name, options)` registers an upright capsule on the fixed substep clock. The kinematic controller sweeps and slides, recovers overlaps, checks head clearance above steps, respects a slope limit, carries moving-platform velocity through takeoff and pushes dynamic objects. Dynamic mode uses a simulated body, bounded linear impulses and an upright angular controller.

Set a world-space desired velocity with `setDesiredVelocity`, request a supported jump with `jump(speed)`, and inspect `ground` for the support body, surface point and normal. Runtime settings such as step height and traction acceleration are available through `configuration`. Destroying the capsule disconnects the controller. Named world archives preserve its motion, input and platform reference.
