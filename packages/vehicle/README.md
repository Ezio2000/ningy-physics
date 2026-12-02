# @ningy/physics-vehicle

Attach `RaycastVehicle.create(world, name, { chassis, wheels })` to a dynamic chassis. Local +Y points up and +Z points forward. Wheel mounts specify axles, steering, drive and service or parking brake behavior. Choose a center ray or a finite-width cylinder sweep per wheel.

Suspension springs and dampers use strut compression and relative contact velocity. An axle anti-roll spring redistributes load. Tire impulses are limited by a longitudinal/lateral friction ellipse and react equally on movable ground. A torque curve, engine inertia, clutch, forward/neutral/reverse gearbox, final drive and differential advance wheel speeds. Traction control responds to driven-wheel slip. Controls, gear and wheel state are accessible during simulation and survive a world archive.

Run `node examples/vehicle/drive.mjs` after a workspace build.
