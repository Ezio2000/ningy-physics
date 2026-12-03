import { createWorld3D, halfSpace3D, box3D, CapsuleCharacter } from "@ningy/physics";
const w = createWorld3D({ timeStep: 1 / 120 });
w.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
w.createBody({ type: "static", shape: box3D([1, 0.1, 2]), position: [2, 0.1, 0] });
const walker = CapsuleCharacter.create(w, "walker", { position: [0, 0.9, 0] });
walker.setDesiredVelocity([2, 0, 0]);
for (let i = 0; i < 150; i++) w.step();
console.log({ position: walker.position, ground: walker.ground });
