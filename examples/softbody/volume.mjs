import { ParticleSystem3D, TetrahedralBody } from "@ningy/physics";
const particles = new ParticleSystem3D({ gravity: [0, -4, 0], damping: 0.8 });
const gel = TetrahedralBody.create(particles, {
  vertices: [
    [0, 0, 0],
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ],
  cells: [[0, 1, 2, 3]],
  pinned: [2],
  settings: { method: "fem", youngModulus: 4000 },
});
for (let i = 0; i < 480; i++) particles.step(1 / 480);
console.log({ volume: gel.volume(), elasticEnergy: gel.elasticEnergy(), surface: gel.surface });
