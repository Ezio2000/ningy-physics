import { ParticleSystem3D, SoftMesh } from "@ningy/physics";
const particles = new ParticleSystem3D();
const rope = SoftMesh.rope(particles, {
  start: [0, 1, 0],
  end: [1, 1, 0],
  segments: 16,
  iterations: 20,
});
for (let i = 0; i < 240; i++) particles.step(1 / 240);
console.log({
  pinned: particles.state(rope.vertices[0]).position,
  tip: particles.state(rope.vertices.at(-1)).position,
});
