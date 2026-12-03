import { ParticleEmitter, ParticleSystem3D } from "@ningy/physics/particles";
const group = new ParticleSystem3D({ gravity: [0, -1, 0] });
const emitter = new ParticleEmitter(group, { rate: 12, lifetime: 1, spread: 0.25 }, 42);
for (let i = 0; i < 120; i++) group.step(1 / 120);
console.log({ emitted: emitter.emitted, alive: group.size });
