import {
  createWorld2D,
  createWorld3D,
  decodeConvex2D,
  decodeConvex3D,
  decodeGeometryAssets,
  halfSpace2D,
  halfSpace3D,
  saveWorld,
  openWorld,
  stateHash,
  sampleWorld,
} from "@ningy/physics";
function requireArray(value, name) {
  if (!Array.isArray(value)) throw new TypeError("Expected " + name + " array");
  return value;
}
function record(value, name) {
  if (!value || typeof value !== "object" || Array.isArray(value))
    throw new TypeError("Expected " + name + " object");
  return value;
}
function count(value, name) {
  if (!Number.isSafeInteger(value) || value < 0) throw new RangeError("Invalid " + name);
  return value;
}
function bodyKey(map, name) {
  if (typeof name !== "string" || !map.has(name)) throw new RangeError("Unknown body " + name);
  return map.get(name);
}
function shape(value, dimension) {
  const s = record(value, "shape");
  if (s.kind === "half-space")
    return dimension === 2 ? halfSpace2D(s.normal) : halfSpace3D(s.normal);
  if (dimension === 3 && ["mesh", "heightfield", "compound"].includes(s.kind)) {
    if (s.kind === "compound") {
      if (!s.assets) throw new TypeError("A compound shape requires a geometry asset table");
      return decodeGeometryAssets(s.assets).at(-1);
    }
    return decodeGeometryAssets([s])[0];
  }
  return dimension === 2 ? decodeConvex2D(s) : decodeConvex3D(s);
}
function actions(source, names, dim) {
  return requireArray(source, "actions")
    .map((raw) => {
      const a = record(raw, "action");
      count(a.tick, "action tick");
      if (a.kind === "configure") {
        record(a.value, "configuration");
        return a;
      }
      if (!["impulse", "force", "velocity", "position"].includes(a.kind))
        throw new RangeError("Unknown action " + a.kind);
      bodyKey(names, a.body);
      if (!Array.isArray(a.value) || a.value.length !== dim || !a.value.every(Number.isFinite))
        throw new RangeError("Invalid action vector");
      return a;
    })
    .sort((a, b) => a.tick - b.tick);
}
export function loadScene(input) {
  const s = record(input, "scene");
  if (s.dimension !== 2 && s.dimension !== 3)
    throw new RangeError("Scene dimension must be 2 or 3");
  const world = s.dimension === 2 ? createWorld2D(s.world) : createWorld3D(s.world),
    names = new Map();
  for (const b of requireArray(s.bodies, "bodies")) {
    const { name, shape: geometry, ...options } = record(b, "body");
    if (!name || typeof name !== "string" || names.has(name))
      throw new RangeError("Duplicate or invalid body name");
    names.set(
      name,
      world.createBody({
        ...options,
        ...(geometry ? { shape: shape(geometry, s.dimension) } : {}),
      }),
    );
  }
  for (const j of requireArray(s.joints ?? [], "joints")) {
    const opts = { ...j, bodyA: bodyKey(names, j.bodyA), bodyB: bodyKey(names, j.bodyB) };
    if (j.kind === "distance") world.createDistanceJoint(opts);
    else world.createJoint(opts);
  }
  return { world, names, actions: actions(s.actions ?? [], names, s.dimension) };
}
export function saveSandbox(s) {
  return JSON.stringify({
    format: "ningy-sandbox",
    version: 1,
    world: saveWorld(s.world, "json"),
    names: [...s.names].map(([name, id]) => [name, id.index, id.generation]),
    actions: s.actions,
  });
}
export function resumeSandbox(raw) {
  const s = record(raw, "archive");
  if (s.format !== "ningy-sandbox" || s.version !== 1 || typeof s.world !== "string")
    throw new RangeError("Invalid sandbox archive");
  const world = openWorld(s.world),
    names = new Map();
  for (const [name, index, generation] of requireArray(s.names, "names")) {
    if (typeof name !== "string" || !name || names.has(name))
      throw new RangeError("Invalid archived body name");
    names.set(name, world.resolveBody(index, generation));
  }
  return {
    world,
    names,
    actions: actions(s.actions, names, world.effectiveSettings.gravity.length),
  };
}
export function simulate(s, steps, every, emit) {
  count(steps, "steps");
  if (count(every, "sample interval") === 0)
    throw new RangeError("Sample interval must be positive");
  const { world, names } = s;
  let cursor = s.actions.findIndex((a) => a.tick >= world.stepCount);
  if (cursor < 0) cursor = s.actions.length;
  const sample = () => {
    const m = sampleWorld(world);
    emit({
      tick: world.stepCount,
      time: world.time,
      contacts: m.contacts,
      kineticEnergy: m.kineticEnergy,
      potentialEnergy: m.potentialEnergy,
      linearMomentum: m.linearMomentum,
      penetration: m.maxPenetration,
      solverResidual: m.solver.residual,
      bodies: Object.fromEntries([...names].map(([name, id]) => [name, world.getBody(id)])),
      hash: stateHash(world.snapshot()),
    });
  };
  for (let i = 0; i < steps; i++) {
    while (cursor < s.actions.length && s.actions[cursor].tick === world.stepCount) {
      const a = s.actions[cursor++];
      if (a.kind === "configure") world.configure(a.value);
      else {
        const b = bodyKey(names, a.body);
        if (a.kind === "impulse") world.applyImpulse(b, a.value);
        else if (a.kind === "force") world.applyForce(b, a.value);
        else if (a.kind === "position") world.setPosition(b, a.value);
        else world.setLinearVelocity(b, a.value);
      }
    }
    world.step();
    if (world.stepCount % every === 0 || i === steps - 1) sample();
  }
  if (!steps) sample();
}
