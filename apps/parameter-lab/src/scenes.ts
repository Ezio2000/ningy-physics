import {
  ParticleSystem2D,
  PlanarEmitter,
  Fluid2D,
  SoftMesh2D,
  connectParticles2D,
  connectPlanarBoundary,
  connectedParticles2D,
  createWorld2D,
  circle,
  halfSpace2D,
  TimingWindow,
  type BodyId,
  type WorldPreset,
} from "@ningy/physics";
export type Scene = "stack" | "chain" | "crossing" | "fluid";
export function makeScene(name: Scene, preset: WorldPreset) {
  const world = createWorld2D(),
    objects: { id: BodyId; radius: number }[] = [],
    links: [BodyId, BodyId][] = [];
  world.applyPreset(preset);
  world.createBodyGroup("lab");
  const material = world.createMaterial({ restitution: name === "crossing" ? 1 : 0.2 });
  function disk(x: number, y: number, r: number, vx = 0) {
    const id = world.createBody({
      shape: circle(r),
      group: "lab",
      mass: 1,
      position: [x, y],
      velocity: [vx, 0],
      collider: { material },
    });
    objects.push({ id, radius: r });
    return id;
  }
  if (name === "fluid") {
    world.createBody({ type: "static", shape: halfSpace2D([0, 1]) });
    disk(0.9, 2.2, 0.32);
    const net = new ParticleSystem2D({ gravity: [0, -0.7], radius: 0.06 }),
      water = new ParticleSystem2D({ gravity: [0, -4], mass: 0.025, radius: 0.065 });
    SoftMesh2D.rope(net, {
      start: [-2.1, 1.25],
      end: [2.1, 1.25],
      segments: 18,
      fixedEnd: true,
      iterations: 18,
    });
    for (let i = 0; i < 60; i++)
      water.create({ position: [-0.85 + (i % 10) * 0.17, 1.8 + Math.floor(i / 10) * 0.17] });
    new Fluid2D(water, { method: "pbf", restDensity: 0.8, smoothingRadius: 0.33 });
    new PlanarEmitter(
      water,
      { origin: [0, 3.7], spread: 0.28, rate: 4, maximum: 120, lifetime: 4 },
      17,
    );
    connectParticles2D(world, net, { name: "net" });
    connectParticles2D(world, water, { name: "water" });
    connectPlanarBoundary(world, "boundary", "net", "water", { thickness: 0.04 });
  } else if (name === "crossing") {
    world.configure({ gravity: [0, 0] });
    disk(-3, 3, 0.16, 80);
    disk(3, 3, 0.16, -80);
    world.createBody({
      type: "static",
      position: [-3.8, 0],
      shape: halfSpace2D([1, 0]),
      collider: { restitution: 1 },
    });
    world.createBody({
      type: "static",
      position: [3.8, 0],
      shape: halfSpace2D([-1, 0]),
      collider: { restitution: 1 },
    });
  } else {
    world.createBody({ type: "static", shape: halfSpace2D([0, 1]) });
    if (name === "stack")
      for (let column = 0; column < 4; column++)
        for (let row = 0; row < 5 - column; row++)
          disk(-1.45 + column * 0.95, 1 + row * 0.85, 0.42);
    else {
      let parent = world.createBody({ type: "static", position: [-1.5, 5.6] });
      for (let i = 0; i < 9; i++) {
        const next = disk(-1.5 + (i + 1) * 0.42, 5.6, 0.16);
        world.createDistanceJoint({ bodyA: parent, bodyB: next });
        links.push([parent, next]);
        parent = next;
      }
    }
  }
  return { world, objects, links, timings: new TimingWindow(), preset, isFluid: name === "fluid" };
}
export type Simulation = ReturnType<typeof makeScene>;

export function draw(canvas: HTMLCanvasElement, sim: Simulation, color: string) {
  const ctx = canvas.getContext("2d")!,
    width = canvas.width,
    height = canvas.height,
    s = width / 8.5,
    originX = width / 2,
    originY = height - 20;
  ctx.fillStyle = "#132e32";
  ctx.fillRect(0, 0, width, height);
  ctx.strokeStyle = "#254347";
  ctx.lineWidth = 1;
  ctx.beginPath();
  for (let x = -4; x <= 4; x++) {
    ctx.moveTo(originX + x * s, 0);
    ctx.lineTo(originX + x * s, height);
  }
  for (let y = 0; y <= 6; y++) {
    ctx.moveTo(0, originY - y * s);
    ctx.lineTo(width, originY - y * s);
  }
  ctx.stroke();
  ctx.strokeStyle = "#88a49d";
  ctx.beginPath();
  ctx.moveTo(0, originY);
  ctx.lineTo(width, originY);
  ctx.stroke();
  if (sim.isFluid) {
    const water = connectedParticles2D(sim.world, "water"),
      p = water.data.fields,
      net = connectedParticles2D(sim.world, "net"),
      n = net.data.fields;
    ctx.fillStyle = "#75cce0";
    ctx.beginPath();
    for (let i = 0; i < water.size; i++) {
      const x = originX + p.x[i]! * s,
        y = originY - p.y[i]! * s,
        r = p.radius[i]! * s;
      ctx.moveTo(x + r, y);
      ctx.arc(x, y, r, 0, 2 * Math.PI);
    }
    ctx.fill();
    ctx.strokeStyle = "#f5bf78";
    ctx.beginPath();
    for (let i = 0; i < net.size; i++) {
      const x = originX + n.x[i]! * s,
        y = originY - n.y[i]! * s;
      if (i) ctx.lineTo(x, y);
      else ctx.moveTo(x, y);
    }
    ctx.stroke();
  }
  ctx.strokeStyle = "#c3d3c8";
  ctx.lineWidth = 2;
  ctx.beginPath();
  for (const [a, b] of sim.links) {
    const p = sim.world.getBody(a).position,
      q = sim.world.getBody(b).position;
    ctx.moveTo(originX + s * p[0], originY - s * p[1]);
    ctx.lineTo(originX + s * q[0], originY - s * q[1]);
  }
  ctx.stroke();
  for (const { id, radius } of sim.objects) {
    const { position, angle } = sim.world.getBody(id),
      x = originX + s * position[0],
      y = originY - s * position[1],
      r = s * radius;
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(x, y, r, 0, 2 * Math.PI);
    ctx.fill();
    ctx.strokeStyle = "#183c3b";
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x + Math.cos(angle) * r * 0.8, y - Math.sin(angle) * r * 0.8);
    ctx.stroke();
  }
}
