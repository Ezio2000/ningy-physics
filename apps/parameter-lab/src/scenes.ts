import {
  createWorld2D,
  circle,
  halfSpace2D,
  TimingWindow,
  type BodyId,
  type WorldPreset,
} from "@ningy/physics";
export type Scene = "stack" | "chain" | "crossing";
export function makeScene(name: Scene, preset: WorldPreset) {
  const world = createWorld2D(),
    objects: { id: BodyId; radius: number }[] = [],
    links: [BodyId, BodyId][] = [];
  world.applyPreset(preset);
  function disk(x: number, y: number, r: number, vx = 0) {
    const id = world.createBody({
      shape: circle(r),
      position: [x, y],
      velocity: [vx, 0],
      collider: { restitution: name === "crossing" ? 1 : 0.2 },
    });
    objects.push({ id, radius: r });
    return id;
  }
  if (name === "crossing") {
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
  return { world, objects, links, timings: new TimingWindow(), preset };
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
