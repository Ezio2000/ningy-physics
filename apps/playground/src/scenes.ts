import {
  createWorld2D,
  createWorld3D,
  halfSpace2D,
  halfSpace3D,
  box2D,
  box3D,
  circle,
  sphere,
  TriangleMesh,
  ParticleSystem3D,
  Fluid3D,
  connectParticles,
  type PhysicsWorld2D,
  type PhysicsWorld3D,
  type BodyId,
} from "@ningy/physics";
export interface Scene {
  world: PhysicsWorld2D | PhysicsWorld3D;
  target: BodyId;
  title: string;
  detail: string;
  particles?: ParticleSystem3D;
}
export function makeScene(id: string): Scene {
  if (id === "stack" || id === "chain") {
    const world = createWorld2D({
      timeStep: 1 / 120,
      substeps: 2,
      collision: { broadPhaseStrategy: "dynamic-aabb-tree" },
    });
    world.createBody({ type: "static", shape: halfSpace2D([0, 1]) });
    if (id === "chain") {
      let parent = world.createBody({ type: "static", position: [-2.5, 5] });
      for (let i = 0; i < 8; i++) {
        const b = world.createBody({
          position: [-2.5 + 0.58 * (i + 1), 5],
          shape: circle(0.17),
          mass: 0.5,
        });
        world.createDistanceJoint({ bodyA: parent, bodyB: b, length: 0.58 });
        parent = b;
      }
      return {
        world,
        target: parent,
        title: "悬挂关节链",
        detail: "八个圆盘由定长关节连接。给末端施加冲量，观察运动如何传回固定端。",
      };
    }
    let target = world.createBody({ position: [-3.2, 1.2], shape: circle(0.4), velocity: [3, 0] });
    for (let j = 0; j < 4; j++)
      for (let i = 0; i < 4 - j; i++) {
        target = world.createBody({
          position: [-0.8 + i * 0.95 + j * 0.48, 0.36 + j * 0.74],
          shape: box2D([0.4, 0.36]),
          collider: { friction: 0.7 },
        });
      }
    return {
      world,
      target,
      title: "刚体堆叠",
      detail: "圆盘撞入四层箱堆。打开接触法线和速度，可以跟踪碰撞后的运动。",
    };
  }
  const world = createWorld3D({
    timeStep: 1 / 120,
    substeps: 2,
    collision: { broadPhaseStrategy: "dynamic-aabb-tree" },
  });
  world.createBody({ type: "static", shape: halfSpace3D([0, 1, 0]) });
  if (id === "terrain") {
    const mesh = new TriangleMesh(
      [
        [-2, 2.2, -1],
        [-2, 2.2, 1],
        [2, 0.35, -1],
        [2, 0.35, 1],
      ],
      [0, 1, 2, 1, 3, 2],
    );
    world.createBody({ type: "static", shape: mesh });
    let target = world.createBody({ position: [-1.5, 3.8, 0], shape: box3D([0.35, 0.35, 0.35]) });
    for (let i = 0; i < 5; i++)
      target = world.createBody({
        position: [-1.7 + 0.4 * i, 2.8 + 0.35 * i, -0.2],
        shape: sphere(0.22),
        collider: { restitution: 0.3 },
      });
    return {
      world,
      target,
      title: "三角网格斜坡",
      detail: "球体和盒体沿两个三角面下落。空间索引叠层同时显示刚体与网格的包围层级。",
    };
  }
  const particles = new ParticleSystem3D({ radius: 0.08, mass: 1 }),
    target = world.createBody({ mass: 3, position: [0.6, 2, 0], shape: sphere(0.45) });
  for (const x of [-1.6, 1.6])
    world.createBody({ type: "static", shape: box3D([0.1, 0.9, 1]), position: [x, 0.9, 0] });
  for (const z of [-1, 1])
    world.createBody({ type: "static", shape: box3D([1.6, 0.9, 0.1]), position: [0, 0.9, z] });
  for (let i = 0; i < 100; i++)
    particles.create({
      position: [
        -1.15 + (i % 5) * 0.18,
        0.22 + Math.floor(i / 20) * 0.18,
        -0.4 + (Math.floor(i / 5) % 4) * 0.18,
      ],
    });
  new Fluid3D(particles, { method: "pbf", restDensity: 350, smoothingRadius: 0.36 });
  connectParticles(world, particles);
  return {
    world,
    particles,
    target,
    title: "粒子流体边界",
    detail: "100 个 PBF 粒子与容器和球体双向交换冲量。给球施加冲量可改变流体表面运动。",
  };
}
