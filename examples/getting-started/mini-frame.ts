import { createWorld2D, circle, halfSpace2D } from "@ningy/physics/d2";
interface MiniContext {
  fillStyle: string;
  fillRect(x: number, y: number, w: number, h: number): void;
  beginPath(): void;
  arc(x: number, y: number, r: number, start: number, end: number): void;
  fill(): void;
}
export interface MiniCanvas {
  readonly width: number;
  readonly height: number;
  getContext(name: "2d"): MiniContext;
}
/** Shared physics example. The host supplies its screen canvas and animation clock. */
export function startDrop(
  canvas: MiniCanvas,
  schedule: (callback: (milliseconds: number) => void) => unknown,
): void {
  const world = createWorld2D({ timeStep: 1 / 120 });
  world.createBody({ type: "static", shape: halfSpace2D([0, 1]) });
  const ball = world.createBody({ position: [0, 3], shape: circle(0.3) });
  const ctx = canvas.getContext("2d");
  let previous: number | undefined;
  function frame(now: number) {
    if (previous !== undefined) world.advance((now - previous) / 1000);
    previous = now;
    const width = canvas.width,
      height = canvas.height,
      scale = Math.min(width, height) / 6,
      ground = height * 0.85;
    ctx.fillStyle = "#142f32";
    ctx.fillRect(0, 0, width, height);
    ctx.fillStyle = "#8ccec3";
    ctx.fillRect(0, ground, width, 2);
    const y = world.getBody(ball).position[1];
    ctx.beginPath();
    ctx.arc(width / 2, ground - y * scale, 0.3 * scale, 0, 2 * Math.PI);
    ctx.fill();
    schedule(frame);
  }
  schedule(frame);
}
