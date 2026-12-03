import { startDrop, type MiniCanvas } from "../getting-started/mini-frame.js";
declare const tt: { createCanvas(): MiniCanvas };
startDrop(tt.createCanvas(), requestAnimationFrame);
