import { startDrop, type MiniCanvas } from "../getting-started/mini-frame.js";
declare const wx: { createCanvas(): MiniCanvas };
startDrop(wx.createCanvas(), requestAnimationFrame);
