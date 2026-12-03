import { HandleTable } from "@ningy/physics-core";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkHandles(count = 10000) {
  const table = new HandleTable(),
    handles = new Array(count);
  return measure("core.recycle", { handles: count }, () => {
    for (let i = 0; i < count; i++) handles[i] = table.allocate();
    for (const id of handles) table.release(id);
  });
}
