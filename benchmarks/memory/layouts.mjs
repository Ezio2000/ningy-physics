import { NumericStorage } from "@ningy/physics-memory";
import { measure } from "../../tools/benchmark/sample.mjs";
export function benchmarkLayout(layout, precision = "f64", count = 100000) {
  const store = new NumericStorage(
    { x: precision, v: precision },
    { layout, capacity: count, blockSize: 8 },
  );
  const { x, v } = store.fields;
  for (let i = 0; i < count; i++) {
    store.append();
    v.write(i, 1);
  }
  return measure(
    "memory.field-scan",
    { layout, precision, count, reservedBytes: store.buffer.byteLength },
    () => {
      for (let i = 0; i < count; i++) x.write(i, x.read(i) + v.read(i) / 60);
    },
  );
}
