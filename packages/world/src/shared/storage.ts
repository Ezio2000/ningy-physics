import { withNumericGuides } from "@ningy/physics-config";
import { Configuration, enumParameter, numberParameter, type Values } from "@ningy/physics-config";
import { BufferBudget, type RealColumnOptions } from "@ningy/physics-memory";
const capacity = (v: number, description: string) =>
  numberParameter(
    v,
    1,
    0x7fffffff,
    { description, unit: "rows", updatePolicy: "restart" },
    "integer",
  );
export const storageParameters = withNumericGuides(
  {
    initialEntityCapacity: capacity(16, "Initial ECS membership capacity"),
    initialBodyCapacity: capacity(16, "Initial rigid-body capacity"),
    initialColliderCapacity: capacity(16, "Initial collision proxy capacity"),
    initialContactCapacity: capacity(16, "Initial persistent contact capacity"),
    initialConstraintCapacity: capacity(16, "Initial distance and scalar row capacity"),
    chunkSize: capacity(16, "Dense buffer growth granularity"),
    bufferGrowthFactor: numberParameter(2, 1.01, 16, {
      description: "Dense buffer growth factor",
      updatePolicy: "restart",
    }),
    memoryBudget: numberParameter(
      Number.MAX_SAFE_INTEGER,
      1,
      Number.MAX_SAFE_INTEGER,
      {
        description: "Budget for managed rigid simulation SoA buffers",
        unit: "bytes",
        updatePolicy: "restart",
      },
      "integer",
    ),
    storagePrecision: enumParameter(["float64", "mixed", "float32"] as const, "float64", {
      description: "Rigid-state floating-point field storage",
      updatePolicy: "restart",
    }),
  },
  {
    initialEntityCapacity: [[16, 1024], [1, 16384], 1],
    initialBodyCapacity: [[16, 1024], [1, 16384], 1],
    initialColliderCapacity: [[16, 1024], [1, 16384], 1],
    initialContactCapacity: [[16, 2048], [1, 32768], 1],
    initialConstraintCapacity: [[16, 1024], [1, 16384], 1],
    chunkSize: [[16, 256], [1, 1024], 1],
    bufferGrowthFactor: [[1.5, 2], [1.1, 4], 0.1],
    memoryBudget: [[16777216, 268435456], [1048576, 1073741824], 1048576],
  },
);
export type WorldStorageSettings = Values<typeof storageParameters>;
export class WorldStorage {
  readonly budget: BufferBudget;
  readonly settings: WorldStorageSettings;
  constructor(input: WorldStorageSettings) {
    const layer = new Configuration(storageParameters, "world");
    layer.replace(
      Object.fromEntries(
        Object.keys(storageParameters).map((k) => [k, input[k as keyof WorldStorageSettings]]),
      ),
    );
    this.settings = layer.resolve();
    this.budget = new BufferBudget(this.settings.memoryBudget);
  }
  columns(capacity: number): RealColumnOptions {
    return {
      capacity,
      budget: this.budget,
      growthFactor: this.settings.bufferGrowthFactor,
      chunkSize: this.settings.chunkSize,
      precision: this.settings.storagePrecision,
    };
  }
}
