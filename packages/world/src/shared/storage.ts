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
export const storageParameters = {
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
};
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
