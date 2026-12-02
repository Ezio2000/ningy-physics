export type { Entity } from "@ningy/physics-core";
export type {
  ComponentStorage,
  ComponentType,
  AnyComponentType,
  InitOf,
} from "./component/component-type.js";
export {
  SoaComponentStorage,
  defineSoaComponent,
  type SoaInit,
} from "./storage/sparse-set/soa-component-storage.js";
export {
  ObjectComponentStorage,
  defineObjectComponent,
} from "./storage/sparse-set/object-component-storage.js";
export { TagStorage, defineTag } from "./storage/sparse-set/tag-storage.js";
export { EntityRows } from "./storage/sparse-set/entity-rows.js";
export { Query, type QueryDescriptor, type QueryStorages } from "./query/query.js";
export { CommandBuffer, type CommandTarget } from "./command/command-buffer.js";
export { Resources, defineResource, type ResourceKey } from "./resource/resources.js";
export { EventQueue, defineEvent, type EventType } from "./event/event-queue.js";
export type { System, SystemContext } from "./system/system.js";
export { SystemScheduler, SystemGroup } from "./system/system-scheduler.js";
export { DependencyGraph } from "./system/dependency-graph.js";
export { World, type WorldOptions, type InitArgs } from "./world/world.js";
