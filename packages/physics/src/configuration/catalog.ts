import { WorldConfiguration } from "@ningy/physics-world";
import {
  distanceJointParameters,
  jointParameters,
  linearAxisParameters,
  angularAxisParameters,
  linearDriveParameters,
  angularDriveParameters,
} from "@ningy/physics-constraints";
import {
  planarParticleParameters,
  particleParameters,
  emitterParameters,
  planarEmitterParameters,
} from "@ningy/physics-particles";
import {
  planarElasticParameters,
  deformableParameters,
  shellParameters,
} from "@ningy/physics-softbody";
import { fluidParameters, planarFluidParameters } from "@ningy/physics-fluid";
import { characterParameters } from "@ningy/physics-character";
import { vehicleParameters } from "@ningy/physics-vehicle";
/** Domain-owned descriptors for an editor or content pipeline. Each catalog belongs to its caller and accepts extra schemas. */
export function createParameterCatalog(dimension: 2 | 3 = 3) {
  const registry = new WorldConfiguration(
    dimension === 2 ? ([0, -9.81] as const) : ([0, -9.81, 0] as const),
  ).registry;
  registry.register("distance-joint", distanceJointParameters, ["joint", "constraint"]);
  registry.register("joint", jointParameters, ["joint", "constraint"]);
  registry.register("joint-linear-axis", linearAxisParameters, ["joint"]);
  registry.register("joint-angular-axis", angularAxisParameters, ["joint"]);
  registry.register("linear-drive", linearDriveParameters, ["joint"]);
  registry.register("angular-drive", angularDriveParameters, ["joint"]);
  registry.register("particles", dimension === 2 ? planarParticleParameters : particleParameters, [
    "particle-group",
  ]);
  registry.register("emitter", dimension === 2 ? planarEmitterParameters : emitterParameters, [
    "particle-group",
  ]);
  registry.register("fluid", dimension === 2 ? planarFluidParameters : fluidParameters, [
    "fluid-group",
  ]);
  registry.register("soft-body", dimension === 2 ? planarElasticParameters : deformableParameters, [
    "soft-body",
  ]);
  if (dimension === 3) {
    registry.register("shell", shellParameters, ["soft-body"]);
    registry.register("character", characterParameters, ["character"]);
    registry.register("vehicle", vehicleParameters, ["vehicle"]);
  }
  return registry;
}
