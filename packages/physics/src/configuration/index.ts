export * from "@ningy/physics-config";
export {
  WorldConfiguration,
  type WorldOptions,
  type WorldPreset,
  type WorldSettings,
} from "@ningy/physics-world";
export {
  bodyParameters,
  planarMassParameters,
  spatialMassParameters,
} from "@ningy/physics-dynamics";
export {
  PhysicsMaterial,
  type MaterialPatch,
  type MaterialSettings,
  materialParameters,
  ccdParameters,
} from "@ningy/physics-collision";
export { solverParameters } from "@ningy/physics-solver";
export { emitterParameters, particleParameters } from "@ningy/physics-particles";
export { fluidParameters } from "@ningy/physics-fluid";
export { computeParameters } from "@ningy/physics-compute";

export { distanceJointParameters, jointParameters } from "@ningy/physics-constraints";
export {
  planarElasticParameters,
  deformableParameters,
  shellParameters,
} from "@ningy/physics-softbody";
export { planarFluidParameters } from "@ningy/physics-fluid";
export { planarParticleParameters, planarEmitterParameters } from "@ningy/physics-particles";
export * from "./catalog.js";
