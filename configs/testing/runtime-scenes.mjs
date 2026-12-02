/** Fixed-step horizons and cross-engine tolerances shared by the fixtures and their verifiers. */
export const runtimeCriteria = Object.freeze({
  axisAligned: { steps: 128, maxAbsoluteError: 0, exactHash: true },
  perBodySweep: { steps: 8, maxAbsoluteError: 0, exactHash: true },
  rotatingSolids: { steps: 64, maxAbsoluteError: 1e-5, exactHash: false },
  articulatedContact: { steps: 64, maxAbsoluteError: 1e-5, exactHash: false },
  movingFluidWall: { steps: 64, maxAbsoluteError: 1e-4, exactHash: false },
  coupledPlanar: { steps: 64, maxAbsoluteError: 1e-4, exactHash: false },
});
