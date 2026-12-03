/** Tolerances of the joint position iterations (2D and 3D). */
export interface JointPositionSettings {
  /** Linear error tolerated without correction (m). */
  readonly linearSlop: number;
  /** Angular error tolerated without correction (rad). */
  readonly angularSlop: number;
  /** Largest linear correction per joint per iteration (m). */
  readonly maxLinearCorrection: number;
  /** Largest angular correction per joint per iteration (rad). */
  readonly maxAngularCorrection: number;
}
