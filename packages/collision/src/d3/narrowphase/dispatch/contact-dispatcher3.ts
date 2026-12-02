import type {
  ContactDispatcher,
  ContactGenerator,
} from "../../../shared/narrowphase/contact-dispatcher.js";
import type { Shape3 } from "../../shape/shapes3.js";
import type { ManifoldBuilder3, Pose3 } from "../manifold-builder3.js";

export type { NarrowPhaseSettings } from "../../../shared/narrowphase/contact-dispatcher.js";

/** 3D contact generator signature. */
export type ContactGenerator3 = ContactGenerator<Shape3, Pose3, ManifoldBuilder3>;

/** Dispatch table for 3D shapes. */
export type ContactDispatcher3 = ContactDispatcher<Shape3, Pose3, ManifoldBuilder3>;
