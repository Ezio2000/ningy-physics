import type { ParameterValue, ScopeLevel, UpdatePolicy } from "../schema/parameter-type.js";

/** Identifier of an object-level configuration target (e.g. an entity handle). */
export type ObjectKey = string | number;

/** One committed change of one override; `undefined` means "no override". */
export interface ParameterChange {
  readonly schema: string;
  readonly key: string;
  readonly level: ScopeLevel;
  /** System name, group id or object key for those levels. */
  readonly target?: string | number;
  readonly previous: ParameterValue | undefined;
  readonly next: ParameterValue | undefined;
  readonly update: UpdatePolicy;
}

/** Receives the changes of each committed transaction, in commit order. */
export type ConfigurationObserver = (changes: readonly ParameterChange[], version: number) => void;
