/** Settings of one continuous-collision pass (both dimensions). */
export interface ContinuousSettings {
  /** Motion threshold as a fraction of the smallest collider extent. */
  threshold: number;
  /** Separation the time of impact aims for (the linear slop). */
  target: number;
}
