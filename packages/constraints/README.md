# @ningy/physics-constraints

Persistent contact rows keep stable entity pairs and accumulated impulses. Distance constraints and contact manifolds store endpoint keys as unsigned integers. Their snapshots keep the canonical field order and numeric encoding. Restoring into an empty store validates its endpoint membership before the new state takes effect.
