import { SeededRandom } from "@ningy/physics-core";
import { Quaternion, Vector3 } from "@ningy/physics-math";
import {
  BoxShape,
  ManifoldBuilder2,
  ManifoldBuilder3,
  PolygonShape2,
  Pose2,
  Pose3,
  TreeBroadPhase,
  createDefaultDispatcher2,
  createDefaultDispatcher3,
} from "@ningy/physics-collision";
import type { BenchmarkCase } from "../../tools/benchmark/harness.ts";

/** Proxies drifting randomly in a cube; each iteration moves all of them and updates pairs. */
function broadPhaseCase(count: number): BenchmarkCase {
  return {
    name: `broad phase move+pairs n=${count.toExponential(0)}`,
    items: count,
    samples: 60,
    setup: () => {
      const rng = new SeededRandom(1);
      const extent = Math.cbrt(count) * 2;
      const broadPhase = new TreeBroadPhase({ margin: 0.1 });
      const boxes = new Float64Array(count * 6);
      const velocity = new Float64Array(count * 3);
      const proxies = new Int32Array(count);
      for (let i = 0; i < count; i++) {
        for (let a = 0; a < 3; a++) {
          const c = rng.range(0, extent);
          boxes[i * 6 + a] = c - 0.5;
          boxes[i * 6 + 3 + a] = c + 0.5;
          velocity[i * 3 + a] = rng.range(-0.05, 0.05);
        }
        proxies[i] = broadPhase.createProxy(boxes, i * 6, i);
      }
      broadPhase.updatePairs(() => {});
      return { broadPhase, boxes, velocity, proxies, count };
    },
    run: (state) => {
      const s = state as {
        broadPhase: TreeBroadPhase;
        boxes: Float64Array;
        velocity: Float64Array;
        proxies: Int32Array;
        count: number;
      };
      for (let i = 0; i < s.count; i++) {
        for (let a = 0; a < 3; a++) {
          s.boxes[i * 6 + a] = s.boxes[i * 6 + a]! + s.velocity[i * 3 + a]!;
          s.boxes[i * 6 + 3 + a] = s.boxes[i * 6 + 3 + a]! + s.velocity[i * 3 + a]!;
        }
        s.broadPhase.moveProxy(s.proxies[i]!, s.boxes, i * 6);
      }
      let pairs = 0;
      s.broadPhase.updatePairs(() => pairs++);
    },
  };
}

/** Box–box manifolds for a resting, rotated cube (clipping path). */
function boxBoxCase(): BenchmarkCase {
  const calls = 10000;
  return {
    name: "narrow phase box-box face x1e4",
    items: calls,
    samples: 50,
    setup: () => {
      const dispatcher = createDefaultDispatcher3();
      const box = new BoxShape(new Vector3(0.5, 0.5, 0.5));
      const a = new Pose3();
      a.matrix.identity();
      const b = new Pose3();
      b.position.set(0.1, 0.99, 0);
      b.rotation.copy(new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), 0.4));
      b.matrix.setFromQuaternion(b.rotation);
      return { dispatcher, box, a, b, out: new ManifoldBuilder3() };
    },
    run: (state) => {
      const s = state as {
        dispatcher: ReturnType<typeof createDefaultDispatcher3>;
        box: BoxShape;
        a: Pose3;
        b: Pose3;
        out: ManifoldBuilder3;
      };
      const settings = { speculativeDistance: 0.02, edgeAxisTolerance: 0.005 };
      for (let i = 0; i < calls; i++)
        s.dispatcher.generate(s.box, s.a, s.box, s.b, settings, s.out);
    },
  };
}

/** 2D box–box manifolds for a resting, slightly rotated box (SAT + clipping path). */
function polygonPolygonCase(): BenchmarkCase {
  const calls = 10000;
  return {
    name: "narrow phase 2D box-box face x1e4",
    items: calls,
    samples: 50,
    setup: () => {
      const dispatcher = createDefaultDispatcher2();
      const box = PolygonShape2.box(0.5, 0.5);
      const a = new Pose2();
      const b = new Pose2();
      b.position.set(0.1, 0.99);
      b.cos = Math.cos(0.05);
      b.sin = Math.sin(0.05);
      return { dispatcher, box, a, b, out: new ManifoldBuilder2() };
    },
    run: (state) => {
      const s = state as {
        dispatcher: ReturnType<typeof createDefaultDispatcher2>;
        box: PolygonShape2;
        a: Pose2;
        b: Pose2;
        out: ManifoldBuilder2;
      };
      const settings = { speculativeDistance: 0.02, edgeAxisTolerance: 0.005 };
      for (let i = 0; i < calls; i++)
        s.dispatcher.generate(s.box, s.a, s.box, s.b, settings, s.out);
    },
  };
}

export function collisionCases(): BenchmarkCase[] {
  return [broadPhaseCase(1e3), broadPhaseCase(1e4), boxBoxCase(), polygonPolygonCase()];
}
