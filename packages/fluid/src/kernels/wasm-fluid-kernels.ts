import { ContractError, ValidationError } from "@ningy/physics-core";
import {
  Code,
  F64,
  I32,
  V128,
  type ValueType,
  WasmArena,
  type WasmInstance,
  type WasmMemory,
  WasmModuleBuilder,
  WasmWorkerPool,
  type WorkerSpawner,
  detectCompute,
  wasmApi,
} from "@ningy/physics-compute";
import type { FluidBuffers, FluidKernelParams, FluidKernels } from "./fluid-kernels.js";

/** Upper bound of the kernels' memory: 1 GiB (16384 pages). */
const MAX_PAGES = 16384;

interface KernelCode {
  readonly params: ValueType[];
  readonly locals: ValueType[];
  readonly code: Code;
}

// ---------------------------------------------------------------- scalar code
//
// Each kernel mirrors ScalarFluidKernels operation by operation (same
// association order, same comparisons), so results are bit-identical.

/** lambdas(begin, end, pos, boundary, density, lambda, start, nbr, h, h², m·poly6, g, 1/ρ₀, ρ₀, ε) */
function lambdasCode(): KernelCode {
  // Params 0–7 i32, 8–14 f64. Locals: 15 k, 16 s, 17 end, 18 addr (i32); 19.. f64.
  const [begin, end, pos, boundary, density, lambda, start, nbr] = [0, 1, 2, 3, 4, 5, 6, 7];
  const [radius, r2, massPoly6, g, inverseRho, restDensity, relaxation] = [
    8, 9, 10, 11, 12, 13, 14,
  ];
  const [k, s, sEnd, addr] = [15, 16, 17, 18];
  const [xi, yi, zi, rho, gx, gy, gz, sum, dx, dy, dz, d2, w, d, scale, ax, ay, az, C] = [
    19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37,
  ];
  const c = new Code();
  c.get(begin).set(k);
  c.block().loop();
  c.get(k).get(end).i32GeS().brIf(1);
  // xi, yi, zi = pos[k]
  c.get(pos).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr).f64Load(0).set(xi).get(addr).f64Load(8).set(yi).get(addr).f64Load(16).set(zi);
  c.get(massPoly6).get(r2).f64Mul().get(r2).f64Mul().get(r2).f64Mul().set(rho);
  c.f64(0).set(gx).f64(0).set(gy).f64(0).set(gz).f64(0).set(sum);
  c.get(start).get(k).i32(2).i32Shl().i32Add().tee(addr).i32Load(0).set(s);
  c.get(addr).i32Load(4).set(sEnd);
  c.block().loop();
  c.get(s).get(sEnd).i32GeS().brIf(1);
  c.block();
  // addr = pos + nbr[s]·24
  c.get(pos)
    .get(nbr)
    .get(s)
    .i32(2)
    .i32Shl()
    .i32Add()
    .i32Load(0)
    .i32(24)
    .i32Mul()
    .i32Add()
    .set(addr);
  c.get(xi).get(addr).f64Load(0).f64Sub().set(dx);
  c.get(yi).get(addr).f64Load(8).f64Sub().set(dy);
  c.get(zi).get(addr).f64Load(16).f64Sub().set(dz);
  c.get(dx)
    .get(dx)
    .f64Mul()
    .get(dy)
    .get(dy)
    .f64Mul()
    .f64Add()
    .get(dz)
    .get(dz)
    .f64Mul()
    .f64Add()
    .set(d2);
  c.get(d2).get(r2).f64Ge().brIf(0);
  c.get(r2).get(d2).f64Sub().set(w);
  c.get(rho).get(massPoly6).get(w).f64Mul().get(w).f64Mul().get(w).f64Mul().f64Add().set(rho);
  c.get(d2).f64(1e-24).f64Lt().brIf(0);
  c.get(d2).f64Sqrt().set(d);
  c.get(g)
    .get(radius)
    .get(d)
    .f64Sub()
    .f64Mul()
    .get(radius)
    .get(d)
    .f64Sub()
    .f64Mul()
    .get(d)
    .f64Div()
    .set(scale);
  c.get(scale).get(dx).f64Mul().set(ax);
  c.get(scale).get(dy).f64Mul().set(ay);
  c.get(scale).get(dz).f64Mul().set(az);
  c.get(gx).get(ax).f64Add().set(gx);
  c.get(gy).get(ay).f64Add().set(gy);
  c.get(gz).get(az).f64Add().set(gz);
  c.get(sum)
    .get(ax)
    .get(ax)
    .f64Mul()
    .get(ay)
    .get(ay)
    .f64Mul()
    .f64Add()
    .get(az)
    .get(az)
    .f64Mul()
    .f64Add()
    .f64Add()
    .set(sum);
  c.end();
  c.get(s).i32(1).i32Add().set(s).br(0);
  c.end().end();
  // rho += boundary[k]·ρ₀; density[k] = rho
  c.get(rho)
    .get(boundary)
    .get(k)
    .i32(3)
    .i32Shl()
    .i32Add()
    .f64Load(0)
    .get(restDensity)
    .f64Mul()
    .f64Add()
    .set(rho);
  c.get(density).get(k).i32(3).i32Shl().i32Add().get(rho).f64Store(0);
  c.get(rho).get(inverseRho).f64Mul().f64(1).f64Sub().set(C);
  c.get(lambda).get(k).i32(3).i32Shl().i32Add();
  c.get(C).f64(0).f64Gt().ifValue(F64);
  c.get(C).f64Neg();
  c.get(gx).get(gx).f64Mul().get(gy).get(gy).f64Mul().f64Add().get(gz).get(gz).f64Mul().f64Add();
  c.get(sum).f64Add().get(relaxation).f64Add().f64Div();
  c.else().f64(0).end();
  c.f64Store(0);
  c.get(k).i32(1).i32Add().set(k).br(0);
  c.end().end();
  return {
    params: [I32, I32, I32, I32, I32, I32, I32, I32, F64, F64, F64, F64, F64, F64, F64],
    locals: [I32, I32, I32, I32, ...Array<ValueType>(19).fill(F64)],
    code: c,
  };
}

/** deltas(begin, end, pos, lambda, delta, start, nbr, h, h², g) */
function deltasCode(): KernelCode {
  const [begin, end, pos, lambda, delta, start, nbr, radius, r2, g] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9,
  ];
  const [k, s, sEnd, addr, j] = [10, 11, 12, 13, 14];
  const [xi, yi, zi, li, ux, uy, uz, lambdas, dx, dy, dz, d2, d, scale] = [
    15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28,
  ];
  const c = new Code();
  c.get(begin).set(k);
  c.block().loop();
  c.get(k).get(end).i32GeS().brIf(1);
  c.get(pos).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr).f64Load(0).set(xi).get(addr).f64Load(8).set(yi).get(addr).f64Load(16).set(zi);
  c.get(lambda).get(k).i32(3).i32Shl().i32Add().f64Load(0).set(li);
  c.f64(0).set(ux).f64(0).set(uy).f64(0).set(uz);
  c.get(start).get(k).i32(2).i32Shl().i32Add().tee(addr).i32Load(0).set(s);
  c.get(addr).i32Load(4).set(sEnd);
  c.block().loop();
  c.get(s).get(sEnd).i32GeS().brIf(1);
  c.block();
  c.get(nbr).get(s).i32(2).i32Shl().i32Add().i32Load(0).set(j);
  c.get(li).get(lambda).get(j).i32(3).i32Shl().i32Add().f64Load(0).f64Add().tee(lambdas);
  c.f64(0).f64Eq().brIf(0);
  c.get(pos).get(j).i32(24).i32Mul().i32Add().set(addr);
  c.get(xi).get(addr).f64Load(0).f64Sub().set(dx);
  c.get(yi).get(addr).f64Load(8).f64Sub().set(dy);
  c.get(zi).get(addr).f64Load(16).f64Sub().set(dz);
  c.get(dx)
    .get(dx)
    .f64Mul()
    .get(dy)
    .get(dy)
    .f64Mul()
    .f64Add()
    .get(dz)
    .get(dz)
    .f64Mul()
    .f64Add()
    .set(d2);
  c.get(d2).get(r2).f64Ge().brIf(0);
  c.get(d2).f64(1e-24).f64Lt().brIf(0);
  c.get(d2).f64Sqrt().set(d);
  c.get(lambdas)
    .get(g)
    .f64Mul()
    .get(radius)
    .get(d)
    .f64Sub()
    .f64Mul()
    .get(radius)
    .get(d)
    .f64Sub()
    .f64Mul();
  c.get(d).f64Div().set(scale);
  c.get(ux).get(scale).get(dx).f64Mul().f64Add().set(ux);
  c.get(uy).get(scale).get(dy).f64Mul().f64Add().set(uy);
  c.get(uz).get(scale).get(dz).f64Mul().f64Add().set(uz);
  c.end();
  c.get(s).i32(1).i32Add().set(s).br(0);
  c.end().end();
  c.get(delta).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr).get(ux).f64Store(0).get(addr).get(uy).f64Store(8).get(addr).get(uz).f64Store(16);
  c.get(k).i32(1).i32Add().set(k).br(0);
  c.end().end();
  return {
    params: [I32, I32, I32, I32, I32, I32, I32, F64, F64, F64],
    locals: [I32, I32, I32, I32, I32, ...Array<ValueType>(14).fill(F64)],
    code: c,
  };
}

/** viscosity(begin, end, pos, vel, density, delta, start, nbr, h², weight) */
function viscosityCode(): KernelCode {
  const [begin, end, pos, vel, density, delta, start, nbr, r2, weight] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9,
  ];
  const [k, s, sEnd, addr, j] = [10, 11, 12, 13, 14];
  const [xi, yi, zi, vx, vy, vz, rho, ax, ay, az, dx, dy, dz, d2, w, scale] = [
    15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30,
  ];
  const c = new Code();
  c.get(begin).set(k);
  c.block().loop();
  c.get(k).get(end).i32GeS().brIf(1);
  c.get(pos).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr).f64Load(0).set(xi).get(addr).f64Load(8).set(yi).get(addr).f64Load(16).set(zi);
  c.get(vel).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr).f64Load(0).set(vx).get(addr).f64Load(8).set(vy).get(addr).f64Load(16).set(vz);
  c.get(density).get(k).i32(3).i32Shl().i32Add().f64Load(0).set(rho);
  c.f64(0).set(ax).f64(0).set(ay).f64(0).set(az);
  c.get(start).get(k).i32(2).i32Shl().i32Add().tee(addr).i32Load(0).set(s);
  c.get(addr).i32Load(4).set(sEnd);
  c.block().loop();
  c.get(s).get(sEnd).i32GeS().brIf(1);
  c.block();
  c.get(nbr).get(s).i32(2).i32Shl().i32Add().i32Load(0).set(j);
  c.get(pos).get(j).i32(24).i32Mul().i32Add().set(addr);
  c.get(xi).get(addr).f64Load(0).f64Sub().set(dx);
  c.get(yi).get(addr).f64Load(8).f64Sub().set(dy);
  c.get(zi).get(addr).f64Load(16).f64Sub().set(dz);
  c.get(dx)
    .get(dx)
    .f64Mul()
    .get(dy)
    .get(dy)
    .f64Mul()
    .f64Add()
    .get(dz)
    .get(dz)
    .f64Mul()
    .f64Add()
    .set(d2);
  c.get(d2).get(r2).f64Ge().brIf(0);
  c.get(r2).get(d2).f64Sub().set(w);
  c.get(weight).get(w).f64Mul().get(w).f64Mul().get(w).f64Mul();
  c.get(rho).get(density).get(j).i32(3).i32Shl().i32Add().f64Load(0).f64Add().f64Div().set(scale);
  c.get(vel).get(j).i32(24).i32Mul().i32Add().set(addr);
  c.get(ax).get(addr).f64Load(0).get(vx).f64Sub().get(scale).f64Mul().f64Add().set(ax);
  c.get(ay).get(addr).f64Load(8).get(vy).f64Sub().get(scale).f64Mul().f64Add().set(ay);
  c.get(az).get(addr).f64Load(16).get(vz).f64Sub().get(scale).f64Mul().f64Add().set(az);
  c.end();
  c.get(s).i32(1).i32Add().set(s).br(0);
  c.end().end();
  c.get(delta).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr).get(ax).f64Store(0).get(addr).get(ay).f64Store(8).get(addr).get(az).f64Store(16);
  c.get(k).i32(1).i32Add().set(k).br(0);
  c.end().end();
  return {
    params: [I32, I32, I32, I32, I32, I32, I32, I32, F64, F64],
    locals: [I32, I32, I32, I32, I32, ...Array<ValueType>(16).fill(F64)],
    code: c,
  };
}

/** The fluid kernel module; `simd` replaces the pair loops with two-lane f64x2 versions. */
export function buildFluidModule(simd: boolean, shared: boolean): Uint8Array {
  const builder = new WasmModuleBuilder().importMemory(1, MAX_PAGES, shared);
  const kernels = simd
    ? { lambdas: lambdasSimdCode(), deltas: deltasSimdCode(), viscosity: viscositySimdCode() }
    : { lambdas: lambdasCode(), deltas: deltasCode(), viscosity: viscosityCode() };
  for (const [name, k] of Object.entries(kernels)) {
    builder.addFunction(name, k.params, [], k.locals, k.code);
  }
  return builder.build();
}

// ------------------------------------------------------------------ SIMD code
//
// Two neighbours per iteration in the lanes of f64x2 vectors (gathered from
// their positions), with masks for pairs outside the radius; an odd last
// neighbour pairs with itself and is masked out of lane 1. Lane sums are
// added at the end, so results differ from the scalar kernels in rounding.

/** Pushes f64x2(pos[jA·3 + c], pos[jB·3 + c]) where addrA/addrB hold the byte addresses. */
function gather(c: Code, addrA: number, addrB: number, offset: number): Code {
  return c.get(addrA).f64Load(offset).f64x2Splat().get(addrB).f64Load(offset).f64x2ReplaceLane(1);
}

/**
 * Emits the pair loop header shared by the SIMD kernels: for s in steps of
 * two, sets addrA/addrB to `base + nbr[s]·stride` and `nbr[s + 1]` (or s
 * when s + 1 is past the end), and `pairMask` to all-ones in valid lanes.
 */
function pairLoopStart(
  c: Code,
  locals: { s: number; sEnd: number; jA: number; jB: number; pairMask: number; nbr: number },
): void {
  const { s, sEnd, jA, jB, pairMask, nbr } = locals;
  c.block().loop();
  c.get(s).get(sEnd).i32GeS().brIf(1);
  c.get(nbr).get(s).i32(2).i32Shl().i32Add().i32Load(0).set(jA);
  // jB = s + 1 < end ? nbr[s + 1] : jA; lane 1 is masked out in the second case.
  c.get(s).i32(1).i32Add().get(sEnd).i32LtS().ifValue(I32);
  c.get(nbr).get(s).i32(2).i32Shl().i32Add().i32Load(4);
  c.else().get(jA).end().set(jB);
  // pairMask = (lane1 valid) ? all ones : lane 0 only: compare f64x2(0, s + 1 < end ? 0 : 1) < 0.5
  c.f64(0).f64x2Splat();
  c.get(s).i32(1).i32Add().get(sEnd).i32LtS().ifValue(F64).f64(0).else().f64(1).end();
  c.f64x2ReplaceLane(1).f64(0.5).f64x2Splat().f64x2Lt().set(pairMask);
}

function pairLoopEnd(c: Code, s: number): void {
  c.get(s).i32(2).i32Add().set(s).br(0);
  c.end().end();
}

/** v = mask ? v : 0 */
function masked(c: Code, value: number, mask: number): Code {
  return c.get(value).f64(0).f64x2Splat().get(mask).v128Bitselect();
}

function lanesSum(c: Code, vector: number): Code {
  return c.get(vector).f64x2ExtractLane(0).get(vector).f64x2ExtractLane(1).f64Add();
}

function lambdasSimdCode(): KernelCode {
  const [begin, end, pos, boundary, density, lambda, start, nbr] = [0, 1, 2, 3, 4, 5, 6, 7];
  const [radius, r2, massPoly6, g, inverseRho, restDensity, relaxation] = [
    8, 9, 10, 11, 12, 13, 14,
  ];
  const [k, s, sEnd, addr, jA, jB, addrB] = [15, 16, 17, 18, 19, 20, 21];
  const [rho, C, gxs, gys, gzs, sums] = [22, 23, 24, 25, 26, 27];
  // v128 locals
  const [X, Y, Z, RHO, GX, GY, GZ, SUM, DX, DY, DZ, D2, W, D, SCALE, AX, AY, AZ, M, MG, PAIR] = [
    28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48,
  ];
  const [R2V, MPV, GV, RV] = [49, 50, 51, 52];
  const c = new Code();
  c.get(r2).f64x2Splat().set(R2V).get(massPoly6).f64x2Splat().set(MPV);
  c.get(g).f64x2Splat().set(GV).get(radius).f64x2Splat().set(RV);
  c.get(begin).set(k);
  c.block().loop();
  c.get(k).get(end).i32GeS().brIf(1);
  c.get(pos).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr).f64Load(0).f64x2Splat().set(X);
  c.get(addr).f64Load(8).f64x2Splat().set(Y);
  c.get(addr).f64Load(16).f64x2Splat().set(Z);
  for (const v of [RHO, GX, GY, GZ, SUM]) c.f64(0).f64x2Splat().set(v);
  c.get(start).get(k).i32(2).i32Shl().i32Add().tee(addr).i32Load(0).set(s);
  c.get(addr).i32Load(4).set(sEnd);
  pairLoopStart(c, { s, sEnd, jA, jB, pairMask: PAIR, nbr });
  c.get(pos).get(jA).i32(24).i32Mul().i32Add().set(addr);
  c.get(pos).get(jB).i32(24).i32Mul().i32Add().set(addrB);
  c.get(X);
  gather(c, addr, addrB, 0).f64x2Sub().set(DX);
  c.get(Y);
  gather(c, addr, addrB, 8).f64x2Sub().set(DY);
  c.get(Z);
  gather(c, addr, addrB, 16).f64x2Sub().set(DZ);
  c.get(DX)
    .get(DX)
    .f64x2Mul()
    .get(DY)
    .get(DY)
    .f64x2Mul()
    .f64x2Add()
    .get(DZ)
    .get(DZ)
    .f64x2Mul()
    .f64x2Add()
    .set(D2);
  // M: inside the radius and a valid lane.
  c.get(D2).get(R2V).f64x2Lt().get(PAIR).v128And().set(M);
  c.get(R2V).get(D2).f64x2Sub().set(W);
  c.get(MPV).get(W).f64x2Mul().get(W).f64x2Mul().get(W).f64x2Mul().set(W);
  c.get(RHO);
  masked(c, W, M).f64x2Add().set(RHO);
  // MG: also not coincident.
  c.get(M).get(D2).f64(1e-24).f64x2Splat().f64x2Ge().v128And().set(MG);
  c.get(D2).f64x2Sqrt().set(D);
  c.get(GV)
    .get(RV)
    .get(D)
    .f64x2Sub()
    .f64x2Mul()
    .get(RV)
    .get(D)
    .f64x2Sub()
    .f64x2Mul()
    .get(D)
    .f64x2Div()
    .set(SCALE);
  masked(c, SCALE, MG).set(SCALE);
  c.get(SCALE).get(DX).f64x2Mul().set(AX);
  c.get(SCALE).get(DY).f64x2Mul().set(AY);
  c.get(SCALE).get(DZ).f64x2Mul().set(AZ);
  c.get(GX).get(AX).f64x2Add().set(GX);
  c.get(GY).get(AY).f64x2Add().set(GY);
  c.get(GZ).get(AZ).f64x2Add().set(GZ);
  c.get(SUM)
    .get(AX)
    .get(AX)
    .f64x2Mul()
    .get(AY)
    .get(AY)
    .f64x2Mul()
    .f64x2Add()
    .get(AZ)
    .get(AZ)
    .f64x2Mul()
    .f64x2Add()
    .f64x2Add()
    .set(SUM);
  pairLoopEnd(c, s);
  c.get(massPoly6).get(r2).f64Mul().get(r2).f64Mul().get(r2).f64Mul();
  lanesSum(c, RHO).f64Add().set(rho);
  lanesSum(c, GX).set(gxs);
  lanesSum(c, GY).set(gys);
  lanesSum(c, GZ).set(gzs);
  lanesSum(c, SUM).set(sums);
  c.get(rho)
    .get(boundary)
    .get(k)
    .i32(3)
    .i32Shl()
    .i32Add()
    .f64Load(0)
    .get(restDensity)
    .f64Mul()
    .f64Add()
    .set(rho);
  c.get(density).get(k).i32(3).i32Shl().i32Add().get(rho).f64Store(0);
  c.get(rho).get(inverseRho).f64Mul().f64(1).f64Sub().set(C);
  c.get(lambda).get(k).i32(3).i32Shl().i32Add();
  c.get(C).f64(0).f64Gt().ifValue(F64);
  c.get(C).f64Neg();
  c.get(gxs)
    .get(gxs)
    .f64Mul()
    .get(gys)
    .get(gys)
    .f64Mul()
    .f64Add()
    .get(gzs)
    .get(gzs)
    .f64Mul()
    .f64Add();
  c.get(sums).f64Add().get(relaxation).f64Add().f64Div();
  c.else().f64(0).end();
  c.f64Store(0);
  c.get(k).i32(1).i32Add().set(k).br(0);
  c.end().end();
  return {
    params: [I32, I32, I32, I32, I32, I32, I32, I32, F64, F64, F64, F64, F64, F64, F64],
    locals: [
      ...Array<ValueType>(7).fill(I32),
      ...Array<ValueType>(6).fill(F64),
      ...Array<ValueType>(25).fill(V128),
    ],
    code: c,
  };
}

function deltasSimdCode(): KernelCode {
  const [begin, end, pos, lambda, delta, start, nbr, radius, r2, g] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9,
  ];
  const [k, s, sEnd, addr, jA, jB, addrB] = [10, 11, 12, 13, 14, 15, 16];
  const [X, Y, Z, LI, UX, UY, UZ, L, DX, DY, DZ, D2, D, SCALE, M, PAIR, R2V, GV, RV] = [
    17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35,
  ];
  const c = new Code();
  c.get(r2).f64x2Splat().set(R2V).get(g).f64x2Splat().set(GV).get(radius).f64x2Splat().set(RV);
  c.get(begin).set(k);
  c.block().loop();
  c.get(k).get(end).i32GeS().brIf(1);
  c.get(pos).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr).f64Load(0).f64x2Splat().set(X);
  c.get(addr).f64Load(8).f64x2Splat().set(Y);
  c.get(addr).f64Load(16).f64x2Splat().set(Z);
  c.get(lambda).get(k).i32(3).i32Shl().i32Add().f64Load(0).f64x2Splat().set(LI);
  for (const v of [UX, UY, UZ]) c.f64(0).f64x2Splat().set(v);
  c.get(start).get(k).i32(2).i32Shl().i32Add().tee(addr).i32Load(0).set(s);
  c.get(addr).i32Load(4).set(sEnd);
  pairLoopStart(c, { s, sEnd, jA, jB, pairMask: PAIR, nbr });
  // λᵢ + λⱼ per lane.
  c.get(LI);
  c.get(lambda).get(jA).i32(3).i32Shl().i32Add().f64Load(0).f64x2Splat();
  c.get(lambda).get(jB).i32(3).i32Shl().i32Add().f64Load(0).f64x2ReplaceLane(1);
  c.f64x2Add().set(L);
  c.get(pos).get(jA).i32(24).i32Mul().i32Add().set(addr);
  c.get(pos).get(jB).i32(24).i32Mul().i32Add().set(addrB);
  c.get(X);
  gather(c, addr, addrB, 0).f64x2Sub().set(DX);
  c.get(Y);
  gather(c, addr, addrB, 8).f64x2Sub().set(DY);
  c.get(Z);
  gather(c, addr, addrB, 16).f64x2Sub().set(DZ);
  c.get(DX)
    .get(DX)
    .f64x2Mul()
    .get(DY)
    .get(DY)
    .f64x2Mul()
    .f64x2Add()
    .get(DZ)
    .get(DZ)
    .f64x2Mul()
    .f64x2Add()
    .set(D2);
  c.get(D2).get(R2V).f64x2Lt().get(PAIR).v128And();
  c.get(D2).f64(1e-24).f64x2Splat().f64x2Ge().v128And().set(M);
  c.get(D2).f64x2Sqrt().set(D);
  c.get(L)
    .get(GV)
    .f64x2Mul()
    .get(RV)
    .get(D)
    .f64x2Sub()
    .f64x2Mul()
    .get(RV)
    .get(D)
    .f64x2Sub()
    .f64x2Mul();
  c.get(D).f64x2Div().set(SCALE);
  masked(c, SCALE, M).set(SCALE);
  c.get(UX).get(SCALE).get(DX).f64x2Mul().f64x2Add().set(UX);
  c.get(UY).get(SCALE).get(DY).f64x2Mul().f64x2Add().set(UY);
  c.get(UZ).get(SCALE).get(DZ).f64x2Mul().f64x2Add().set(UZ);
  pairLoopEnd(c, s);
  c.get(delta).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr);
  lanesSum(c, UX).f64Store(0);
  c.get(addr);
  lanesSum(c, UY).f64Store(8);
  c.get(addr);
  lanesSum(c, UZ).f64Store(16);
  c.get(k).i32(1).i32Add().set(k).br(0);
  c.end().end();
  return {
    params: [I32, I32, I32, I32, I32, I32, I32, F64, F64, F64],
    locals: [...Array<ValueType>(7).fill(I32), ...Array<ValueType>(19).fill(V128)],
    code: c,
  };
}

function viscositySimdCode(): KernelCode {
  const [begin, end, pos, vel, density, delta, start, nbr, r2, weight] = [
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9,
  ];
  const [k, s, sEnd, addr, jA, jB, addrB, vaddrA, vaddrB] = [10, 11, 12, 13, 14, 15, 16, 17, 18];
  const [X, Y, Z, VX, VY, VZ, RHO, AX, AY, AZ, DX, DY, DZ, D2, W, SCALE, M, PAIR, R2V, WV] = [
    19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38,
  ];
  const c = new Code();
  c.get(r2).f64x2Splat().set(R2V).get(weight).f64x2Splat().set(WV);
  c.get(begin).set(k);
  c.block().loop();
  c.get(k).get(end).i32GeS().brIf(1);
  c.get(pos).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr).f64Load(0).f64x2Splat().set(X);
  c.get(addr).f64Load(8).f64x2Splat().set(Y);
  c.get(addr).f64Load(16).f64x2Splat().set(Z);
  c.get(vel).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr).f64Load(0).f64x2Splat().set(VX);
  c.get(addr).f64Load(8).f64x2Splat().set(VY);
  c.get(addr).f64Load(16).f64x2Splat().set(VZ);
  c.get(density).get(k).i32(3).i32Shl().i32Add().f64Load(0).f64x2Splat().set(RHO);
  for (const v of [AX, AY, AZ]) c.f64(0).f64x2Splat().set(v);
  c.get(start).get(k).i32(2).i32Shl().i32Add().tee(addr).i32Load(0).set(s);
  c.get(addr).i32Load(4).set(sEnd);
  pairLoopStart(c, { s, sEnd, jA, jB, pairMask: PAIR, nbr });
  c.get(pos).get(jA).i32(24).i32Mul().i32Add().set(addr);
  c.get(pos).get(jB).i32(24).i32Mul().i32Add().set(addrB);
  c.get(X);
  gather(c, addr, addrB, 0).f64x2Sub().set(DX);
  c.get(Y);
  gather(c, addr, addrB, 8).f64x2Sub().set(DY);
  c.get(Z);
  gather(c, addr, addrB, 16).f64x2Sub().set(DZ);
  c.get(DX)
    .get(DX)
    .f64x2Mul()
    .get(DY)
    .get(DY)
    .f64x2Mul()
    .f64x2Add()
    .get(DZ)
    .get(DZ)
    .f64x2Mul()
    .f64x2Add()
    .set(D2);
  c.get(D2).get(R2V).f64x2Lt().get(PAIR).v128And().set(M);
  c.get(R2V).get(D2).f64x2Sub().set(W);
  c.get(WV).get(W).f64x2Mul().get(W).f64x2Mul().get(W).f64x2Mul();
  c.get(RHO);
  c.get(density).get(jA).i32(3).i32Shl().i32Add().f64Load(0).f64x2Splat();
  c.get(density).get(jB).i32(3).i32Shl().i32Add().f64Load(0).f64x2ReplaceLane(1);
  c.f64x2Add().f64x2Div().set(SCALE);
  masked(c, SCALE, M).set(SCALE);
  c.get(vel).get(jA).i32(24).i32Mul().i32Add().set(vaddrA);
  c.get(vel).get(jB).i32(24).i32Mul().i32Add().set(vaddrB);
  c.get(AX);
  gather(c, vaddrA, vaddrB, 0).get(VX).f64x2Sub().get(SCALE).f64x2Mul().f64x2Add().set(AX);
  c.get(AY);
  gather(c, vaddrA, vaddrB, 8).get(VY).f64x2Sub().get(SCALE).f64x2Mul().f64x2Add().set(AY);
  c.get(AZ);
  gather(c, vaddrA, vaddrB, 16).get(VZ).f64x2Sub().get(SCALE).f64x2Mul().f64x2Add().set(AZ);
  pairLoopEnd(c, s);
  c.get(delta).get(k).i32(24).i32Mul().i32Add().set(addr);
  c.get(addr);
  lanesSum(c, AX).f64Store(0);
  c.get(addr);
  lanesSum(c, AY).f64Store(8);
  c.get(addr);
  lanesSum(c, AZ).f64Store(16);
  c.get(k).i32(1).i32Add().set(k).br(0);
  c.end().end();
  return {
    params: [I32, I32, I32, I32, I32, I32, I32, I32, F64, F64],
    locals: [...Array<ValueType>(9).fill(I32), ...Array<ValueType>(20).fill(V128)],
    code: c,
  };
}

// ------------------------------------------------------------------ backend

interface Layout {
  particles: number;
  pairs: number;
  positions: number;
  velocities: number;
  boundary: number;
  density: number;
  lambda: number;
  delta: number;
  start: number;
  neighbors: number;
}

type Kernel = (...args: number[]) => void;

/**
 * Fluid kernels in WebAssembly on one linear memory: scalar (bit-identical
 * to the JavaScript kernels), SIMD (f64x2, rounding differs), and either
 * on the calling thread or split across workers (each particle is computed
 * by exactly one thread, so splitting does not change results).
 */
class WasmFluidKernels implements FluidKernels {
  private layout: Layout | undefined;
  private views: FluidBuffers | undefined;
  private readonly layoutBase: number;

  constructor(
    readonly name: string,
    private readonly arena: WasmArena,
    private readonly memory: WasmMemory,
    /** Kernels on the calling thread, or a pool that splits them across workers. */
    private readonly runner: WasmInstance | WasmWorkerPool,
  ) {
    this.layoutBase = arena.size;
  }

  reserve(particles: number, pairs: number): FluidBuffers {
    const layout = this.layout;
    if (layout === undefined || layout.particles < particles || layout.pairs < pairs) {
      this.relayout(
        Math.max(particles, 2 * (layout?.particles ?? 0), 64),
        Math.max(pairs, 2 * (layout?.pairs ?? 0), 1024),
      );
    } else if (this.views!.positions.buffer !== this.memory.buffer) {
      this.views = this.createViews(layout);
    }
    return this.views!;
  }

  lambdas(n: number, p: FluidKernelParams): void {
    const l = this.layout!;
    this.run("lambdas", n, [
      l.positions,
      l.boundary,
      l.density,
      l.lambda,
      l.start,
      l.neighbors,
      p.radius,
      p.radius2,
      p.massPoly6,
      p.gradient,
      p.inverseRestDensity,
      p.restDensity,
      p.relaxation,
    ]);
  }

  deltas(n: number, p: FluidKernelParams): void {
    const l = this.layout!;
    this.run("deltas", n, [
      l.positions,
      l.lambda,
      l.delta,
      l.start,
      l.neighbors,
      p.radius,
      p.radius2,
      p.gradient,
    ]);
  }

  viscosity(n: number, p: FluidKernelParams): void {
    const l = this.layout!;
    this.run("viscosity", n, [
      l.positions,
      l.velocities,
      l.density,
      l.delta,
      l.start,
      l.neighbors,
      p.radius2,
      p.viscosityWeight,
    ]);
  }

  dispose(): void {
    if (this.runner instanceof WasmWorkerPool) this.runner.dispose();
  }

  private run(name: string, n: number, args: number[]): void {
    if (this.runner instanceof WasmWorkerPool) this.runner.parallelFor(name, n, args);
    else (this.runner.exports[name] as Kernel)(0, n, ...args);
  }

  /** Moves the buffers to a larger layout, keeping their contents. */
  private relayout(particles: number, pairs: number): void {
    const old = this.views;
    const saved =
      old === undefined
        ? undefined
        : {
            positions: old.positions.slice(),
            velocities: old.velocities.slice(),
            boundary: old.boundary.slice(),
            density: old.density.slice(),
            lambda: old.lambda.slice(),
            delta: old.delta.slice(),
            start: old.start.slice(),
            neighbors: old.neighbors.slice(),
          };
    const arena = this.arena;
    arena.reset(this.layoutBase);
    const f64 = (count: number) => arena.allocate(count * 8, 16);
    const layout: Layout = {
      particles,
      pairs,
      positions: f64(particles * 3),
      velocities: f64(particles * 3),
      boundary: f64(particles),
      density: f64(particles),
      lambda: f64(particles),
      delta: f64(particles * 3),
      start: arena.allocate((particles + 1) * 4, 16),
      neighbors: arena.allocate(pairs * 4, 16),
    };
    this.layout = layout;
    this.views = this.createViews(layout);
    if (saved !== undefined) {
      for (const key of Object.keys(saved) as (keyof typeof saved)[]) {
        (this.views[key] as Float64Array | Int32Array).set(saved[key] as never);
      }
    }
  }

  private createViews(l: Layout): FluidBuffers {
    const a = this.arena;
    return {
      positions: a.f64(l.positions, l.particles * 3),
      velocities: a.f64(l.velocities, l.particles * 3),
      boundary: a.f64(l.boundary, l.particles),
      density: a.f64(l.density, l.particles),
      lambda: a.f64(l.lambda, l.particles),
      delta: a.f64(l.delta, l.particles * 3),
      start: a.i32(l.start, l.particles + 1),
      neighbors: a.i32(l.neighbors, l.pairs),
    };
  }
}

export interface WasmFluidKernelOptions {
  /** Use f64x2 SIMD kernels (rounding differs from the scalar kernels). Default false. */
  readonly simd?: boolean;
  /** Split the passes across `count` workers created by `spawn` (needs shared memory). */
  readonly workers?: { readonly count: number; readonly spawn: WorkerSpawner };
}

/**
 * Creates WebAssembly fluid kernels for `PositionBasedFluid`'s `kernels`
 * option. Throws `ContractError` when the host lacks a requested feature;
 * check `detectCompute()` first to fall back to `ScalarFluidKernels`.
 */
export async function createWasmFluidKernels(
  options: WasmFluidKernelOptions = {},
): Promise<FluidKernels> {
  const api = wasmApi();
  const features = detectCompute();
  const simd = options.simd === true;
  const workers = options.workers;
  if (api === undefined) throw new ContractError("WebAssembly is not available");
  if (simd && !features.simd) throw new ContractError("WebAssembly SIMD is not available");
  if (workers !== undefined) {
    if (!features.sharedMemory) throw new ContractError("Shared memory is not available");
    if (!Number.isInteger(workers.count) || workers.count < 1) {
      throw new ValidationError("workers.count", "expected a positive integer");
    }
  }
  const shared = workers !== undefined;
  const module = await api.compile(buildFluidModule(simd, shared));
  const memory = new api.Memory({ initial: 1, maximum: MAX_PAGES, ...(shared ? { shared } : {}) });
  const arena = new WasmArena(memory, MAX_PAGES);
  // The pool allocates its control block first; the buffers live above it.
  const runner =
    workers !== undefined
      ? await WasmWorkerPool.create({
          module,
          arena,
          functions: ["lambdas", "deltas", "viscosity"],
          workers: workers.count,
          spawn: workers.spawn,
        })
      : await api.instantiate(module, { env: { memory } });
  const name = `wasm${simd ? "-simd" : ""}${workers !== undefined ? "-workers" : ""}`;
  return new WasmFluidKernels(name, arena, memory, runner);
}
