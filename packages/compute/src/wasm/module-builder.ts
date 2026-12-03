import { ContractError } from "@ningy/physics-core";

/** WebAssembly value types. */
export const I32 = 0x7f;
export const I64 = 0x7e;
export const F32 = 0x7d;
export const F64 = 0x7c;
export const V128 = 0x7b;
export type ValueType = typeof I32 | typeof I64 | typeof F32 | typeof F64 | typeof V128;

/** Block type of a block, loop or if without results. */
const VOID = 0x40;

function unsignedLeb(value: number, out: number[]): void {
  let v = value >>> 0;
  do {
    let byte = v & 0x7f;
    v >>>= 7;
    if (v !== 0) byte |= 0x80;
    out.push(byte);
  } while (v !== 0);
}

function signedLeb(value: number, out: number[]): void {
  let v = value | 0;
  for (;;) {
    const byte = v & 0x7f;
    v >>= 7;
    if ((v === 0 && (byte & 0x40) === 0) || (v === -1 && (byte & 0x40) !== 0)) {
      out.push(byte);
      return;
    }
    out.push(byte | 0x80);
  }
}

const F64_BYTES = new DataView(new ArrayBuffer(8));

/**
 * Instruction emitter for one function body. Methods append the encoding
 * of one instruction and return `this`, so kernels read like WebAssembly
 * text format. Memory instructions take a byte offset and assume natural
 * alignment.
 */
export class Code {
  readonly bytes: number[] = [];
  private depth = 0;

  // Variables and constants.
  get(local: number): this {
    return this.op(0x20).u(local);
  }
  set(local: number): this {
    return this.op(0x21).u(local);
  }
  tee(local: number): this {
    return this.op(0x22).u(local);
  }
  i32(value: number): this {
    this.op(0x41);
    signedLeb(value, this.bytes);
    return this;
  }
  f64(value: number): this {
    this.op(0x44);
    F64_BYTES.setFloat64(0, value, true);
    for (let i = 0; i < 8; i++) this.bytes.push(F64_BYTES.getUint8(i));
    return this;
  }

  // Memory (offset in bytes; alignment = natural).
  i32Load(offset = 0): this {
    return this.op(0x28).u(2).u(offset);
  }
  f64Load(offset = 0): this {
    return this.op(0x2b).u(3).u(offset);
  }
  i32Store(offset = 0): this {
    return this.op(0x36).u(2).u(offset);
  }
  f64Store(offset = 0): this {
    return this.op(0x39).u(3).u(offset);
  }

  // i32 arithmetic and comparison.
  i32Add(): this {
    return this.op(0x6a);
  }
  i32Sub(): this {
    return this.op(0x6b);
  }
  i32Mul(): this {
    return this.op(0x6c);
  }
  i32Shl(): this {
    return this.op(0x74);
  }
  i32LtS(): this {
    return this.op(0x48);
  }
  i32GeS(): this {
    return this.op(0x4e);
  }
  i32Eqz(): this {
    return this.op(0x45);
  }

  // f64 arithmetic and comparison.
  f64Add(): this {
    return this.op(0xa0);
  }
  f64Sub(): this {
    return this.op(0xa1);
  }
  f64Mul(): this {
    return this.op(0xa2);
  }
  f64Div(): this {
    return this.op(0xa3);
  }
  f64Neg(): this {
    return this.op(0x9a);
  }
  f64Sqrt(): this {
    return this.op(0x9f);
  }
  f64Eq(): this {
    return this.op(0x61);
  }
  f64Lt(): this {
    return this.op(0x63);
  }
  f64Gt(): this {
    return this.op(0x64);
  }
  f64Ge(): this {
    return this.op(0x66);
  }

  // Control.
  block(): this {
    this.depth++;
    return this.op(0x02).op(VOID);
  }
  loop(): this {
    this.depth++;
    return this.op(0x03).op(VOID);
  }
  if(): this {
    this.depth++;
    return this.op(0x04).op(VOID);
  }
  /** `if` producing one value of `type` (with an `else` arm). */
  ifValue(type: ValueType): this {
    this.depth++;
    return this.op(0x04).op(type);
  }
  else(): this {
    return this.op(0x05);
  }
  end(): this {
    this.depth--;
    return this.op(0x0b);
  }
  br(label: number): this {
    return this.op(0x0c).u(label);
  }
  brIf(label: number): this {
    return this.op(0x0d).u(label);
  }
  select(): this {
    return this.op(0x1b);
  }
  drop(): this {
    return this.op(0x1a);
  }

  // SIMD (f64x2 lanes and v128 memory).
  v128Load(offset = 0): this {
    return this.simd(0).u(4).u(offset);
  }
  v128Store(offset = 0): this {
    return this.simd(11).u(4).u(offset);
  }
  f64x2Splat(): this {
    return this.simd(20);
  }
  f64x2ExtractLane(lane: 0 | 1): this {
    this.simd(33);
    this.bytes.push(lane);
    return this;
  }
  f64x2ReplaceLane(lane: 0 | 1): this {
    this.simd(34);
    this.bytes.push(lane);
    return this;
  }
  f64x2Lt(): this {
    return this.simd(73);
  }
  f64x2Ge(): this {
    return this.simd(76);
  }
  f64x2Add(): this {
    return this.simd(240);
  }
  f64x2Sub(): this {
    return this.simd(241);
  }
  f64x2Mul(): this {
    return this.simd(242);
  }
  f64x2Div(): this {
    return this.simd(243);
  }
  f64x2Sqrt(): this {
    return this.simd(239);
  }
  /** Bitwise select: lanes of the first operand where the mask is set, else of the second. */
  v128Bitselect(): this {
    return this.simd(82);
  }
  v128And(): this {
    return this.simd(78);
  }

  /** Ends the function body; checks that blocks are balanced. */
  finish(): number[] {
    if (this.depth !== 0)
      throw new ContractError(`Unbalanced blocks in function body (${this.depth})`);
    this.bytes.push(0x0b);
    return this.bytes;
  }

  private op(byte: number): this {
    this.bytes.push(byte);
    return this;
  }
  private u(value: number): this {
    unsignedLeb(value, this.bytes);
    return this;
  }
  private simd(opcode: number): this {
    this.bytes.push(0xfd);
    unsignedLeb(opcode, this.bytes);
    return this;
  }
}

interface FunctionEntry {
  readonly name: string;
  readonly type: number;
  readonly locals: readonly ValueType[];
  readonly body: readonly number[];
}

/**
 * Builds a WebAssembly binary module in memory: one imported linear memory
 * ("env"."memory") and exported functions. Enough for numeric kernels over
 * typed arrays; generated at run time, so no toolchain or binary asset is
 * needed.
 */
export class WasmModuleBuilder {
  private readonly types: string[] = [];
  private readonly typeBytes: number[][] = [];
  private readonly functions: FunctionEntry[] = [];
  private memory: { initial: number; maximum: number; shared: boolean } | undefined;

  /** Imports "env"."memory" with sizes in 64 KiB pages. */
  importMemory(initial: number, maximum: number, shared = false): this {
    this.memory = { initial, maximum, shared };
    return this;
  }

  /**
   * Adds an exported function. Parameters come first in the local index
   * space, then `locals`.
   */
  addFunction(
    name: string,
    params: readonly ValueType[],
    results: readonly ValueType[],
    locals: readonly ValueType[],
    body: Code,
  ): this {
    const signature: number[] = [0x60];
    unsignedLeb(params.length, signature);
    signature.push(...params);
    unsignedLeb(results.length, signature);
    signature.push(...results);
    const key = signature.join(",");
    let type = this.types.indexOf(key);
    if (type < 0) {
      type = this.types.length;
      this.types.push(key);
      this.typeBytes.push(signature);
    }
    this.functions.push({ name, type, locals, body: body.finish() });
    return this;
  }

  build(): Uint8Array {
    const out: number[] = [0x00, 0x61, 0x73, 0x6d, 0x01, 0x00, 0x00, 0x00];
    const section = (id: number, content: number[]) => {
      out.push(id);
      unsignedLeb(content.length, out);
      out.push(...content);
    };
    const vector = <T>(items: readonly T[], encode: (item: T, into: number[]) => void) => {
      const content: number[] = [];
      unsignedLeb(items.length, content);
      for (const item of items) encode(item, content);
      return content;
    };
    const name = (text: string, into: number[]) => {
      unsignedLeb(text.length, into);
      for (let i = 0; i < text.length; i++) into.push(text.charCodeAt(i));
    };
    section(
      1,
      vector(this.typeBytes, (bytes, into) => into.push(...bytes)),
    );
    if (this.memory !== undefined) {
      const m = this.memory;
      section(
        2,
        vector([m], (memory, into) => {
          name("env", into);
          name("memory", into);
          into.push(0x02, memory.shared ? 0x03 : 0x01);
          unsignedLeb(memory.initial, into);
          unsignedLeb(memory.maximum, into);
        }),
      );
    }
    section(
      3,
      vector(this.functions, (f, into) => unsignedLeb(f.type, into)),
    );
    section(
      7,
      vector(this.functions, (f, into) => {
        name(f.name, into);
        into.push(0x00);
        unsignedLeb(this.functions.indexOf(f), into);
      }),
    );
    section(
      10,
      vector(this.functions, (f, into) => {
        const body: number[] = [];
        // Locals as runs of equal types.
        const runs: [number, ValueType][] = [];
        for (const type of f.locals) {
          const last = runs[runs.length - 1];
          if (last !== undefined && last[1] === type) last[0]++;
          else runs.push([1, type]);
        }
        unsignedLeb(runs.length, body);
        for (const [count, type] of runs) {
          unsignedLeb(count, body);
          body.push(type);
        }
        body.push(...f.body);
        unsignedLeb(body.length, into);
        into.push(...body);
      }),
    );
    return Uint8Array.from(out);
  }
}
