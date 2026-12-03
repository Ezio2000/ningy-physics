import { ValidationError } from "../assertion/assert.js";

/**
 * UTF-8 encoding written against the ECMAScript standard library only, so
 * serialization works on runtimes without `TextEncoder` (some mini-game
 * platforms). Lone surrogates are encoded as U+FFFD.
 */
export function encodeUtf8(text: string): Uint8Array {
  const out = new Uint8Array(text.length * 3);
  let n = 0;
  for (let i = 0; i < text.length; i++) {
    let code = text.charCodeAt(i);
    if (code >= 0xd800 && code <= 0xdbff && i + 1 < text.length) {
      const low = text.charCodeAt(i + 1);
      if (low >= 0xdc00 && low <= 0xdfff) {
        code = 0x10000 + ((code - 0xd800) << 10) + (low - 0xdc00);
        i++;
      }
    }
    if (code >= 0xd800 && code <= 0xdfff) code = 0xfffd;
    if (code < 0x80) {
      out[n++] = code;
    } else if (code < 0x800) {
      out[n++] = 0xc0 | (code >> 6);
      out[n++] = 0x80 | (code & 0x3f);
    } else if (code < 0x10000) {
      out[n++] = 0xe0 | (code >> 12);
      out[n++] = 0x80 | ((code >> 6) & 0x3f);
      out[n++] = 0x80 | (code & 0x3f);
    } else {
      out[n++] = 0xf0 | (code >> 18);
      out[n++] = 0x80 | ((code >> 12) & 0x3f);
      out[n++] = 0x80 | ((code >> 6) & 0x3f);
      out[n++] = 0x80 | (code & 0x3f);
    }
  }
  return out.slice(0, n);
}

/** Decodes strict UTF-8 (no overlong forms or surrogates); throws `ValidationError` otherwise. */
export function decodeUtf8(bytes: Uint8Array): string {
  let text = "";
  let i = 0;
  const invalid = () => new ValidationError("utf8", "invalid UTF-8 sequence");
  const continuation = (k: number): number => {
    const byte = bytes[k];
    if (byte === undefined || (byte & 0xc0) !== 0x80) throw invalid();
    return byte & 0x3f;
  };
  while (i < bytes.length) {
    const lead = bytes[i]!;
    let code: number;
    if (lead < 0x80) {
      code = lead;
      i += 1;
    } else if (lead >= 0xc2 && lead < 0xe0) {
      code = ((lead & 0x1f) << 6) | continuation(i + 1);
      i += 2;
    } else if (lead >= 0xe0 && lead < 0xf0) {
      code = ((lead & 0x0f) << 12) | (continuation(i + 1) << 6) | continuation(i + 2);
      if (code < 0x800 || (code >= 0xd800 && code <= 0xdfff)) throw invalid();
      i += 3;
    } else if (lead >= 0xf0 && lead < 0xf5) {
      code =
        ((lead & 0x07) << 18) |
        (continuation(i + 1) << 12) |
        (continuation(i + 2) << 6) |
        continuation(i + 3);
      if (code < 0x10000 || code > 0x10ffff) throw invalid();
      i += 4;
    } else {
      throw invalid();
    }
    text += String.fromCodePoint(code);
  }
  return text;
}
