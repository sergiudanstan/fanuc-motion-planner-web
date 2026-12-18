/**
 * Small deterministic pseudo-random number generator (mulberry32).
 * Having our own PRNG keeps planning reproducible for tests and lets the UI
 * expose a "Reset RNG" action with a visible base seed.
 */
export class Rng {
  private state: number;
  private readonly initial: number;
  private draws = 0;

  constructor(seed = 1) {
    this.initial = (seed >>> 0) || 0x9e3779b9;
    this.state = this.initial;
  }

  /** Reset the stream back to the seed it was constructed with. */
  reset(): void {
    this.state = this.initial;
    this.draws = 0;
  }

  get seed(): number {
    return this.initial;
  }

  get drawCount(): number {
    return this.draws;
  }

  /** Uniform 32-bit unsigned integer. */
  nextUint32(): number {
    this.draws++;
    let t = (this.state += 0x6d2b79f5);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return (t ^ (t >>> 14)) >>> 0;
  }

  /** Uniform float in [0, 1). */
  next(): number {
    return this.nextUint32() / 4294967296;
  }

  /** Uniform float in [lo, hi). */
  range(lo: number, hi: number): number {
    return lo + (hi - lo) * this.next();
  }

  /** Uniform integer in [0, n). */
  int(n: number): number {
    return Math.floor(this.next() * n);
  }
}

/** A fresh non-deterministic seed for "Reset RNG". */
export function randomSeed(): number {
  if (typeof globalThis.crypto !== 'undefined' && typeof globalThis.crypto.getRandomValues === 'function') {
    const buf = new Uint32Array(1);
    globalThis.crypto.getRandomValues(buf);
    return buf[0] || 1;
  }
  return (Math.floor(Math.random() * 0xffffffff) >>> 0) || 1;
}
