// Unsigned 64-bit hash arithmetic (cpHashValue on 64-bit platforms). Contact hashes and spatial
// hash cell indexes must collide exactly when the C ones do, and their products overflow 2^53,
// so values are kept as two 32-bit halves.

export interface Hash64 {
	readonly hi: number;
	readonly lo: number;
}

export const HASH_ZERO: Hash64 = Object.freeze({ hi: 0, lo: 0 });

const TWO_32 = 4294967296;

/** A 32-bit integer widened to 64 bits the way C converts an int to uintptr_t (sign extending). */
export function hash64FromInt(n: number): Hash64 {
	return { hi: n < 0 ? 0xffffffff : 0, lo: n >>> 0 };
}

/** x * c modulo 2^64 for an unsigned 32-bit constant c. */
export function hash64MulConst(x: Hash64, c: number): Hash64 {
	const lo = Math.imul(x.lo, c) >>> 0;

	// High word of x.lo*c assembled from 16-bit halves of c so every partial product is exact.
	const p1 = x.lo * (c & 0xffff);
	const p2 = x.lo * (c >>> 16);
	const s = (p2 % 65536) * 65536 + p1;
	const carry = Math.floor(p2 / 65536) + Math.floor(s / TWO_32);

	const hi = (Math.imul(x.hi, c) + carry) >>> 0;
	return { hi, lo };
}

export function hash64Xor(a: Hash64, b: Hash64): Hash64 {
	return { hi: (a.hi ^ b.hi) >>> 0, lo: (a.lo ^ b.lo) >>> 0 };
}

/** x modulo n for a positive n below 2^31. */
export function hash64Mod(x: Hash64, n: number): number {
	// hi*2^32 mod n, folded in two 16-bit shifts so the products stay below 2^53.
	const hiMod = ((x.hi % n) * 65536 % n) * 65536 % n;
	return (hiMod + x.lo % n) % n;
}

export function hash64Eql(a: Hash64, b: Hash64): boolean {
	return a.hi === b.hi && a.lo === b.lo;
}

const HASH_COEF = 3344921057;

/** CP_HASH_PAIR: symmetric hash of two hash values. */
export function hashPair(a: Hash64, b: Hash64): Hash64 {
	return hash64Xor(hash64MulConst(a, HASH_COEF), hash64MulConst(b, HASH_COEF));
}
