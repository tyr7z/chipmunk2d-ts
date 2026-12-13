import assert from 'node:assert/strict';
import { describe, test } from 'node:test';
import { type Hash64, hash64FromInt, hash64Mod, hash64MulConst, hashPair } from '../src/hash64.js';
import { HashSet } from '../src/hashSet.js';

const MASK = (1n << 64n) - 1n;

function toBig(h: Hash64): bigint {
	return (BigInt(h.hi) << 32n) | BigInt(h.lo);
}

function fromBig(x: bigint): Hash64 {
	return { hi: Number((x >> 32n) & 0xffffffffn), lo: Number(x & 0xffffffffn) };
}

// Deterministic 32-bit LCG so failures reproduce.
function lcg(seed: number): () => number {
	let state = seed >>> 0;
	return () => {
		state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
		return state;
	};
}

describe('hash64', () => {
	const next = lcg(42);
	const samples: Hash64[] = [{ hi: 0, lo: 0 }, { hi: 0xffffffff, lo: 0xffffffff }, { hi: 0, lo: 7 }];
	for (let i = 0; i < 200; i++) samples.push({ hi: next(), lo: next() });

	test('multiplication by a constant wraps modulo 2^64 like C', () => {
		for (const c of [3344921057, 1640531513, 2654435789]) {
			for (const x of samples) {
				assert.equal(toBig(hash64MulConst(x, c)), (toBig(x) * BigInt(c)) & MASK);
			}
		}
	});

	test('hashPair matches CP_HASH_PAIR on 64-bit values', () => {
		for (let i = 0; i + 1 < samples.length; i++) {
			const a = toBig(samples[i]);
			const b = toBig(samples[i + 1]);
			const expected = ((a * 3344921057n) & MASK) ^ ((b * 3344921057n) & MASK);
			assert.equal(toBig(hashPair(samples[i], samples[i + 1])), expected);
		}
	});

	test('hashPair is symmetric, so a shape id and a vertex index can collide as in C', () => {
		assert.deepEqual(hashPair(hash64FromInt(3), hash64FromInt(5)), hashPair(hash64FromInt(5), hash64FromInt(3)));
	});

	test('modulo matches unsigned 64-bit modulo', () => {
		for (const n of [5, 13, 999, 1009, 1610612741]) {
			for (const x of samples) assert.equal(hash64Mod(x, n), Number(toBig(x) % BigInt(n)));
		}
	});

	test('negative ints sign extend like a C cast to uintptr_t', () => {
		assert.equal(toBig(hash64FromInt(-1)), MASK);
		assert.equal(toBig(hash64FromInt(-12)), MASK - 11n);
		assert.deepEqual(hash64FromInt(12), fromBig(12n));
	});
});

describe('HashSet', () => {
	interface Entry {
		key: number;
		value: string;
	}

	const make = () => new HashSet<number, Entry>(0, (key, entry) => key === entry.key);

	test('inserts, finds and removes across resizes', () => {
		const set = make();
		for (let i = 0; i < 500; i++) set.insert(i * 7, i, key => ({ key, value: `v${key}` }));
		assert.equal(set.count(), 500);

		assert.equal(set.find(49 * 7, 49)?.value, 'v49');
		assert.equal(set.find(3, 1000), null);

		assert.equal(set.remove(49 * 7, 49)?.value, 'v49');
		assert.equal(set.remove(49 * 7, 49), null);
		assert.equal(set.find(49 * 7, 49), null);
		assert.equal(set.count(), 499);
	});

	test('insert returns the existing element instead of creating a second one', () => {
		const set = make();
		const first = set.insert(1, 1, key => ({ key, value: 'first' }));
		const second = set.insert(1, 1, key => ({ key, value: 'second' }));
		assert.equal(second, first);
		assert.equal(set.count(), 1);
	});

	test('filter keeps exactly the elements the predicate accepts', () => {
		const set = make();
		for (let i = 0; i < 100; i++) set.insert(i, i, key => ({ key, value: '' }));
		set.filter(entry => entry.key % 3 === 0);

		const kept: number[] = [];
		set.each(entry => kept.push(entry.key));
		assert.deepEqual(kept.sort((a, b) => a - b), Array.from({ length: 34 }, (_, i) => i * 3));
		assert.equal(set.count(), 34);
	});
});
