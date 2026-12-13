import assert from 'node:assert/strict';
import { existsSync, readFileSync } from 'node:fs';
import { test } from 'node:test';
import { runScenes } from './reference/scenes.js';

// expected.txt and math.log are produced by test/reference/build.ps1 from the C library.
const expectedPath = new URL('../../test/reference/expected.txt', import.meta.url);
const mathLogPath = new URL('../../test/reference/math.log', import.meta.url);

type Token = string | number;

function parseToken(token: string): Token {
	if (token === 'inf') return Infinity;
	if (token === '-inf') return -Infinity;
	return /^[-+0-9.eE]+$/.test(token) ? Number(token) : token;
}

function readExpected(): Token[][] {
	return readFileSync(expectedPath, 'utf8').trim().split(/\r?\n/).map(line => line.trim().split(/\s+/).map(parseToken));
}

function compare(expected: Token[][], actual: Token[][], tolerance: number): void {
	assert.equal(actual.length, expected.length, 'line count');

	for (let i = 0; i < expected.length; i++) {
		const e = expected[i];
		const a = actual[i];
		const where = `line ${i + 1}: ${e.slice(0, 6).join(' ')}`;
		assert.equal(a.length, e.length, `${where}: token count`);

		for (let k = 0; k < e.length; k++) {
			const ek = e[k];
			const ak = a[k];
			if (typeof ek === 'number' && typeof ak === 'number' && tolerance > 0) {
				const error = Math.abs(ek - ak) / Math.max(1, Math.abs(ek));
				assert.ok(error <= tolerance, `${where}: token ${k} is ${ak}, expected ${ek}`);
			} else {
				assert.equal(ak, ek, `${where}: token ${k}`);
			}
		}
	}
}

test('reference scenes match the C library', () => {
	// V8's sin/cos/pow/exp may differ from the C runtime's in the last bit, and the stacking
	// scenes amplify that over 600 steps. Every label, count and flag still has to match exactly.
	compare(readExpected(), runScenes(), 1e-5);
});

test('reference scenes are bit-identical to the C library given its math results', { skip: !existsSync(mathLogPath) && 'math.log not generated; run test/reference/build.ps1' }, () => {
	const f64 = new Float64Array(1);
	const u64 = new BigUint64Array(f64.buffer);
	const hex = (x: number): string => {
		f64[0] = x;
		return u64[0].toString(16).padStart(16, '0');
	};

	const results = new Map<string, number>();
	for (const line of readFileSync(mathLogPath, 'utf8').split('\n')) {
		if (!line) continue;
		const [name, a, b, result] = line.trim().split(' ');
		u64[0] = BigInt(`0x${result}`);
		results.set(name + a + b, f64[0]);
	}

	const originals = { cos: Math.cos, sin: Math.sin, pow: Math.pow, exp: Math.exp, acos: Math.acos, atan2: Math.atan2 };
	const misses: string[] = [];
	const replay = (key: string, original: (...args: number[]) => number) => (...args: number[]): number => {
		const lookup = key + hex(args[0]) + (args.length > 1 ? hex(args[1]) : '0000000000000000');
		const result = results.get(lookup);
		if (result !== undefined) return result;
		misses.push(lookup);
		return original(...args);
	};

	Math.cos = replay('c', originals.cos);
	Math.sin = replay('s', originals.sin);
	Math.pow = replay('p', originals.pow);
	Math.exp = replay('e', originals.exp);
	Math.acos = replay('o', originals.acos);
	Math.atan2 = replay('a', originals.atan2);
	try {
		const actual = runScenes().map(tokens => tokens.map(token => (typeof token === 'number' ? String(token) : token)));
		const expected = readExpected().map(tokens => tokens.map(token => (typeof token === 'number' ? String(token) : token)));
		compare(expected, actual, 0);
	} finally {
		Object.assign(Math, originals);
	}

	assert.deepEqual(misses, [], 'every transcendental call should have the same arguments as in the C library');
});
