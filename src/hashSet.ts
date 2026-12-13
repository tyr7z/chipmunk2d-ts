import { assertHard } from './types.js';

// Table sizes approximately double. Matching the C table keeps iteration order, and with it the
// order collision pairs are reported in, identical to the reference implementation.
const primes = [
	5, 13, 23, 47, 97, 193, 389, 769, 1543, 3079, 6151, 12289, 24593, 49157, 98317, 196613,
	393241, 786433, 1572869, 3145739, 6291469, 12582917, 25165843, 50331653, 100663319,
	201326611, 402653189, 805306457, 1610612741,
];

export function nextPrime(n: number): number {
	let i = 0;
	while (n > primes[i]) {
		i++;
		assertHard(i < primes.length, 'Tried to resize a hash table to a size greater than 1610612741 O_o');
	}
	return primes[i];
}

interface HashSetBin<T> {
	elt: T;
	hash: number;
	next: HashSetBin<T> | null;
}

/**
 * Chained hash set (cpHashSet). Elements are looked up by a numeric hash plus a key that the
 * equality function compares against stored elements. New bins go to the head of their chain.
 */
export class HashSet<K, T> {
	private entries = 0;
	private size: number;
	private table: (HashSetBin<T> | null)[];

	constructor(size: number, private readonly eql: (key: K, elt: T) => boolean) {
		this.size = nextPrime(size);
		this.table = new Array<HashSetBin<T> | null>(this.size).fill(null);
	}

	count(): number {
		return this.entries;
	}

	private resize(): void {
		const newSize = nextPrime(this.size + 1);
		const newTable = new Array<HashSetBin<T> | null>(newSize).fill(null);

		for (let i = 0; i < this.size; i++) {
			let bin = this.table[i];
			while (bin) {
				const next = bin.next;
				const idx = bin.hash % newSize;
				bin.next = newTable[idx];
				newTable[idx] = bin;
				bin = next;
			}
		}

		this.table = newTable;
		this.size = newSize;
	}

	/** Returns the element matching key, creating and inserting it with create() if there is none. */
	insert(hash: number, key: K, create: (key: K) => T): T {
		const idx = hash % this.size;

		let bin = this.table[idx];
		while (bin && !this.eql(key, bin.elt)) bin = bin.next;

		if (!bin) {
			bin = { elt: create(key), hash, next: this.table[idx] };
			this.table[idx] = bin;

			this.entries++;
			if (this.entries >= this.size) this.resize();
		}

		return bin.elt;
	}

	/** Removes and returns the element matching key, or null if there is none. */
	remove(hash: number, key: K): T | null {
		const idx = hash % this.size;

		let prev: HashSetBin<T> | null = null;
		let bin = this.table[idx];
		while (bin && !this.eql(key, bin.elt)) {
			prev = bin;
			bin = bin.next;
		}

		if (!bin) return null;

		if (prev) {
			prev.next = bin.next;
		} else {
			this.table[idx] = bin.next;
		}
		this.entries--;
		return bin.elt;
	}

	find(hash: number, key: K): T | null {
		const idx = hash % this.size;
		let bin = this.table[idx];
		while (bin && !this.eql(key, bin.elt)) bin = bin.next;
		return bin ? bin.elt : null;
	}

	each(func: (elt: T) => void): void {
		for (let i = 0; i < this.size; i++) {
			let bin = this.table[i];
			while (bin) {
				const next = bin.next;
				func(bin.elt);
				bin = next;
			}
		}
	}

	/** Keeps the elements func returns true for and removes the rest. */
	filter(func: (elt: T) => boolean): void {
		for (let i = 0; i < this.size; i++) {
			let prev: HashSetBin<T> | null = null;
			let bin = this.table[i];
			while (bin) {
				const next = bin.next;
				if (func(bin.elt)) {
					prev = bin;
				} else if (prev) {
					prev.next = next;
					this.entries--;
				} else {
					this.table[i] = next;
					this.entries--;
				}
				bin = next;
			}
		}
	}
}
