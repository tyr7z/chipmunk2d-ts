import type { BB } from './bb.js';
import { hash64FromInt, hash64Mod, hash64MulConst, hash64Xor } from './hash64.js';
import { HashSet, nextPrime } from './hashSet.js';
import { SpatialIndex, type SpatialIndexBBFunc, type SpatialIndexQueryFunc, type SpatialIndexSegmentQueryFunc } from './spatialIndex.js';
import { type HashValue, fabs, fmin } from './types.js';
import { type Vect, vmult } from './vect.js';

interface Handle<T> {
	/** Null once the object was removed; the handle is then dropped from the cells lazily. */
	obj: T | null;
	stamp: number;
}

interface SpaceHashBin<T> {
	handle: Handle<T>;
	next: SpaceHashBin<T> | null;
}

function containsHandle<T>(bin: SpaceHashBin<T> | null, hand: Handle<T>): boolean {
	while (bin) {
		if (bin.handle === hand) return true;
		bin = bin.next;
	}
	return false;
}

// Matches the C hash on 64-bit platforms, where negative cell coordinates wrap to large unsigned values.
function hashFunc(x: number, y: number, n: number): number {
	return hash64Mod(hash64Xor(hash64MulConst(hash64FromInt(x), 1640531513), hash64MulConst(hash64FromInt(y), 2654435789)), n);
}

function floorInt(f: number): number {
	const i = Math.trunc(f);
	return f < 0 && f !== i ? i - 1 : i;
}

function removeOrphanedHandles<T>(head: SpaceHashBin<T> | null): SpaceHashBin<T> | null {
	let prev: SpaceHashBin<T> | null = null;
	let bin = head;
	while (bin) {
		const next = bin.next;
		if (bin.handle.obj === null) {
			if (prev) prev.next = next; else head = next;
		} else {
			prev = bin;
		}
		bin = next;
	}
	return head;
}

/**
 * Spatial hash index (cpSpaceHash). The cell dimensions should roughly match the average size
 * of the objects, and the table size should be ~10 times the number of objects inserted.
 */
export class SpaceHash<T extends object> extends SpatialIndex<T> {
	numcells = 0;
	celldim: number;
	table: (SpaceHashBin<T> | null)[] = [];
	handleSet = new HashSet<T, Handle<T>>(0, (obj, hand) => obj === hand.obj);
	stamp = 1;

	constructor(celldim: number, numcells: number, bbfunc: SpatialIndexBBFunc<T>, staticIndex: SpatialIndex<T> | null) {
		super(bbfunc, staticIndex);
		this.allocTable(nextPrime(numcells));
		this.celldim = celldim;
	}

	private allocTable(numcells: number): void {
		this.numcells = numcells;
		this.table = new Array<SpaceHashBin<T> | null>(numcells).fill(null);
	}

	private clearTable(): void {
		this.table.fill(null);
	}

	private hashHandle(hand: Handle<T>, bb: BB): void {
		const dim = this.celldim;
		const l = floorInt(bb.l / dim);
		const r = floorInt(bb.r / dim);
		const b = floorInt(bb.b / dim);
		const t = floorInt(bb.t / dim);

		const n = this.numcells;
		for (let i = l; i <= r; i++) {
			for (let j = b; j <= t; j++) {
				const idx = hashFunc(i, j, n);
				const bin = this.table[idx];

				// Don't add an object twice to the same cell.
				if (containsHandle(bin, hand)) continue;

				this.table[idx] = { handle: hand, next: bin };
			}
		}
	}

	/** Calls func for each live object in the cell list, returning the list head after orphans are dropped. */
	private queryHelper<U>(head: SpaceHashBin<T> | null, obj: U, func: SpatialIndexQueryFunc<U, T>): SpaceHashBin<T> | null {
		restart: for (;;) {
			for (let bin = head; bin; bin = bin.next) {
				const hand = bin.handle;
				const other = hand.obj;

				if (hand.stamp === this.stamp || (obj as unknown) === other) continue;

				if (other) {
					func(obj, other, 0);
					hand.stamp = this.stamp;
				} else {
					head = removeOrphanedHandles(head);
					continue restart;
				}
			}
			return head;
		}
	}

	private segmentQueryHelper<U>(idx: number, obj: U, func: SpatialIndexSegmentQueryFunc<U, T>): number {
		let t = 1;

		restart: for (;;) {
			for (let bin = this.table[idx]; bin; bin = bin.next) {
				const hand = bin.handle;
				const other = hand.obj;

				if (hand.stamp === this.stamp) continue;

				if (other) {
					t = fmin(t, func(obj, other));
					hand.stamp = this.stamp;
				} else {
					this.table[idx] = removeOrphanedHandles(this.table[idx]);
					continue restart;
				}
			}
			return t;
		}
	}

	count(): number {
		return this.handleSet.count();
	}

	// Handles in the handle set always have a live object; removal takes them out of the set.
	each(func: (obj: T) => void): void {
		this.handleSet.each(hand => func(hand.obj as T));
	}

	contains(obj: T, hashid: HashValue): boolean {
		return this.handleSet.find(hashid, obj) !== null;
	}

	insert(obj: T, hashid: HashValue): void {
		const hand = this.handleSet.insert(hashid, obj, o => ({ obj: o, stamp: 0 }));
		this.hashHandle(hand, this.bbfunc(obj));
	}

	remove(obj: T, hashid: HashValue): void {
		const hand = this.handleSet.remove(hashid, obj);
		if (hand) hand.obj = null;
	}

	reindex(): void {
		this.clearTable();
		this.handleSet.each(hand => this.hashHandle(hand, this.bbfunc(hand.obj as T)));
	}

	reindexObject(obj: T, hashid: HashValue): void {
		const hand = this.handleSet.remove(hashid, obj);
		if (hand) {
			hand.obj = null;
			this.insert(obj, hashid);
		}
	}

	reindexQuery(func: SpatialIndexQueryFunc<T, T>): void {
		this.clearTable();

		this.handleSet.each(hand => {
			const dim = this.celldim;
			const n = this.numcells;

			const obj = hand.obj as T;
			const bb = this.bbfunc(obj);

			const l = floorInt(bb.l / dim);
			const r = floorInt(bb.r / dim);
			const b = floorInt(bb.b / dim);
			const t = floorInt(bb.t / dim);

			for (let i = l; i <= r; i++) {
				for (let j = b; j <= t; j++) {
					const idx = hashFunc(i, j, n);
					let bin = this.table[idx];

					if (containsHandle(bin, hand)) continue;

					bin = this.queryHelper(bin, obj, func);
					this.table[idx] = { handle: hand, next: bin };
				}
			}

			// Increment the stamp for each object hashed.
			this.stamp++;
		});

		this.collideStatic(this.staticIndex, func);
	}

	query<U>(obj: U, bb: BB, func: SpatialIndexQueryFunc<U, T>): void {
		const dim = this.celldim;
		const l = floorInt(bb.l / dim);
		const r = floorInt(bb.r / dim);
		const b = floorInt(bb.b / dim);
		const t = floorInt(bb.t / dim);

		const n = this.numcells;
		for (let i = l; i <= r; i++) {
			for (let j = b; j <= t; j++) {
				const idx = hashFunc(i, j, n);
				this.table[idx] = this.queryHelper(this.table[idx], obj, func);
			}
		}

		// Increment the stamp so objects in multiple cells are only reported once per query.
		this.stamp++;
	}

	// Walks the cells along the segment with a grid traversal (Amanatides and Woo).
	segmentQuery<U>(obj: U, a: Vect, b: Vect, tExit: number, func: SpatialIndexSegmentQueryFunc<U, T>): void {
		a = vmult(a, 1 / this.celldim);
		b = vmult(b, 1 / this.celldim);

		let cellX = floorInt(a.x);
		let cellY = floorInt(a.y);

		let t = 0;

		let xInc: number;
		let yInc: number;
		let tempV: number;
		let tempH: number;

		if (b.x > a.x) {
			xInc = 1;
			tempH = Math.floor(a.x + 1) - a.x;
		} else {
			xInc = -1;
			tempH = a.x - Math.floor(a.x);
		}

		if (b.y > a.y) {
			yInc = 1;
			tempV = Math.floor(a.y + 1) - a.y;
		} else {
			yInc = -1;
			tempV = a.y - Math.floor(a.y);
		}

		// Division by zero is *very* slow on ARM.
		const dx = fabs(b.x - a.x);
		const dy = fabs(b.y - a.y);
		const dtDx = dx !== 0 ? 1 / dx : Infinity;
		const dtDy = dy !== 0 ? 1 / dy : Infinity;

		// Fix NaN when one of the deltas is 0.
		let nextH = tempH !== 0 ? tempH * dtDx : dtDx;
		let nextV = tempV !== 0 ? tempV * dtDy : dtDy;

		const n = this.numcells;
		while (t < tExit) {
			const idx = hashFunc(cellX, cellY, n);
			tExit = fmin(tExit, this.segmentQueryHelper(idx, obj, func));

			if (nextV < nextH) {
				cellY += yInc;
				t = nextV;
				nextV += dtDy;
			} else {
				cellX += xInc;
				t = nextH;
				nextH += dtDx;
			}
		}

		this.stamp++;
	}

	/** Change the cell dimensions and table size of the spatial hash to tune it. */
	resize(celldim: number, numcells: number): void {
		this.clearTable();
		this.celldim = celldim;
		this.allocTable(nextPrime(numcells));
	}
}
