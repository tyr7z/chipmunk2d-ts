import { type BB, bbExpand, bbNew } from './bb.js';
import { SpatialIndex, type SpatialIndexBBFunc, type SpatialIndexQueryFunc, type SpatialIndexSegmentQueryFunc } from './spatialIndex.js';
import type { HashValue } from './types.js';
import type { Vect } from './vect.js';

interface Bounds {
	min: number;
	max: number;
}

interface TableCell<T> {
	obj: T;
	bounds: Bounds;
}

function boundsOverlap(a: Bounds, b: Bounds): boolean {
	return a.min <= b.max && b.min <= a.max;
}

function bbToBounds(bb: BB): Bounds {
	return { min: bb.l, max: bb.r };
}

/**
 * Single axis sort and sweep broadphase (cpSweep1D). Simple and fast for a moderate number of
 * objects spread out along the x axis.
 */
export class Sweep1D<T extends object> extends SpatialIndex<T> {
	table: TableCell<T>[] = [];

	constructor(bbfunc: SpatialIndexBBFunc<T>, staticIndex: SpatialIndex<T> | null) {
		super(bbfunc, staticIndex);
	}

	private makeTableCell(obj: T): TableCell<T> {
		return { obj, bounds: bbToBounds(this.bbfunc(obj)) };
	}

	count(): number {
		return this.table.length;
	}

	each(func: (obj: T) => void): void {
		const table = this.table;
		for (let i = 0, count = table.length; i < count; i++) func(table[i].obj);
	}

	contains(obj: T, _hashid: HashValue): boolean {
		return this.table.some(cell => cell.obj === obj);
	}

	insert(obj: T, _hashid: HashValue): void {
		this.table.push(this.makeTableCell(obj));
	}

	remove(obj: T, _hashid: HashValue): void {
		const table = this.table;
		const i = table.findIndex(cell => cell.obj === obj);
		if (i < 0) return;

		const last = table.pop() as TableCell<T>;
		if (i < table.length) table[i] = last;
	}

	// Bounds are recomputed by reindexQuery() every step, so these have nothing to do.
	reindexObject(_obj: T, _hashid: HashValue): void {}

	reindex(): void {}

	query<U>(obj: U, bb: BB, func: SpatialIndexQueryFunc<U, T>): void {
		const bounds = bbToBounds(bb);

		const table = this.table;
		for (let i = 0, count = table.length; i < count; i++) {
			const cell = table[i];
			if (boundsOverlap(bounds, cell.bounds) && (obj as unknown) !== cell.obj) func(obj, cell.obj, 0);
		}
	}

	segmentQuery<U>(obj: U, a: Vect, b: Vect, _tExit: number, func: SpatialIndexSegmentQueryFunc<U, T>): void {
		const bb = bbExpand(bbNew(a.x, a.y, a.x, a.y), b);
		const bounds = bbToBounds(bb);

		const table = this.table;
		for (let i = 0, count = table.length; i < count; i++) {
			const cell = table[i];
			if (boundsOverlap(bounds, cell.bounds)) func(obj, cell.obj);
		}
	}

	reindexQuery(func: SpatialIndexQueryFunc<T, T>): void {
		const table = this.table;
		const count = table.length;

		// Update bounds and sort.
		for (let i = 0; i < count; i++) table[i] = this.makeTableCell(table[i].obj);
		// Array.prototype.sort is stable while C's qsort is not, so cells with equal minimums
		// may be visited in a different order than the C library visits them.
		table.sort((a, b) => (a.bounds.min < b.bounds.min ? -1 : a.bounds.min > b.bounds.min ? 1 : 0));

		for (let i = 0; i < count; i++) {
			const cell = table[i];
			const max = cell.bounds.max;

			for (let j = i + 1; j < count && table[j].bounds.min < max; j++) {
				func(cell.obj, table[j].obj, 0);
			}
		}

		// Perform the static query too.
		this.collideStatic(this.staticIndex, func);
	}
}
