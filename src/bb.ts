import { fabs, fclamp, fmax, fmin } from './types.js';
import { type Vect, v, vlerp, vsub } from './vect.js';

/** Chipmunk's axis-aligned 2D bounding box type. (left, bottom, right, top) */
export interface BB {
	readonly l: number;
	readonly b: number;
	readonly r: number;
	readonly t: number;
}

export function bbNew(l: number, b: number, r: number, t: number): BB {
	return { l, b, r, t };
}

/** Constructs a BB centered on a point with the given extents (half sizes). */
export function bbNewForExtents(c: Vect, hw: number, hh: number): BB {
	return bbNew(c.x - hw, c.y - hh, c.x + hw, c.y + hh);
}

/** Constructs a BB for a circle with the given position and radius. */
export function bbNewForCircle(p: Vect, r: number): BB {
	return bbNewForExtents(p, r, r);
}

export function bbIntersects(a: BB, b: BB): boolean {
	return a.l <= b.r && b.l <= a.r && a.b <= b.t && b.b <= a.t;
}

/** Returns true if other lies completely within bb. */
export function bbContainsBB(bb: BB, other: BB): boolean {
	return bb.l <= other.l && bb.r >= other.r && bb.b <= other.b && bb.t >= other.t;
}

export function bbContainsVect(bb: BB, p: Vect): boolean {
	return bb.l <= p.x && bb.r >= p.x && bb.b <= p.y && bb.t >= p.y;
}

/** Returns a bounding box that holds both bounding boxes. */
export function bbMerge(a: BB, b: BB): BB {
	return bbNew(fmin(a.l, b.l), fmin(a.b, b.b), fmax(a.r, b.r), fmax(a.t, b.t));
}

/** Returns a bounding box that holds both bb and p. */
export function bbExpand(bb: BB, p: Vect): BB {
	return bbNew(fmin(bb.l, p.x), fmin(bb.b, p.y), fmax(bb.r, p.x), fmax(bb.t, p.y));
}

export function bbCenter(bb: BB): Vect {
	return vlerp(v(bb.l, bb.b), v(bb.r, bb.t), 0.5);
}

export function bbArea(bb: BB): number {
	return (bb.r - bb.l) * (bb.t - bb.b);
}

/** Merges a and b and returns the area of the merged bounding box. */
export function bbMergedArea(a: BB, b: BB): number {
	return (fmax(a.r, b.r) - fmin(a.l, b.l)) * (fmax(a.t, b.t) - fmin(a.b, b.b));
}

/** Returns the fraction along the segment ab where bb is first hit, or Infinity if it misses. */
export function bbSegmentQuery(bb: BB, a: Vect, b: Vect): number {
	const delta = vsub(b, a);
	let tmin = -Infinity;
	let tmax = Infinity;

	if (delta.x === 0) {
		if (a.x < bb.l || bb.r < a.x) return Infinity;
	} else {
		const t1 = (bb.l - a.x) / delta.x;
		const t2 = (bb.r - a.x) / delta.x;
		tmin = fmax(tmin, fmin(t1, t2));
		tmax = fmin(tmax, fmax(t1, t2));
	}

	if (delta.y === 0) {
		if (a.y < bb.b || bb.t < a.y) return Infinity;
	} else {
		const t1 = (bb.b - a.y) / delta.y;
		const t2 = (bb.t - a.y) / delta.y;
		tmin = fmax(tmin, fmin(t1, t2));
		tmax = fmin(tmax, fmax(t1, t2));
	}

	if (tmin <= tmax && 0 <= tmax && tmin <= 1) {
		return fmax(tmin, 0);
	}
	return Infinity;
}

export function bbIntersectsSegment(bb: BB, a: Vect, b: Vect): boolean {
	return bbSegmentQuery(bb, a, b) !== Infinity;
}

export function bbClampVect(bb: BB, p: Vect): Vect {
	return v(fclamp(p.x, bb.l, bb.r), fclamp(p.y, bb.b, bb.t));
}

/** Wrap a vector to a bounding box. */
export function bbWrapVect(bb: BB, p: Vect): Vect {
	const dx = fabs(bb.r - bb.l);
	const modx = (p.x - bb.l) % dx;
	const x = modx > 0 ? modx : modx + dx;

	const dy = fabs(bb.t - bb.b);
	const mody = (p.y - bb.b) % dy;
	const y = mody > 0 ? mody : mody + dy;

	return v(x + bb.l, y + bb.b);
}

export function bbOffset(bb: BB, p: Vect): BB {
	return bbNew(bb.l + p.x, bb.b + p.y, bb.r + p.x, bb.t + p.y);
}
