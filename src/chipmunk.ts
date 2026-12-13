import type { BB } from './bb.js';
import { fabs } from './types.js';
import { type Vect, v, vadd, vcross, vdist, vdot, vlength, vlengthsq, vlerp, vmult, vsub, vzero } from './vect.js';

/** Version of the Chipmunk2D C library this port tracks. */
export const versionString = '7.0.3';

/**
 * Moment of inertia for a circle.
 * r1 and r2 are the inner and outer diameters. A solid circle has an inner diameter of 0.
 */
export function momentForCircle(m: number, r1: number, r2: number, offset: Vect): number {
	return m * (0.5 * (r1 * r1 + r2 * r2) + vlengthsq(offset));
}

/**
 * Area of a hollow circle.
 * r1 and r2 are the inner and outer diameters. A solid circle has an inner diameter of 0.
 */
export function areaForCircle(r1: number, r2: number): number {
	return Math.PI * fabs(r1 * r1 - r2 * r2);
}

/** Moment of inertia for a line segment. Beveling radius is approximated as a box. */
export function momentForSegment(m: number, a: Vect, b: Vect, r: number): number {
	const offset = vlerp(a, b, 0.5);
	const length = vdist(b, a) + 2 * r;
	return m * ((length * length + 4 * r * r) / 12 + vlengthsq(offset));
}

/** Area of a fattened (capsule shaped) line segment. */
export function areaForSegment(a: Vect, b: Vect, r: number): number {
	return r * (Math.PI * r + 2 * vdist(a, b));
}

/**
 * Moment of inertia for a solid polygon shape assuming its center of gravity is at its centroid.
 * The offset is added to each vertex. The radius is not accounted for.
 */
export function momentForPoly(m: number, verts: readonly Vect[], offset: Vect, _r: number): number {
	const count = verts.length;
	if (count === 2) return momentForSegment(m, verts[0], verts[1], 0);

	let sum1 = 0;
	let sum2 = 0;
	for (let i = 0; i < count; i++) {
		const v1 = vadd(verts[i], offset);
		const v2 = vadd(verts[(i + 1) % count], offset);

		const a = vcross(v2, v1);
		const b = vdot(v1, v1) + vdot(v1, v2) + vdot(v2, v2);

		sum1 += a * b;
		sum2 += a;
	}

	return (m * sum1) / (6 * sum2);
}

/**
 * Signed area of a polygon. A clockwise winding gives positive area.
 * This is probably backwards from what you expect, but matches Chipmunk's winding for poly shapes.
 */
export function areaForPoly(verts: readonly Vect[], r: number): number {
	const count = verts.length;
	let area = 0;
	let perimeter = 0;
	for (let i = 0; i < count; i++) {
		const v1 = verts[i];
		const v2 = verts[(i + 1) % count];

		area += vcross(v1, v2);
		perimeter += vdist(v1, v2);
	}

	return r * (Math.PI * fabs(r) + perimeter) + area / 2;
}

/** Natural centroid of a polygon. */
export function centroidForPoly(verts: readonly Vect[]): Vect {
	const count = verts.length;
	let sum = 0;
	let vsum = vzero;

	for (let i = 0; i < count; i++) {
		const v1 = verts[i];
		const v2 = verts[(i + 1) % count];
		const cross = vcross(v1, v2);

		sum += cross;
		vsum = vadd(vsum, vmult(vadd(v1, v2), cross));
	}

	return vmult(vsum, 1 / (3 * sum));
}

/** Moment of inertia for a solid box centered on the body. */
export function momentForBox(m: number, width: number, height: number): number {
	return m * (width * width + height * height) / 12;
}

/** Moment of inertia for a solid box. */
export function momentForBox2(m: number, box: BB): number {
	const width = box.r - box.l;
	const height = box.t - box.b;
	const offset = vmult(v(box.l + box.r, box.b + box.t), 0.5);

	// NaN when offset is 0 and m is Infinity.
	return momentForBox(m, width, height) + m * vlengthsq(offset);
}

/** Indexes of the lowest-leftmost and highest-rightmost vertexes. */
export function loopIndexes(verts: readonly Vect[]): { start: number; end: number } {
	let start = 0;
	let end = 0;
	let min = verts[0];
	let max = min;

	for (let i = 1; i < verts.length; i++) {
		const p = verts[i];

		if (p.x < min.x || (p.x === min.x && p.y < min.y)) {
			min = p;
			start = i;
		} else if (p.x > max.x || (p.x === max.x && p.y > max.y)) {
			max = p;
			end = i;
		}
	}

	return { start, end };
}

function swap(verts: Vect[], i: number, j: number): void {
	const tmp = verts[i];
	verts[i] = verts[j];
	verts[j] = tmp;
}

// The QuickHull helpers address sub-ranges of one shared buffer through offsets, the way the
// C code uses pointer arithmetic; the result range trails the vertex range it consumes.
function qhullPartition(verts: Vect[], offset: number, count: number, a: Vect, b: Vect, tol: number): number {
	if (count === 0) return 0;

	let max = 0;
	let pivot = 0;

	const delta = vsub(b, a);
	const valueTol = tol * vlength(delta);

	let head = 0;
	for (let tail = count - 1; head <= tail;) {
		const value = vcross(vsub(verts[offset + head], a), delta);
		if (value > valueTol) {
			if (value > max) {
				max = value;
				pivot = head;
			}
			head++;
		} else {
			swap(verts, offset + head, offset + tail);
			tail--;
		}
	}

	if (pivot !== 0) swap(verts, offset, offset + pivot);
	return head;
}

function qhullReduce(
	tol: number,
	verts: Vect[], vertsOffset: number, count: number,
	a: Vect, pivot: Vect, b: Vect,
	result: Vect[], resultOffset: number,
): number {
	if (count < 0) return 0;
	if (count === 0) {
		result[resultOffset] = pivot;
		return 1;
	}

	const leftCount = qhullPartition(verts, vertsOffset, count, a, pivot, tol);
	let index = qhullReduce(tol, verts, vertsOffset + 1, leftCount - 1, a, verts[vertsOffset], pivot, result, resultOffset);

	result[resultOffset + index++] = pivot;

	const rightCount = qhullPartition(verts, vertsOffset + leftCount, count - leftCount, pivot, b, tol);
	return index + qhullReduce(
		tol, verts, vertsOffset + leftCount + 1, rightCount - 1,
		pivot, verts[vertsOffset + leftCount], b, result, resultOffset + index,
	);
}

/**
 * Convex hull of a set of points, wound counter-clockwise.
 * first is the input index of the hull's first vertex (verts[first] equals hull[0]).
 * tol is the allowed amount to shrink the hull when simplifying it; 0 creates an exact hull.
 */
export function convexHull(verts: readonly Vect[], tol: number): { hull: Vect[]; first: number } {
	const result = verts.slice();

	const { start, end } = loopIndexes(verts);
	if (start === end) {
		// Degenerate case, all points are the same.
		return { hull: result.slice(0, 1), first: 0 };
	}

	swap(result, 0, start);
	swap(result, 1, end === 0 ? start : end);

	const a = result[0];
	const b = result[1];

	const count = qhullReduce(tol, result, 2, verts.length - 2, a, b, a, result, 1) + 1;
	result.length = count;
	return { hull: result, first: start };
}
