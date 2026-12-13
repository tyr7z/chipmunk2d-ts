import { areaForPoly, convexHull, loopIndexes } from './chipmunk.js';
import { assertSoft, fabs } from './types.js';
import { type Vect, vcross, vdist, vdot, veql, vlerp, vnear, vnormalize, vperp, vrperp, vsub, vzero } from './vect.js';

// A polyline is a plain vertex array. It is looped if the first vertex is equal to the last.

function next(i: number, count: number): number {
	return (i + 1) % count;
}

/** Returns true if the first vertex is equal to the last. */
export function polylineIsClosed(line: readonly Vect[]): boolean {
	return line.length > 1 && veql(line[0], line[line.length - 1]);
}

// The range from start to end wraps around when the polyline is looped.
function isShort(points: readonly Vect[], count: number, start: number, end: number, min: number): boolean {
	let length = 0;
	for (let i = start; i !== end; i = next(i, count)) {
		length += vdist(points[i], points[next(i, count)]);
		if (length > min) return false;
	}

	return true;
}

function sharpness(a: Vect, b: Vect, c: Vect): number {
	return vdot(vnormalize(vsub(a, b)), vnormalize(vsub(c, b)));
}

/**
 * Returns a copy of a polyline simplified by discarding "flat" vertexes.
 * This works well on straight edged or angular shapes, not as well on smooth shapes.
 * tol is the minimum angular difference in radians of a vertex.
 */
export function polylineSimplifyVertexes(line: readonly Vect[], tol: number): Vect[] {
	const reduced = [line[0], line[1]];

	const minSharp = -Math.cos(tol);

	for (let i = 2; i < line.length; i++) {
		const vert = line[i];
		const sharp = sharpness(reduced[reduced.length - 2], reduced[reduced.length - 1], vert);

		if (sharp <= minSharp) {
			reduced[reduced.length - 1] = vert;
		} else {
			reduced.push(vert);
		}
	}

	if (polylineIsClosed(line) && sharpness(reduced[reduced.length - 2], reduced[0], reduced[1]) < minSharp) {
		reduced[0] = reduced[reduced.length - 2];
		reduced.pop();
	}

	return reduced;
}

function douglasPeucker(
	verts: readonly Vect[], reduced: Vect[],
	length: number, start: number, end: number,
	min: number, tol: number,
): void {
	// Adjacent points have nothing between them to keep.
	if ((end - start + length) % length < 2) return;

	const a = verts[start];
	const b = verts[end];

	if (vnear(a, b, min) && isShort(verts, length, start, end, min)) return;

	let max = 0;
	let maxi = start;

	const n = vnormalize(vperp(vsub(b, a)));
	const d = vdot(n, a);

	for (let i = next(start, length); i !== end; i = next(i, length)) {
		const dist = fabs(vdot(n, verts[i]) - d);

		if (dist > max) {
			max = dist;
			maxi = i;
		}
	}

	if (max > tol) {
		douglasPeucker(verts, reduced, length, start, maxi, min, tol);
		reduced.push(verts[maxi]);
		douglasPeucker(verts, reduced, length, maxi, end, min, tol);
	}
}

/**
 * Returns a copy of a polyline simplified by using the Douglas-Peucker algorithm.
 * This works very well on smooth or gently curved shapes, but not well on straight edged or angular shapes.
 * tol is the maximum error: the result is never farther than this from the original polyline.
 */
export function polylineSimplifyCurves(line: readonly Vect[], tol: number): Vect[] {
	const reduced: Vect[] = [];

	const min = tol / 2;

	if (polylineIsClosed(line)) {
		const count = line.length - 1;
		const { start, end } = loopIndexes(line.slice(0, count));

		reduced.push(line[start]);
		douglasPeucker(line, reduced, count, start, end, min, tol);
		reduced.push(line[end]);
		douglasPeucker(line, reduced, count, end, start, min, tol);
		reduced.push(line[start]);
	} else {
		reduced.push(line[0]);
		douglasPeucker(line, reduced, line.length, 0, line.length - 1, min, tol);
		reduced.push(line[line.length - 1]);
	}

	return reduced;
}

/** Polyline sets are collections of polylines, generally built by marchSoft() or marchHard(). */
export class PolylineSet {
	lines: Vect[][] = [];

	/**
	 * Add a line segment to a polyline set.
	 * A segment will either start a new polyline, join two others, or add to or loop an existing polyline.
	 * This is mostly intended to be used as the segment callback of marchSoft() or marchHard().
	 */
	collectSegment(v0: Vect, v1: Vect): void {
		const before = this.findEnds(v0);
		const after = this.findStarts(v1);

		if (before >= 0 && after >= 0) {
			if (before === after) {
				this.lines[before].push(v1);
			} else {
				this.join(before, after);
			}
		} else if (before >= 0) {
			this.lines[before].push(v1);
		} else if (after >= 0) {
			this.lines[after].unshift(v0);
		} else {
			this.lines.push([v0, v1]);
		}
	}

	private findEnds(v: Vect): number {
		const lines = this.lines;

		for (let i = 0; i < lines.length; i++) {
			const line = lines[i];
			if (veql(line[line.length - 1], v)) return i;
		}

		return -1;
	}

	private findStarts(v: Vect): number {
		const lines = this.lines;

		for (let i = 0; i < lines.length; i++) {
			if (veql(lines[i][0], v)) return i;
		}

		return -1;
	}

	// The last line moves into the freed slot, so line indexes are not stable across joins.
	private join(before: number, after: number): void {
		const lbefore = this.lines[before];
		for (const vert of this.lines[after]) lbefore.push(vert);

		this.lines[after] = this.lines[this.lines.length - 1];
		this.lines.pop();
	}
}

/** Get the convex hull of a polyline as a looped polyline. */
export function polylineToConvexHull(line: readonly Vect[], tol: number): Vect[] {
	const { hull } = convexHull(line, tol);
	hull.push(hull[0]);

	return hull;
}

interface Notch {
	i: number;
	d: number;
	v: Vect;
	n: Vect;
}

function findSteiner(verts: readonly Vect[], notch: Notch): number {
	const count = verts.length;
	let min = Infinity;
	let feature = -1;

	for (let i = 1; i < count - 1; i++) {
		const index = (notch.i + i) % count;

		const segA = verts[index];
		const segB = verts[next(index, count)];

		const thingA = vcross(notch.n, vsub(segA, notch.v));
		const thingB = vcross(notch.n, vsub(segB, notch.v));
		if (thingA * thingB <= 0) {
			const t = thingA / (thingA - thingB);
			const dist = vdot(notch.n, vsub(vlerp(segA, segB, t), notch.v));

			if (dist >= 0 && dist <= min) {
				min = dist;
				feature = index + t;
			}
		}
	}

	return feature;
}

function deepestNotch(verts: readonly Vect[], hullVerts: readonly Vect[], first: number): Notch {
	const count = verts.length;
	const hullCount = hullVerts.length;
	const notch: Notch = { i: 0, d: 0, v: vzero, n: vzero };
	let j = next(first, count);

	for (let i = 0; i < hullCount; i++) {
		const a = hullVerts[i];
		const b = hullVerts[next(i, hullCount)];

		const n = vnormalize(vrperp(vsub(a, b)));
		const d = vdot(n, a);

		let vert = verts[j];
		while (!veql(vert, b)) {
			const depth = vdot(n, vert) - d;

			if (depth > notch.d) {
				notch.d = depth;
				notch.i = j;
				notch.v = vert;
				notch.n = n;
			}

			j = next(j, count);
			vert = verts[j];
		}

		j = next(j, count);
	}

	return notch;
}

function approximateConcaveDecomposition(verts: readonly Vect[], tol: number, set: Vect[][]): void {
	const count = verts.length;
	const { hull: hullVerts, first } = convexHull(verts, 0);
	const hullCount = hullVerts.length;

	if (hullCount !== count) {
		const notch = deepestNotch(verts, hullVerts, first);

		if (notch.d > tol) {
			const steinerIt = findSteiner(verts, notch);

			if (steinerIt >= 0) {
				const steinerI = Math.trunc(steinerIt);
				// steinerIt reaches count when the last segment's t rounds to 1. The C reads verts[count]
				// there, which at the top level is the closing vertex, equal to verts[0].
				const steiner = vlerp(verts[steinerI % count], verts[next(steinerI, count)], steinerIt - steinerI);

				// Vertex counts not including the steiner point.
				const sub1Count = (steinerI - notch.i + count) % count + 1;
				const sub2Count = count - (steinerI - notch.i + count) % count;

				const sub1: Vect[] = [];
				for (let i = 0; i < sub1Count; i++) sub1.push(verts[(notch.i + i) % count]);
				sub1.push(steiner);
				approximateConcaveDecomposition(sub1, tol, set);

				const sub2: Vect[] = [];
				for (let i = 0; i < sub2Count; i++) sub2.push(verts[(steinerI + 1 + i) % count]);
				sub2.push(steiner);
				approximateConcaveDecomposition(sub2, tol, set);

				return;
			}
		}
	}

	hullVerts.push(hullVerts[0]);
	set.push(hullVerts);
}

/**
 * Get an approximate convex decomposition from a polyline.
 * Returns convex hulls that match the original shape to within tol.
 * If the input is a self intersecting polygon, the output might end up overly simplified.
 */
export function polylineConvexDecomposition(line: readonly Vect[], tol: number): Vect[][] {
	assertSoft(polylineIsClosed(line), 'Cannot decompose an open polygon.');
	assertSoft(areaForPoly(line, 0) >= 0, 'Winding is backwards. (Are you passing a hole?)');

	const set: Vect[][] = [];
	approximateConcaveDecomposition(line.slice(0, line.length - 1), tol, set);

	return set;
}
