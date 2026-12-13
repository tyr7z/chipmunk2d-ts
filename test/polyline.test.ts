import assert from 'node:assert/strict';
import { describe, it } from 'node:test';

import { areaForPoly } from '../src/chipmunk.js';
import {
	PolylineSet,
	polylineConvexDecomposition,
	polylineIsClosed,
	polylineSimplifyCurves,
	polylineSimplifyVertexes,
	polylineToConvexHull,
} from '../src/polyline.js';
import { fabs, fmin } from '../src/types.js';
import { type Vect, closestPointOnSegment, v, vcross, vdist, vlength, vsub } from '../src/vect.js';

// Counter-clockwise, area 3, with its notch at (1, 1).
const lShape = [v(0, 0), v(2, 0), v(2, 1), v(1, 1), v(1, 2), v(0, 2), v(0, 0)];

function distanceToPolyline(p: Vect, line: readonly Vect[]): number {
	let min = Infinity;
	for (let i = 0; i < line.length - 1; i++) {
		min = fmin(min, vdist(p, closestPointOnSegment(p, line[i], line[i + 1])));
	}
	return min;
}

function assertConvex(loop: readonly Vect[]): void {
	const count = loop.length - 1;
	for (let i = 0; i < count; i++) {
		const a = loop[i];
		const b = loop[(i + 1) % count];
		const c = loop[(i + 2) % count];
		assert.ok(vcross(vsub(b, a), vsub(c, b)) >= 0, `reflex vertex at (${b.x}, ${b.y})`);
	}
}

describe('polylineIsClosed', () => {
	it('needs at least two vertexes with matching ends', () => {
		assert.equal(polylineIsClosed([]), false);
		assert.equal(polylineIsClosed([v(1, 2)]), false);
		assert.equal(polylineIsClosed([v(0, 0), v(1, 0)]), false);
		assert.equal(polylineIsClosed([v(3, 4), v(3, 4)]), true);
		assert.equal(polylineIsClosed([v(0, 0), v(1, 0), v(0, 1), v(0, 0)]), true);
	});
});

describe('polylineSimplifyCurves', () => {
	it('reduces a densely sampled circle to chords within tol of it', () => {
		const circle: Vect[] = [];
		for (let i = 0; i < 360; i++) {
			const angle = (i * Math.PI) / 180;
			circle.push(v(10 * Math.cos(angle), 10 * Math.sin(angle)));
		}
		circle.push(circle[0]);

		const reduced = polylineSimplifyCurves(circle, 0.1);

		// Splits at 180/0, then 90 degree and 45 degree arcs. A 22-23 degree chord sags ~0.19 > tol and
		// an 11-12 degree chord ~0.05 < tol, so each 45 degree arc ends up as 4 chords: 32 + closing vertex.
		assert.equal(reduced.length, 33);
		assert.equal(reduced[0], circle[180]);
		assert.ok(polylineIsClosed(reduced));
		for (const vert of reduced) {
			assert.ok(circle.includes(vert));
			assert.ok(fabs(vlength(vert) - 10) < 1e-12);
		}
		for (const vert of circle) {
			assert.ok(distanceToPolyline(vert, reduced) <= 0.1, `(${vert.x}, ${vert.y}) is off the reduced loop`);
		}
	});

	it('keeps the endpoints of an open polyline and splits only past tol', () => {
		const bump = [v(0, 0), v(1, 0), v(2, 1), v(3, 0), v(4, 0)];

		// (1, 0) and (3, 0) are 1/sqrt(5) ~ 0.447 from the chords through the peak.
		assert.deepEqual(polylineSimplifyCurves(bump, 0.5), [v(0, 0), v(2, 1), v(4, 0)]);
		assert.deepEqual(polylineSimplifyCurves(bump, 0.4), bump);
		assert.deepEqual(polylineSimplifyCurves([v(0, 0), v(1, 0.01), v(2, 0), v(3, 0.01), v(4, 0)], 0.1), [v(0, 0), v(4, 0)]);
	});
});

describe('polylineSimplifyVertexes', () => {
	it('drops collinear vertexes along the sides of a square', () => {
		const square = [v(0, 0), v(1, 0), v(2, 0), v(2, 1), v(2, 2), v(1, 2), v(0, 2), v(0, 1), v(0, 0)];

		assert.deepEqual(polylineSimplifyVertexes(square, 0.01), [v(0, 0), v(2, 0), v(2, 2), v(0, 2), v(0, 0)]);
	});

	it('drops a flat starting vertex only when the polyline is closed', () => {
		const loop = [v(1, 0), v(2, 0), v(2, 2), v(0, 2), v(0, 0), v(1, 0)];

		assert.deepEqual(polylineSimplifyVertexes(loop, 0.01), [v(0, 0), v(2, 0), v(2, 2), v(0, 2), v(0, 0)]);
		assert.deepEqual(polylineSimplifyVertexes(loop.slice(0, -1), 0.01), loop.slice(0, -1));
	});
});

describe('polylineToConvexHull', () => {
	it('wraps a concave L in a closed counter-clockwise hull', () => {
		assert.deepEqual(polylineToConvexHull(lShape, 0), [v(0, 0), v(2, 0), v(2, 1), v(1, 2), v(0, 2), v(0, 0)]);
	});
});

describe('polylineConvexDecomposition', () => {
	it('splits a concave L at its notch into two convex pieces covering it', () => {
		const pieces = polylineConvexDecomposition(lShape, 0.1);

		// The notch at (1, 1) is 1/sqrt(2) deep and its bisector meets the outline at the origin.
		assert.deepEqual(pieces, [
			[v(0, 0), v(1, 1), v(1, 2), v(0, 2), v(0, 0)],
			[v(0, 0), v(2, 0), v(2, 1), v(1, 1), v(0, 0)],
		]);

		let area = 0;
		for (const piece of pieces) {
			assert.ok(polylineIsClosed(piece));
			assertConvex(piece);
			area += areaForPoly(piece, 0);
		}
		assert.equal(area, areaForPoly(lShape, 0));
		assert.equal(area, 3);
	});

	it('keeps a notch shallower than tol as a single hull', () => {
		assert.deepEqual(polylineConvexDecomposition(lShape, 0.8), [polylineToConvexHull(lShape, 0)]);
	});

	it('returns a convex polyline as its own hull', () => {
		const square = [v(0, 0), v(1, 0), v(1, 1), v(0, 1), v(0, 0)];

		assert.deepEqual(polylineConvexDecomposition(square, 0.1), [square]);
	});

	it('rejects open and clockwise polylines', () => {
		assert.throws(() => polylineConvexDecomposition(lShape.slice(0, -1), 0.1), /open polygon/);
		assert.throws(() => polylineConvexDecomposition(lShape.slice().reverse(), 0.1), /Winding is backwards/);
	});
});

describe('PolylineSet.collectSegment', () => {
	const a = v(0, 0);
	const b = v(1, 0);
	const c = v(1, 1);
	const d = v(0, 1);

	it('joins out of order segments into one closed loop', () => {
		const set = new PolylineSet();
		set.collectSegment(a, b);
		set.collectSegment(c, d);
		set.collectSegment(b, c);
		set.collectSegment(d, a);

		assert.deepEqual(set.lines, [[a, b, c, d, a]]);
	});

	it('grows a line at both ends before looping it', () => {
		const set = new PolylineSet();
		set.collectSegment(b, c);
		set.collectSegment(a, b);
		set.collectSegment(c, d);
		set.collectSegment(d, a);

		assert.deepEqual(set.lines, [[a, b, c, d, a]]);
	});

	it('keeps disjoint loops separate', () => {
		const p = v(5, 5);
		const q = v(6, 5);
		const r = v(5, 6);

		const set = new PolylineSet();
		set.collectSegment(c, d);
		set.collectSegment(p, q);
		set.collectSegment(a, b);
		// Joins line 2 onto line 0; the joined line then moves into slot 0.
		set.collectSegment(b, c);
		set.collectSegment(q, r);
		set.collectSegment(d, a);
		set.collectSegment(r, p);

		assert.deepEqual(set.lines, [[a, b, c, d, a], [p, q, r, p]]);
	});
});
