import { bbCenter } from './bb.js';
import { HASH_ZERO, type Hash64, hash64FromInt, hashPair } from './hash64.js';
import type { PolyShape, SplittingPlane } from './polyShape.js';
import { type CircleShape, type SegmentShape, type Shape, ShapeType } from './shape.js';
import { CPFLOAT_MIN, type CollisionID, assertHard, assertSoft, assertWarn, fclamp, fclamp01, fmax } from './types.js';
import {
	type Vect, v, vadd, vcross, vdot, veql, vlength, vlengthsq, vlerp, vmult, vneg, vnormalize, vperp, vrotate, vrperp, vsub, vzero,
} from './vect.js';

const MAX_GJK_ITERATIONS = 30;
const MAX_EPA_ITERATIONS = 30;
const WARN_GJK_ITERATIONS = 20;
const WARN_EPA_ITERATIONS = 20;

export const MAX_CONTACTS_PER_ARBITER = 2;

/** A contact point between two shapes plus the solver state that persists between steps. */
export class Contact {
	nMass = 0;
	tMass = 0;
	bounce = 0;

	jnAcc = 0;
	jtAcc = 0;
	jBias = 0;
	bias = 0;

	/**
	 * r1 and r2 are absolute contact positions when produced by collide(), and offsets from
	 * the bodies' centers of gravity once the arbiter has been updated.
	 */
	constructor(public r1: Vect, public r2: Vect, public hash: Hash64) {}
}

export interface CollisionInfo {
	a: Shape;
	b: Shape;
	id: CollisionID;
	n: Vect;
	contacts: Contact[];
}

function pushContact(info: CollisionInfo, p1: Vect, p2: Vect, hash: Hash64): void {
	assertSoft(info.contacts.length <= MAX_CONTACTS_PER_ARBITER, 'Internal error: Tried to push too many contacts.');
	info.contacts.push(new Contact(p1, p2, hash));
}

// Support points are the maximal points on a shape's perimeter along a certain axis.
// GJK and EPA use them to iteratively sample the surface of the shapes' minkowski difference.

function polySupportPointIndex(count: number, planes: readonly SplittingPlane[], n: Vect): number {
	let max = -Infinity;
	let index = 0;

	for (let i = 0; i < count; i++) {
		const d = vdot(planes[i].v0, n);
		if (d > max) {
			max = d;
			index = i;
		}
	}

	return index;
}

interface SupportPoint {
	p: Vect;
	// Index of the point so it can be cheaply looked up as a starting point for the next frame.
	index: CollisionID;
}

type SupportPointFunc = (shape: Shape, n: Vect) => SupportPoint;

function circleSupportPoint(shape: Shape): SupportPoint {
	return { p: (shape as CircleShape).tc, index: 0 };
}

function segmentSupportPoint(shape: Shape, n: Vect): SupportPoint {
	const seg = shape as SegmentShape;
	if (vdot(seg.ta, n) > vdot(seg.tb, n)) {
		return { p: seg.ta, index: 0 };
	}
	return { p: seg.tb, index: 1 };
}

function polySupportPoint(shape: Shape, n: Vect): SupportPoint {
	const poly = shape as PolyShape;
	const i = polySupportPointIndex(poly.count, poly.planes, n);
	return { p: poly.planes[i].v0, index: i };
}

/** A point on the surface of two shapes' minkowski difference. */
interface MinkowskiPoint {
	// The two original support points.
	a: Vect;
	b: Vect;
	// b - a
	ab: Vect;
	// Concatenation of the two support point indexes.
	id: CollisionID;
}

function minkowskiPointNew(a: SupportPoint, b: SupportPoint): MinkowskiPoint {
	return { a: a.p, b: b.p, ab: vsub(b.p, a.p), id: ((a.index & 0xff) << 8 | (b.index & 0xff)) >>> 0 };
}

interface SupportContext {
	shape1: Shape;
	shape2: Shape;
	func1: SupportPointFunc;
	func2: SupportPointFunc;
}

/** The maximal point on the minkowski difference of two shapes along a particular axis. */
function support(ctx: SupportContext, n: Vect): MinkowskiPoint {
	const a = ctx.func1(ctx.shape1, vneg(n));
	const b = ctx.func2(ctx.shape2, n);
	return minkowskiPointNew(a, b);
}

interface EdgePoint {
	p: Vect;
	hash: Hash64;
}

/** Edges of a polygon or segment shape that are in contact. */
interface Edge {
	a: EdgePoint;
	b: EdgePoint;
	r: number;
	n: Vect;
}

function supportEdgeForPoly(poly: PolyShape, n: Vect): Edge {
	const count = poly.count;
	const i1 = polySupportPointIndex(poly.count, poly.planes, n);

	const i0 = (i1 - 1 + count) % count;
	const i2 = (i1 + 1) % count;

	const planes = poly.planes;
	const hashid = hash64FromInt(poly.hashid);
	if (vdot(n, planes[i1].n) > vdot(n, planes[i2].n)) {
		return {
			a: { p: planes[i0].v0, hash: hashPair(hashid, hash64FromInt(i0)) },
			b: { p: planes[i1].v0, hash: hashPair(hashid, hash64FromInt(i1)) },
			r: poly.r,
			n: planes[i1].n,
		};
	}
	return {
		a: { p: planes[i1].v0, hash: hashPair(hashid, hash64FromInt(i1)) },
		b: { p: planes[i2].v0, hash: hashPair(hashid, hash64FromInt(i2)) },
		r: poly.r,
		n: planes[i2].n,
	};
}

function supportEdgeForSegment(seg: SegmentShape, n: Vect): Edge {
	const hashid = hash64FromInt(seg.hashid);
	if (vdot(seg.tn, n) > 0) {
		return {
			a: { p: seg.ta, hash: hashPair(hashid, hash64FromInt(0)) },
			b: { p: seg.tb, hash: hashPair(hashid, hash64FromInt(1)) },
			r: seg.r,
			n: seg.tn,
		};
	}
	return {
		a: { p: seg.tb, hash: hashPair(hashid, hash64FromInt(1)) },
		b: { p: seg.ta, hash: hashPair(hashid, hash64FromInt(0)) },
		r: seg.r,
		n: vneg(seg.tn),
	};
}

// Find the closest p(t) to (0, 0) where p(t) = a*(1-t)/2 + b*(1+t)/2.
// The range for t is [-1, 1] to avoid floating point issues if the parameters are swapped.
function closestT(a: Vect, b: Vect): number {
	const delta = vsub(b, a);
	return -fclamp(vdot(delta, vadd(a, b)) / (vlengthsq(delta) + CPFLOAT_MIN), -1, 1);
}

// vlerp() with t in [-1, 1].
function lerpT(a: Vect, b: Vect, t: number): Vect {
	const ht = 0.5 * t;
	return vadd(vmult(a, 0.5 - ht), vmult(b, 0.5 + ht));
}

/** Closest points on the surface of two shapes. */
interface ClosestPoints {
	// Surface points in absolute coordinates.
	a: Vect;
	b: Vect;
	// Minimum separating axis of the two shapes.
	n: Vect;
	// Signed distance between the points.
	d: number;
	// Concatenation of the ids of the minkowski points.
	id: CollisionID;
}

/** Closest points on two shapes given the closest edge of their minkowski difference to (0, 0). */
function closestPointsNew(v0: MinkowskiPoint, v1: MinkowskiPoint): ClosestPoints {
	const t = closestT(v0.ab, v1.ab);
	const p = lerpT(v0.ab, v1.ab, t);

	// Interpolating the original support points with the same t gives the closest surface points.
	const pa = lerpT(v0.a, v1.a, t);
	const pb = lerpT(v0.b, v1.b, t);
	const id = ((v0.id & 0xffff) << 16 | (v1.id & 0xffff)) >>> 0;

	// The MSA from the minkowski difference edge is accurate when the surfaces are close together.
	const delta = vsub(v1.ab, v0.ab);
	const n = vnormalize(vrperp(delta));
	const d = vdot(n, p);

	if (d <= 0 || (-1 < t && t < 1)) {
		// Overlapping shapes or a regular vertex/edge collision.
		return { a: pa, b: pb, n, d, id };
	}

	// Vertex/vertex collisions don't share their MSA with an axis of the minkowski difference.
	const d2 = vlength(p);
	const n2 = vmult(p, 1 / (d2 + CPFLOAT_MIN));
	return { a: pa, b: pb, n: n2, d: d2, id };
}

/** Check if c is to the left of segment (a, b). */
function checkPointGreater(a: Vect, b: Vect, c: Vect): boolean {
	return (b.y - a.y) * (a.x + b.x - 2 * c.x) > (b.x - a.x) * (a.y + b.y - 2 * c.y);
}

/** Check if p is behind one of v0 or v1 on axis n. */
function checkAxis(v0: Vect, v1: Vect, p: Vect, n: Vect): boolean {
	return vdot(p, n) <= fmax(vdot(v0, n), vdot(v1, n));
}

function closestDist(v0: Vect, v1: Vect): number {
	return vlengthsq(lerpT(v0, v1, closestT(v0, v1)));
}

// Each recursion adds a point to the hull until the closest point on the surface is known.
function epaRecurse(ctx: SupportContext, count: number, hull: readonly MinkowskiPoint[], iteration: number): ClosestPoints {
	let mini = 0;
	let minDist = Infinity;

	// Find the closest segment hull[i] and hull[i + 1] to (0, 0).
	for (let j = 0, i = count - 1; j < count; i = j, j++) {
		const d = closestDist(hull[i].ab, hull[j].ab);
		if (d < minDist) {
			minDist = d;
			mini = i;
		}
	}

	const v0 = hull[mini];
	const v1 = hull[(mini + 1) % count];
	assertSoft(!veql(v0.ab, v1.ab), `Internal Error: EPA vertexes are the same (${mini} and ${(mini + 1) % count})`);

	// Check if there is a point on the minkowski difference beyond this edge.
	const p = support(ctx, vperp(vsub(v1.ab, v0.ab)));

	// The usual exit condition is a duplicated vertex. Comparing ids is cheaper than the signed area.
	const duplicate = p.id === v0.id || p.id === v1.id;

	if (!duplicate && checkPointGreater(v0.ab, v1.ab, p.ab) && iteration < MAX_EPA_ITERATIONS) {
		// Rebuild the convex hull by inserting p.
		const hull2: MinkowskiPoint[] = [p];
		for (let i = 0; i < count; i++) {
			const index = (mini + 1 + i) % count;

			const h0 = hull2[hull2.length - 1].ab;
			const h1 = hull[index].ab;
			const h2 = (i + 1 < count ? hull[(index + 1) % count] : p).ab;

			if (checkPointGreater(h0, h2, h1)) hull2.push(hull[index]);
		}

		return epaRecurse(ctx, hull2.length, hull2, iteration + 1);
	}

	// No new point to insert, so this is the closest edge of the minkowski difference.
	assertWarn(iteration < WARN_EPA_ITERATIONS, `High EPA iterations: ${iteration}`);
	return closestPointsNew(v0, v1);
}

// Called from GJK when two shapes overlap. This is a moderately expensive step! Avoid it by
// adding radii to your shapes so their inner polygons won't overlap.
function epa(ctx: SupportContext, v0: MinkowskiPoint, v1: MinkowskiPoint, v2: MinkowskiPoint): ClosestPoints {
	return epaRecurse(ctx, 3, [v0, v1, v2], 1);
}

function gjkRecurse(ctx: SupportContext, v0: MinkowskiPoint, v1: MinkowskiPoint, iteration: number): ClosestPoints {
	if (iteration > MAX_GJK_ITERATIONS) {
		assertWarn(iteration < WARN_GJK_ITERATIONS, `High GJK iterations: ${iteration}`);
		return closestPointsNew(v0, v1);
	}

	if (checkPointGreater(v1.ab, v0.ab, vzero)) {
		// Origin is behind axis. Flip and try again.
		return gjkRecurse(ctx, v1, v0, iteration);
	}

	const t = closestT(v0.ab, v1.ab);
	const n = -1 < t && t < 1 ? vperp(vsub(v1.ab, v0.ab)) : vneg(lerpT(v0.ab, v1.ab, t));
	const p = support(ctx, n);

	if (checkPointGreater(p.ab, v0.ab, vzero) && checkPointGreater(v1.ab, p.ab, vzero)) {
		// The triangle v0, p, v1 contains the origin. Use EPA to find the MSA.
		assertWarn(iteration < WARN_GJK_ITERATIONS, `High GJK->EPA iterations: ${iteration}`);
		return epa(ctx, v0, p, v1);
	}

	if (checkAxis(v0.ab, v1.ab, p.ab, n)) {
		// The edge v0, v1 is the closest to (0, 0) since p was not closer.
		assertWarn(iteration < WARN_GJK_ITERATIONS, `High GJK iterations: ${iteration}`);
		return closestPointsNew(v0, v1);
	}

	// p was closer to the origin than the existing edge. Drop whichever point is farther.
	if (closestDist(v0.ab, p.ab) < closestDist(p.ab, v1.ab)) {
		return gjkRecurse(ctx, v0, p, iteration + 1);
	}
	return gjkRecurse(ctx, p, v1, iteration + 1);
}

/** A support point from a cached shape and index. */
function shapePoint(shape: Shape, i: number): SupportPoint {
	switch (shape.shapeType) {
		case ShapeType.Circle:
			return { p: (shape as CircleShape).tc, index: 0 };
		case ShapeType.Segment: {
			const seg = shape as SegmentShape;
			return { p: i === 0 ? seg.ta : seg.tb, index: i };
		}
		case ShapeType.Poly: {
			const poly = shape as PolyShape;
			// Poly shapes may change vertex count.
			const index = i < poly.count ? i : 0;
			return { p: poly.planes[index].v0, index };
		}
	}
}

/** Closest points between two shapes. info.id caches the starting points for the next frame. */
function gjk(ctx: SupportContext, info: CollisionInfo): ClosestPoints {
	let v0: MinkowskiPoint;
	let v1: MinkowskiPoint;
	const id = info.id;
	if (id !== 0) {
		v0 = minkowskiPointNew(shapePoint(ctx.shape1, (id >>> 24) & 0xff), shapePoint(ctx.shape2, (id >>> 16) & 0xff));
		v1 = minkowskiPointNew(shapePoint(ctx.shape1, (id >>> 8) & 0xff), shapePoint(ctx.shape2, id & 0xff));
	} else {
		// Without cached indexes, guess a starting axis from the bounding box centers.
		const axis = vperp(vsub(bbCenter(ctx.shape1.bb), bbCenter(ctx.shape2.bb)));
		v0 = support(ctx, axis);
		v1 = support(ctx, vneg(axis));
	}

	const points = gjkRecurse(ctx, v0, v1, 1);
	info.id = points.id;
	return points;
}

/** Given two support edges, find contact point pairs on their surfaces. */
function contactPoints(e1: Edge, e2: Edge, points: ClosestPoints, info: CollisionInfo): void {
	const mindist = e1.r + e2.r;
	if (points.d > mindist) return;

	const n = info.n = points.n;

	// Distances along the axis parallel to n.
	const dE1A = vcross(e1.a.p, n);
	const dE1B = vcross(e1.b.p, n);
	const dE2A = vcross(e2.a.p, n);
	const dE2B = vcross(e2.b.p, n);

	const e1Denom = 1 / (dE1B - dE1A + CPFLOAT_MIN);
	const e2Denom = 1 / (dE2B - dE2A + CPFLOAT_MIN);

	// Project the endpoints of each edge onto the opposing edge, clamping them as necessary,
	// and compare the projected points along n to see if the shapes overlap there.
	{
		const p1 = vadd(vmult(n, e1.r), vlerp(e1.a.p, e1.b.p, fclamp01((dE2B - dE1A) * e1Denom)));
		const p2 = vadd(vmult(n, -e2.r), vlerp(e2.a.p, e2.b.p, fclamp01((dE1A - dE2A) * e2Denom)));
		const dist = vdot(vsub(p2, p1), n);
		if (dist <= 0) pushContact(info, p1, p2, hashPair(e1.a.hash, e2.b.hash));
	}
	{
		const p1 = vadd(vmult(n, e1.r), vlerp(e1.a.p, e1.b.p, fclamp01((dE2A - dE1A) * e1Denom)));
		const p2 = vadd(vmult(n, -e2.r), vlerp(e2.a.p, e2.b.p, fclamp01((dE1B - dE2A) * e2Denom)));
		const dist = vdot(vsub(p2, p1), n);
		if (dist <= 0) pushContact(info, p1, p2, hashPair(e1.b.hash, e2.a.hash));
	}
}

function bodyRotation(shape: Shape): Vect {
	assertHard(shape.body !== null, 'Shape must be attached to a body to collide.');
	return shape.body.getRotation();
}

function circleToCircle(c1: CircleShape, c2: CircleShape, info: CollisionInfo): void {
	const mindist = c1.r + c2.r;
	const delta = vsub(c2.tc, c1.tc);
	const distsq = vlengthsq(delta);

	if (distsq < mindist * mindist) {
		const dist = Math.sqrt(distsq);
		const n = info.n = dist !== 0 ? vmult(delta, 1 / dist) : v(1, 0);
		pushContact(info, vadd(c1.tc, vmult(n, c1.r)), vadd(c2.tc, vmult(n, -c2.r)), HASH_ZERO);
	}
}

function circleToSegment(circle: CircleShape, segment: SegmentShape, info: CollisionInfo): void {
	const segA = segment.ta;
	const segB = segment.tb;
	const center = circle.tc;

	// Find the closest point on the segment to the circle.
	const segDelta = vsub(segB, segA);
	const closestT = fclamp01(vdot(segDelta, vsub(center, segA)) / vlengthsq(segDelta));
	const closest = vadd(segA, vmult(segDelta, closestT));

	const mindist = circle.r + segment.r;
	const delta = vsub(closest, center);
	const distsq = vlengthsq(delta);
	if (distsq < mindist * mindist) {
		const dist = Math.sqrt(distsq);
		// Handle coincident shapes as gracefully as possible.
		const n = info.n = dist !== 0 ? vmult(delta, 1 / dist) : segment.tn;

		// Reject endcap collisions if tangents are provided.
		const rot = bodyRotation(segment);
		if (
			(closestT !== 0 || vdot(n, vrotate(segment.aTangent, rot)) >= 0) &&
			(closestT !== 1 || vdot(n, vrotate(segment.bTangent, rot)) >= 0)
		) {
			pushContact(info, vadd(center, vmult(n, circle.r)), vadd(closest, vmult(n, -segment.r)), HASH_ZERO);
		}
	}
}

function segmentToSegment(seg1: SegmentShape, seg2: SegmentShape, info: CollisionInfo): void {
	const context: SupportContext = { shape1: seg1, shape2: seg2, func1: segmentSupportPoint, func2: segmentSupportPoint };
	const points = gjk(context, info);

	const n = points.n;
	const rot1 = bodyRotation(seg1);
	const rot2 = bodyRotation(seg2);

	if (
		points.d <= seg1.r + seg2.r && (
			// Reject endcap collisions if tangents are provided.
			(!veql(points.a, seg1.ta) || vdot(n, vrotate(seg1.aTangent, rot1)) <= 0) &&
			(!veql(points.a, seg1.tb) || vdot(n, vrotate(seg1.bTangent, rot1)) <= 0) &&
			(!veql(points.b, seg2.ta) || vdot(n, vrotate(seg2.aTangent, rot2)) >= 0) &&
			(!veql(points.b, seg2.tb) || vdot(n, vrotate(seg2.bTangent, rot2)) >= 0)
		)
	) {
		contactPoints(supportEdgeForSegment(seg1, n), supportEdgeForSegment(seg2, vneg(n)), points, info);
	}
}

function polyToPoly(poly1: PolyShape, poly2: PolyShape, info: CollisionInfo): void {
	const context: SupportContext = { shape1: poly1, shape2: poly2, func1: polySupportPoint, func2: polySupportPoint };
	const points = gjk(context, info);

	if (points.d - poly1.r - poly2.r <= 0) {
		contactPoints(supportEdgeForPoly(poly1, points.n), supportEdgeForPoly(poly2, vneg(points.n)), points, info);
	}
}

function segmentToPoly(seg: SegmentShape, poly: PolyShape, info: CollisionInfo): void {
	const context: SupportContext = { shape1: seg, shape2: poly, func1: segmentSupportPoint, func2: polySupportPoint };
	const points = gjk(context, info);

	const n = points.n;
	const rot = bodyRotation(seg);

	if (
		points.d - seg.r - poly.r <= 0 && (
			// Reject endcap collisions if tangents are provided.
			(!veql(points.a, seg.ta) || vdot(n, vrotate(seg.aTangent, rot)) <= 0) &&
			(!veql(points.a, seg.tb) || vdot(n, vrotate(seg.bTangent, rot)) <= 0)
		)
	) {
		contactPoints(supportEdgeForSegment(seg, n), supportEdgeForPoly(poly, vneg(n)), points, info);
	}
}

function circleToPoly(circle: CircleShape, poly: PolyShape, info: CollisionInfo): void {
	const context: SupportContext = { shape1: circle, shape2: poly, func1: circleSupportPoint, func2: polySupportPoint };
	const points = gjk(context, info);

	if (points.d <= circle.r + poly.r) {
		const n = info.n = points.n;
		pushContact(info, vadd(points.a, vmult(n, circle.r)), vadd(points.b, vmult(n, -poly.r)), HASH_ZERO);
	}
}

/**
 * Collides two shapes. The returned info may list the shapes in swapped order (sorted by shape
 * type). Contact points come back with r1/r2 in absolute coordinates, not body relative.
 */
export function collide(a: Shape, b: Shape, id: CollisionID): CollisionInfo {
	const info: CollisionInfo = { a, b, id, n: vzero, contacts: [] };

	// Make sure the shape types are in order.
	if (a.shapeType > b.shapeType) {
		info.a = b;
		info.b = a;
	}

	const first = info.a;
	const second = info.b;
	switch (first.shapeType + second.shapeType * 3) {
		case ShapeType.Circle + ShapeType.Circle * 3:
			circleToCircle(first as CircleShape, second as CircleShape, info);
			break;
		case ShapeType.Circle + ShapeType.Segment * 3:
			circleToSegment(first as CircleShape, second as SegmentShape, info);
			break;
		case ShapeType.Segment + ShapeType.Segment * 3:
			segmentToSegment(first as SegmentShape, second as SegmentShape, info);
			break;
		case ShapeType.Circle + ShapeType.Poly * 3:
			circleToPoly(first as CircleShape, second as PolyShape, info);
			break;
		case ShapeType.Segment + ShapeType.Poly * 3:
			segmentToPoly(first as SegmentShape, second as PolyShape, info);
			break;
		case ShapeType.Poly + ShapeType.Poly * 3:
			polyToPoly(first as PolyShape, second as PolyShape, info);
			break;
		default:
			assertHard(false, 'Internal Error: Shape types are not sorted.');
	}

	return info;
}
