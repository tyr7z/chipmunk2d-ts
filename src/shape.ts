import { type BB, bbNew, bbNewForCircle } from './bb.js';
import type { Body } from './body.js';
import { areaForCircle, areaForSegment, momentForBox, momentForCircle } from './chipmunk.js';
import { collide } from './collision.js';
import type { Space } from './space.js';
import { type Transform, transformPoint, transformVect } from './transform.js';
import { ALL_CATEGORIES, type Bitmask, type CollisionType, type Group, NO_GROUP, assertHard } from './types.js';
import {
	type Vect, closestPointOnSegment, v, vadd, vcross, vdist, vdot, vlength, vlerp, vmult, vneg, vnormalize, vperp, vrperp, vsub, vzero,
} from './vect.js';

// Distances below this use a fallback gradient instead of dividing by nearly zero.
export const MAGIC_EPSILON = 1e-5;

export enum ShapeType {
	Circle,
	Segment,
	Poly,
}

/** Nearest point query info. */
export interface PointQueryInfo {
	/** The nearest shape, null if no shape was within range. */
	shape: Shape | null;
	/** The closest point on the shape's surface. (in world space coordinates) */
	point: Vect;
	/** The distance to the point. The distance is negative if the point is inside the shape. */
	distance: number;
	/**
	 * The gradient of the signed distance function.
	 * Similar to point/distance, but accurate even for very small values of distance.
	 */
	gradient: Vect;
}

/** Segment query info. */
export interface SegmentQueryInfo {
	/** The shape that was hit, or null if no collision occurred. */
	shape: Shape | null;
	/** The point of impact. */
	point: Vect;
	/** The normal of the surface hit. */
	normal: Vect;
	/** The normalized distance along the query segment in the range [0, 1]. */
	alpha: number;
}

/** Fast collision filtering checked before collision or query callbacks run. */
export interface ShapeFilter {
	/** Two objects with the same non-zero group value do not collide. */
	readonly group: Group;
	/** A bitmask of user definable categories that this object belongs to. */
	readonly categories: Bitmask;
	/** A bitmask of user definable category types that this object collides with. */
	readonly mask: Bitmask;
}

export function shapeFilterNew(group: Group, categories: Bitmask, mask: Bitmask): ShapeFilter {
	return { group, categories, mask };
}

/** Collision filter value for a shape that will collide with anything except SHAPE_FILTER_NONE. */
export const SHAPE_FILTER_ALL: ShapeFilter = Object.freeze(shapeFilterNew(NO_GROUP, ALL_CATEGORIES, ALL_CATEGORIES));
/** Collision filter value for a shape that does not collide with anything. */
export const SHAPE_FILTER_NONE: ShapeFilter = Object.freeze(shapeFilterNew(NO_GROUP, ~ALL_CATEGORIES, ~ALL_CATEGORIES));

export function shapeFilterReject(a: ShapeFilter, b: ShapeFilter): boolean {
	return (
		// They are in the same non-zero group.
		(a.group !== 0 && a.group === b.group) ||
		// One of the category/mask combinations fails.
		(a.categories & b.mask) === 0 ||
		(b.categories & a.mask) === 0
	);
}

/** Contact information about two shapes, as returned by shapesCollide() and arbiters. */
export interface ContactPointSet {
	/** The normal of the collision. */
	normal: Vect;
	points: ContactPoint[];
}

export interface ContactPoint {
	/** The position of the contact on the surface of each shape. */
	pointA: Vect;
	pointB: Vect;
	/**
	 * Penetration distance of the two shapes. Overlapping means it will be negative.
	 * Calculated as vdot(vsub(pointB, pointA), normal) and ignored by Arbiter.setContactPointSet().
	 */
	distance: number;
}

export interface ShapeMassInfo {
	m: number;
	/** Moment of inertia per unit of mass. */
	i: number;
	cog: Vect;
	area: number;
}

export function circleSegmentQuery(shape: Shape, center: Vect, r1: number, a: Vect, b: Vect, r2: number, info: SegmentQueryInfo): void {
	const da = vsub(a, center);
	const db = vsub(b, center);
	const rsum = r1 + r2;

	const qa = vdot(da, da) - 2 * vdot(da, db) + vdot(db, db);
	const qb = vdot(da, db) - vdot(da, da);
	const det = qb * qb - qa * (vdot(da, da) - rsum * rsum);

	if (det >= 0) {
		const t = (-qb - Math.sqrt(det)) / qa;
		if (0 <= t && t <= 1) {
			const n = vnormalize(vlerp(da, db, t));

			info.shape = shape;
			info.point = vsub(vlerp(a, b, t), vmult(n, r2));
			info.normal = n;
			info.alpha = t;
		}
	}
}

/**
 * A collision shape attached to a body.
 *
 * The fields mirror cpShape and are private API: read and write them through the accessors.
 */
export abstract class Shape {
	abstract readonly shapeType: ShapeType;

	space: Space | null = null;

	bb: BB = bbNew(0, 0, 0, 0);

	sensor = false;
	e = 0;
	u = 0;
	surfaceV: Vect = vzero;

	userData: unknown = null;

	collisionType: CollisionType = 0;
	filter: ShapeFilter = SHAPE_FILTER_ALL;

	/** Links in the body's shape list. */
	next: Shape | null = null;
	prev: Shape | null = null;

	/** Unique id assigned by the space, used as the spatial index and contact hash key. */
	hashid = 0;

	constructor(public body: Body | null, public massInfo: ShapeMassInfo) {}

	/** Updates the shape's world space geometry for transform and returns its bounding box. */
	protected abstract cacheData(transform: Transform): BB;
	abstract pointQueryImpl(p: Vect, info: PointQueryInfo): void;
	abstract segmentQueryImpl(a: Vect, b: Vect, radius: number, info: SegmentQueryInfo): void;

	/** True if the shape is in its body's shape list, which means it was added to a space. */
	isActive(): boolean {
		return this.prev !== null || (this.body !== null && this.body.shapeList === this);
	}

	getSpace(): Space | null {
		return this.space;
	}

	getBody(): Body | null {
		return this.body;
	}

	/** Can only be used if the shape is not currently added to a space. */
	setBody(body: Body | null): void {
		assertHard(!this.isActive(), 'You cannot change the body on an active shape. You must remove the shape from the space before changing the body.');
		this.body = body;
	}

	/** Mass of the shape if you are having Chipmunk calculate mass properties for you. */
	getMass(): number {
		return this.massInfo.m;
	}

	setMass(mass: number): void {
		const body = this.body;
		body?.activate();

		this.massInfo.m = mass;
		body?.accumulateMassFromShapes();
	}

	getDensity(): number {
		return this.massInfo.m / this.massInfo.area;
	}

	setDensity(density: number): void {
		this.setMass(density * this.massInfo.area);
	}

	getMoment(): number {
		return this.massInfo.m * this.massInfo.i;
	}

	getArea(): number {
		return this.massInfo.area;
	}

	getCenterOfGravity(): Vect {
		return this.massInfo.cog;
	}

	/** The bounding box that contains the shape given its current position and angle. */
	getBB(): BB {
		return this.bb;
	}

	getSensor(): boolean {
		return this.sensor;
	}

	setSensor(sensor: boolean): void {
		this.body?.activate();
		this.sensor = sensor;
	}

	getElasticity(): number {
		return this.e;
	}

	setElasticity(elasticity: number): void {
		assertHard(elasticity >= 0, 'Elasticity must be positive.');
		this.body?.activate();
		this.e = elasticity;
	}

	getFriction(): number {
		return this.u;
	}

	setFriction(friction: number): void {
		assertHard(friction >= 0, 'Friction must be postive.');
		this.body?.activate();
		this.u = friction;
	}

	getSurfaceVelocity(): Vect {
		return this.surfaceV;
	}

	setSurfaceVelocity(surfaceVelocity: Vect): void {
		this.body?.activate();
		this.surfaceV = surfaceVelocity;
	}

	getUserData(): unknown {
		return this.userData;
	}

	setUserData(userData: unknown): void {
		this.userData = userData;
	}

	getCollisionType(): CollisionType {
		return this.collisionType;
	}

	setCollisionType(collisionType: CollisionType): void {
		this.body?.activate();
		this.collisionType = collisionType;
	}

	getFilter(): ShapeFilter {
		return this.filter;
	}

	setFilter(filter: ShapeFilter): void {
		this.body?.activate();
		this.filter = filter;
	}

	/** Update, cache and return the bounding box of a shape based on the body it's attached to. */
	cacheBB(): BB {
		assertHard(this.body !== null, 'Shape must be attached to a body to cache its bounding box.');
		return this.update(this.body.transform);
	}

	/** Update, cache and return the bounding box of a shape with an explicit transformation. */
	update(transform: Transform): BB {
		return (this.bb = this.cacheData(transform));
	}

	/**
	 * Nearest point query: finds the closest point on the surface of the shape to p.
	 * The distance is negative if the point is inside the shape.
	 */
	pointQuery(p: Vect): PointQueryInfo {
		const info: PointQueryInfo = { shape: null, point: vzero, distance: Infinity, gradient: vzero };
		this.pointQueryImpl(p, info);
		return info;
	}

	/** Segment query against the shape. Returns null if the segment doesn't hit it. */
	segmentQuery(a: Vect, b: Vect, radius: number): SegmentQueryInfo | null {
		const info = this.segmentQueryInfo(a, b, radius);
		return info.shape !== null ? info : null;
	}

	/** Segment query that reports a miss as a blank info with a null shape. */
	segmentQueryInfo(a: Vect, b: Vect, radius: number): SegmentQueryInfo {
		const info: SegmentQueryInfo = { shape: null, point: b, normal: vzero, alpha: 1 };

		const nearest: PointQueryInfo = { shape: null, point: vzero, distance: Infinity, gradient: vzero };
		this.pointQueryImpl(a, nearest);
		if (nearest.distance <= radius) {
			info.shape = this;
			info.point = a;
			info.alpha = 0;
			info.normal = vnormalize(vsub(a, nearest.point));
		} else {
			this.segmentQueryImpl(a, b, radius, info);
		}

		return info;
	}
}

/** Contact information about two shapes. */
export function shapesCollide(a: Shape, b: Shape): ContactPointSet {
	const info = collide(a, b, 0);

	// collide() may have swapped the contact order. Flip the normal.
	const swapped = a !== info.a;
	const normal = swapped ? vneg(info.n) : info.n;

	const points: ContactPoint[] = [];
	for (const contact of info.contacts) {
		// collide() returns contacts with absolute positions.
		const p1 = contact.r1;
		const p2 = contact.r2;

		points.push({
			pointA: swapped ? p2 : p1,
			pointB: swapped ? p1 : p2,
			distance: vdot(vsub(p2, p1), normal),
		});
	}

	return { normal, points };
}

function circleShapeMassInfo(mass: number, radius: number, center: Vect): ShapeMassInfo {
	return {
		m: mass,
		i: momentForCircle(1, 0, radius, vzero),
		cog: center,
		area: areaForCircle(0, radius),
	};
}

export class CircleShape extends Shape {
	readonly shapeType = ShapeType.Circle;

	/** Offset in body coordinates and its cached world position. */
	c: Vect;
	tc: Vect = vzero;
	r: number;

	constructor(body: Body | null, radius: number, offset: Vect) {
		super(body, circleShapeMassInfo(0, radius, offset));
		this.c = offset;
		this.r = radius;
	}

	protected cacheData(transform: Transform): BB {
		const c = this.tc = transformPoint(transform, this.c);
		return bbNewForCircle(c, this.r);
	}

	pointQueryImpl(p: Vect, info: PointQueryInfo): void {
		const delta = vsub(p, this.tc);
		const d = vlength(delta);
		const r = this.r;

		info.shape = this;
		const rOverD = d > 0 ? r / d : r;
		info.point = vadd(this.tc, vmult(delta, rOverD));
		info.distance = d - r;

		// Use up for the gradient if the distance is very small.
		info.gradient = d > MAGIC_EPSILON ? vmult(delta, 1 / d) : v(0, 1);
	}

	segmentQueryImpl(a: Vect, b: Vect, radius: number, info: SegmentQueryInfo): void {
		circleSegmentQuery(this, this.tc, this.r, a, b, radius, info);
	}

	getOffset(): Vect {
		return this.c;
	}

	getRadius(): number {
		return this.r;
	}

	/**
	 * Unsafe: Chipmunk can't compute velocities for changing shapes, so objects in contact are
	 * pushed apart by the overlap solver instead of real persistent velocities.
	 */
	setRadius(radius: number): void {
		this.r = radius;

		const mass = this.massInfo.m;
		this.massInfo = circleShapeMassInfo(mass, this.r, this.c);
		if (mass > 0) this.body?.accumulateMassFromShapes();
	}

	/** Unsafe: see setRadius(). */
	setOffset(offset: Vect): void {
		this.c = offset;

		const mass = this.massInfo.m;
		this.massInfo = circleShapeMassInfo(this.massInfo.m, this.r, this.c);
		if (mass > 0) this.body?.accumulateMassFromShapes();
	}
}

function segmentShapeMassInfo(mass: number, a: Vect, b: Vect, r: number): ShapeMassInfo {
	return {
		m: mass,
		// Approximated as a box.
		i: momentForBox(1, vdist(a, b) + 2 * r, 2 * r),
		cog: vlerp(a, b, 0.5),
		area: areaForSegment(a, b, r),
	};
}

export class SegmentShape extends Shape {
	readonly shapeType = ShapeType.Segment;

	/** Endpoints and normal in body coordinates, then their cached world space versions. */
	a: Vect;
	b: Vect;
	n: Vect;
	ta: Vect = vzero;
	tb: Vect = vzero;
	tn: Vect = vzero;
	r: number;

	/** Directions to the neighboring segments' far endpoints, used to reject endcap collisions. */
	aTangent: Vect = vzero;
	bTangent: Vect = vzero;

	constructor(body: Body | null, a: Vect, b: Vect, radius: number) {
		super(body, segmentShapeMassInfo(0, a, b, radius));
		this.a = a;
		this.b = b;
		this.n = vrperp(vnormalize(vsub(b, a)));
		this.r = radius;
	}

	protected cacheData(transform: Transform): BB {
		this.ta = transformPoint(transform, this.a);
		this.tb = transformPoint(transform, this.b);
		this.tn = transformVect(transform, this.n);

		let l: number;
		let r: number;
		let b: number;
		let t: number;

		if (this.ta.x < this.tb.x) {
			l = this.ta.x;
			r = this.tb.x;
		} else {
			l = this.tb.x;
			r = this.ta.x;
		}

		if (this.ta.y < this.tb.y) {
			b = this.ta.y;
			t = this.tb.y;
		} else {
			b = this.tb.y;
			t = this.ta.y;
		}

		const rad = this.r;
		return bbNew(l - rad, b - rad, r + rad, t + rad);
	}

	pointQueryImpl(p: Vect, info: PointQueryInfo): void {
		const closest = closestPointOnSegment(p, this.ta, this.tb);

		const delta = vsub(p, closest);
		const d = vlength(delta);
		const r = this.r;
		const g = vmult(delta, 1 / d);

		info.shape = this;
		info.point = d !== 0 ? vadd(closest, vmult(g, r)) : closest;
		info.distance = d - r;

		// Use the segment's normal if the distance is very small.
		info.gradient = d > MAGIC_EPSILON ? g : this.n;
	}

	segmentQueryImpl(a: Vect, b: Vect, r2: number, info: SegmentQueryInfo): void {
		const n = this.tn;
		const d = vdot(vsub(this.ta, a), n);
		const r = this.r + r2;

		const flippedN = d > 0 ? vneg(n) : n;
		const segOffset = vsub(vmult(flippedN, r), a);

		// Make the endpoints relative to 'a' and move them by the thickness of the segment.
		const segA = vadd(this.ta, segOffset);
		const segB = vadd(this.tb, segOffset);
		const delta = vsub(b, a);

		if (vcross(delta, segA) * vcross(delta, segB) <= 0) {
			const dOffset = d + (d > 0 ? -r : r);
			const ad = -dOffset;
			const bd = vdot(delta, n) - dOffset;

			if (ad * bd < 0) {
				const t = ad / (ad - bd);

				info.shape = this;
				info.point = vsub(vlerp(a, b, t), vmult(flippedN, r2));
				info.normal = flippedN;
				info.alpha = t;
			}
		} else if (r !== 0) {
			const info1: SegmentQueryInfo = { shape: null, point: b, normal: vzero, alpha: 1 };
			const info2: SegmentQueryInfo = { shape: null, point: b, normal: vzero, alpha: 1 };
			circleSegmentQuery(this, this.ta, this.r, a, b, r2, info1);
			circleSegmentQuery(this, this.tb, this.r, a, b, r2, info2);

			Object.assign(info, info1.alpha < info2.alpha ? info1 : info2);
		}
	}

	/** Let Chipmunk know about the geometry of adjacent segments to avoid colliding with endcaps. */
	setNeighbors(prev: Vect, next: Vect): void {
		this.aTangent = vsub(prev, this.a);
		this.bTangent = vsub(next, this.b);
	}

	getA(): Vect {
		return this.a;
	}

	getB(): Vect {
		return this.b;
	}

	getNormal(): Vect {
		return this.n;
	}

	getRadius(): number {
		return this.r;
	}

	/** Unsafe: see CircleShape.setRadius(). */
	setEndpoints(a: Vect, b: Vect): void {
		this.a = a;
		this.b = b;
		// The C library uses vperp here, unlike the constructor's vrperp. Kept for parity.
		this.n = vperp(vnormalize(vsub(b, a)));

		const mass = this.massInfo.m;
		this.massInfo = segmentShapeMassInfo(this.massInfo.m, this.a, this.b, this.r);
		if (mass > 0) this.body?.accumulateMassFromShapes();
	}

	/** Unsafe: see CircleShape.setRadius(). */
	setRadius(radius: number): void {
		this.r = radius;

		const mass = this.massInfo.m;
		this.massInfo = segmentShapeMassInfo(this.massInfo.m, this.a, this.b, this.r);
		if (mass > 0) this.body?.accumulateMassFromShapes();
	}
}
