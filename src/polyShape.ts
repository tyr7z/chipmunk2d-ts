import { type BB, bbNew } from './bb.js';
import type { Body } from './body.js';
import { areaForPoly, centroidForPoly, convexHull, momentForPoly } from './chipmunk.js';
import { MAGIC_EPSILON, type PointQueryInfo, type SegmentQueryInfo, Shape, type ShapeMassInfo, ShapeType, circleSegmentQuery } from './shape.js';
import { type Transform, transformNew, transformPoint, transformVect } from './transform.js';
import { CPFLOAT_MIN, assertHard, fmax, fmin } from './types.js';
import {
	type Vect, closestPointOnSegment, v, vadd, vcross, vdist, vdot, vlerp, vmult, vneg, vnormalize, vrperp, vsub, vzero,
} from './vect.js';

/** A polygon edge: its end vertex and outward normal. */
export interface SplittingPlane {
	v0: Vect;
	n: Vect;
}

function polyShapeMassInfo(mass: number, verts: readonly Vect[], radius: number): ShapeMassInfo {
	// The moment is approximate because it ignores the radius.
	const centroid = centroidForPoly(verts);
	return {
		m: mass,
		i: momentForPoly(1, verts, vneg(centroid), radius),
		cog: centroid,
		area: areaForPoly(verts, radius),
	};
}

// Passed as the transform by PolyShape.raw() to use the vertexes as given instead of their hull.
const rawTransform: Transform = Object.freeze(transformNew(1, 0, 0, 1, 0, 0));

function hullOf(verts: readonly Vect[], transform: Transform): Vect[] {
	// Transform the verts before building the hull in case of a negative scale.
	return convexHull(verts.map(p => transformPoint(transform, p)), 0).hull;
}

export class PolyShape extends Shape {
	readonly shapeType = ShapeType.Poly;

	r: number;
	count = 0;
	/** The world space planes, followed by the body space planes they are computed from. */
	planes: SplittingPlane[] = [];

	/**
	 * A polygon shape with rounded corners. The shape is the convex hull of the transformed
	 * vertexes. Use PolyShape.raw() for vertexes that are already convex.
	 */
	constructor(body: Body | null, verts: readonly Vect[], transform: Transform, radius: number) {
		const hull = transform === rawTransform ? verts : hullOf(verts, transform);
		super(body, polyShapeMassInfo(0, hull, radius));
		this.setVertsInternal(hull);
		this.r = radius;
	}

	/** A polygon shape with rounded corners. The vertexes must be convex with a counter-clockwise winding. */
	static raw(body: Body | null, verts: readonly Vect[], radius: number): PolyShape {
		return new PolyShape(body, verts, rawTransform, radius);
	}

	/** A box shaped polygon centered on the body, with rounded corners. */
	static box(body: Body | null, width: number, height: number, radius: number): PolyShape {
		const hw = width / 2;
		const hh = height / 2;
		return PolyShape.box2(body, bbNew(-hw, -hh, hw, hh), radius);
	}

	/** An offset box shaped polygon with rounded corners. */
	static box2(body: Body | null, box: BB, radius: number): PolyShape {
		const verts = [
			v(box.r, box.b),
			v(box.r, box.t),
			v(box.l, box.t),
			v(box.l, box.b),
		];
		return PolyShape.raw(body, verts, radius);
	}

	private setVertsInternal(verts: readonly Vect[]): void {
		const count = verts.length;
		this.count = count;
		this.planes = new Array<SplittingPlane>(2 * count);

		for (let i = 0; i < count; i++) {
			const a = verts[(i - 1 + count) % count];
			const b = verts[i];
			const n = vnormalize(vrperp(vsub(b, a)));

			this.planes[i] = { v0: vzero, n: vzero };
			this.planes[i + count] = { v0: b, n };
		}
	}

	protected cacheData(transform: Transform): BB {
		const count = this.count;
		const planes = this.planes;

		let l = Infinity;
		let r = -Infinity;
		let b = Infinity;
		let t = -Infinity;

		for (let i = 0; i < count; i++) {
			const src = planes[i + count];
			const p = transformPoint(transform, src.v0);
			const n = transformVect(transform, src.n);

			planes[i].v0 = p;
			planes[i].n = n;

			l = fmin(l, p.x);
			r = fmax(r, p.x);
			b = fmin(b, p.y);
			t = fmax(t, p.y);
		}

		const radius = this.r;
		return bbNew(l - radius, b - radius, r + radius, t + radius);
	}

	pointQueryImpl(p: Vect, info: PointQueryInfo): void {
		const count = this.count;
		const planes = this.planes;
		const r = this.r;

		let v0 = planes[count - 1].v0;
		let minDist = Infinity;
		let closestPoint = vzero;
		let closestNormal = vzero;
		let outside = false;

		for (let i = 0; i < count; i++) {
			const v1 = planes[i].v0;
			outside = outside || vdot(planes[i].n, vsub(p, v1)) > 0;

			const closest = closestPointOnSegment(p, v0, v1);

			const dist = vdist(p, closest);
			if (dist < minDist) {
				minDist = dist;
				closestPoint = closest;
				closestNormal = planes[i].n;
			}

			v0 = v1;
		}

		const dist = outside ? minDist : -minDist;
		const g = vmult(vsub(p, closestPoint), 1 / dist);

		info.shape = this;
		info.point = vadd(closestPoint, vmult(g, r));
		info.distance = dist - r;

		// Use the normal of the closest segment if the distance is small.
		info.gradient = minDist > MAGIC_EPSILON ? g : closestNormal;
	}

	segmentQueryImpl(a: Vect, b: Vect, r2: number, info: SegmentQueryInfo): void {
		const planes = this.planes;
		const count = this.count;
		const r = this.r;
		const rsum = r + r2;

		for (let i = 0; i < count; i++) {
			const n = planes[i].n;
			const an = vdot(a, n);
			const d = an - vdot(planes[i].v0, n) - rsum;
			if (d < 0) continue;

			const bn = vdot(b, n);
			// Avoid divide by zero. (d is always positive)
			const t = d / fmax(an - bn, CPFLOAT_MIN);
			if (t < 0 || 1 < t) continue;

			const point = vlerp(a, b, t);
			const dt = vcross(n, point);
			const dtMin = vcross(n, planes[(i - 1 + count) % count].v0);
			const dtMax = vcross(n, planes[i].v0);

			if (dtMin <= dt && dt <= dtMax) {
				info.shape = this;
				info.point = vsub(vlerp(a, b, t), vmult(n, r2));
				info.normal = n;
				info.alpha = t;
			}
		}

		// Also check against the beveled vertexes.
		if (rsum > 0) {
			for (let i = 0; i < count; i++) {
				const circleInfo: SegmentQueryInfo = { shape: null, point: b, normal: vzero, alpha: 1 };
				circleSegmentQuery(this, planes[i].v0, r, a, b, r2, circleInfo);
				if (circleInfo.alpha < info.alpha) Object.assign(info, circleInfo);
			}
		}
	}

	getCount(): number {
		return this.count;
	}

	/** The ith vertex in body coordinates. */
	getVert(i: number): Vect {
		assertHard(0 <= i && i < this.count, 'Index out of range.');
		return this.planes[i + this.count].v0;
	}

	getRadius(): number {
		return this.r;
	}

	/** Unsafe: replaces the vertexes with the convex hull of the transformed verts. See CircleShape.setRadius(). */
	setVerts(verts: readonly Vect[], transform: Transform): void {
		this.setVertsRaw(hullOf(verts, transform));
	}

	/** Unsafe: the vertexes must be convex with a counter-clockwise winding. See CircleShape.setRadius(). */
	setVertsRaw(verts: readonly Vect[]): void {
		this.setVertsInternal(verts);

		const mass = this.massInfo.m;
		this.massInfo = polyShapeMassInfo(this.massInfo.m, verts, this.r);
		if (mass > 0) this.body?.accumulateMassFromShapes();
	}

	/** Unsafe: the mass properties don't account for the radius. See CircleShape.setRadius(). */
	setRadius(radius: number): void {
		this.r = radius;
	}
}
