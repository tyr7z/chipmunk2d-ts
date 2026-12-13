import { type BB, bbCenter, bbNewForExtents } from './bb.js';
import { fabs, fmax } from './types.js';
import { type Vect, v, vdot, vforangle, vsub } from './vect.js';

/** Column major affine transform. (a, b) is the x basis, (c, d) the y basis, (tx, ty) the translation. */
export interface Transform {
	readonly a: number;
	readonly b: number;
	readonly c: number;
	readonly d: number;
	readonly tx: number;
	readonly ty: number;
}

export function transformNew(a: number, b: number, c: number, d: number, tx: number, ty: number): Transform {
	return { a, b, c, d, tx, ty };
}

/** Construct a new transform matrix in transposed (row major) order. */
export function transformNewTranspose(a: number, c: number, tx: number, b: number, d: number, ty: number): Transform {
	return { a, b, c, d, tx, ty };
}

export const transformIdentity: Transform = Object.freeze(transformNew(1, 0, 0, 1, 0, 0));

export function transformInverse(t: Transform): Transform {
	const invDet = 1 / (t.a * t.d - t.c * t.b);
	return transformNewTranspose(
		t.d * invDet, -t.c * invDet, (t.c * t.ty - t.tx * t.d) * invDet,
		-t.b * invDet, t.a * invDet, (t.tx * t.b - t.a * t.ty) * invDet,
	);
}

export function transformMult(t1: Transform, t2: Transform): Transform {
	return transformNewTranspose(
		t1.a * t2.a + t1.c * t2.b, t1.a * t2.c + t1.c * t2.d, t1.a * t2.tx + t1.c * t2.ty + t1.tx,
		t1.b * t2.a + t1.d * t2.b, t1.b * t2.c + t1.d * t2.d, t1.b * t2.tx + t1.d * t2.ty + t1.ty,
	);
}

/** Transform an absolute point. (i.e. a vertex) */
export function transformPoint(t: Transform, p: Vect): Vect {
	return v(t.a * p.x + t.c * p.y + t.tx, t.b * p.x + t.d * p.y + t.ty);
}

/** Transform a vector. (i.e. a normal) */
export function transformVect(t: Transform, p: Vect): Vect {
	return v(t.a * p.x + t.c * p.y, t.b * p.x + t.d * p.y);
}

/** Returns the bounding box of bb after transforming it. */
export function transformBB(t: Transform, bb: BB): BB {
	const center = bbCenter(bb);
	const hw = (bb.r - bb.l) * 0.5;
	const hh = (bb.t - bb.b) * 0.5;

	const a = t.a * hw;
	const b = t.c * hh;
	const d = t.b * hw;
	const e = t.d * hh;
	const hwMax = fmax(fabs(a + b), fabs(a - b));
	const hhMax = fmax(fabs(d + e), fabs(d - e));
	return bbNewForExtents(transformPoint(t, center), hwMax, hhMax);
}

export function transformTranslate(translate: Vect): Transform {
	return transformNewTranspose(
		1, 0, translate.x,
		0, 1, translate.y,
	);
}

export function transformScale(scaleX: number, scaleY: number): Transform {
	return transformNewTranspose(
		scaleX, 0, 0,
		0, scaleY, 0,
	);
}

export function transformRotate(radians: number): Transform {
	const rot = vforangle(radians);
	return transformNewTranspose(
		rot.x, -rot.y, 0,
		rot.y, rot.x, 0,
	);
}

/** Create a rigid transformation matrix. (translation + rotation) */
export function transformRigid(translate: Vect, radians: number): Transform {
	const rot = vforangle(radians);
	return transformNewTranspose(
		rot.x, -rot.y, translate.x,
		rot.y, rot.x, translate.y,
	);
}

/** Fast inverse of a rigid transformation matrix. */
export function transformRigidInverse(t: Transform): Transform {
	return transformNewTranspose(
		t.d, -t.c, (t.c * t.ty - t.tx * t.d),
		-t.b, t.a, (t.tx * t.b - t.a * t.ty),
	);
}

/** Apply inner in the coordinate space of outer: inverse(outer) * inner * outer. */
export function transformWrap(outer: Transform, inner: Transform): Transform {
	return transformMult(transformInverse(outer), transformMult(inner, outer));
}

/** outer * inner * inverse(outer). */
export function transformWrapInverse(outer: Transform, inner: Transform): Transform {
	return transformMult(outer, transformMult(inner, transformInverse(outer)));
}

/** Orthographic projection that maps bb onto the [-1, 1] square. */
export function transformOrtho(bb: BB): Transform {
	return transformNewTranspose(
		2 / (bb.r - bb.l), 0, -(bb.r + bb.l) / (bb.r - bb.l),
		0, 2 / (bb.t - bb.b), -(bb.t + bb.b) / (bb.t - bb.b),
	);
}

/** Maps the unit x axis onto the segment from v0 to v1, scaling y uniformly with it. */
export function transformBoneScale(v0: Vect, v1: Vect): Transform {
	const d = vsub(v1, v0);
	return transformNewTranspose(
		d.x, -d.y, v0.x,
		d.y, d.x, v0.y,
	);
}

/** Scales by scale along the unit vector axis, keeping pivot fixed. */
export function transformAxialScale(axis: Vect, pivot: Vect, scale: number): Transform {
	const A = axis.x * axis.y * (scale - 1);
	const B = vdot(axis, pivot) * (1 - scale);

	return transformNewTranspose(
		scale * axis.x * axis.x + axis.y * axis.y, A, axis.x * B,
		A, axis.x * axis.x + scale * axis.y * axis.y, axis.y * B,
	);
}
