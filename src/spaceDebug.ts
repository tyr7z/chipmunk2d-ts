import type { Constraint } from './constraint.js';
import { DampedSpring } from './constraints/dampedSpring.js';
import { GrooveJoint } from './constraints/grooveJoint.js';
import { PinJoint } from './constraints/pinJoint.js';
import { PivotJoint } from './constraints/pivotJoint.js';
import { SlideJoint } from './constraints/slideJoint.js';
import type { PolyShape } from './polyShape.js';
import { type CircleShape, type SegmentShape, type Shape, ShapeType } from './shape.js';
import type { Space } from './space.js';
import { transformPoint } from './transform.js';
import { type Vect, v, vadd, vdot, vlength, vmult, vsub } from './vect.js';

/** Color type used by the debug drawing API. Components are in the range [0, 1]. */
export interface SpaceDebugColor {
	r: number;
	g: number;
	b: number;
	a: number;
}

export enum SpaceDebugDrawFlags {
	Shapes = 1 << 0,
	Constraints = 1 << 1,
	CollisionPoints = 1 << 2,
}

/** Drawing callbacks and settings for Space.debugDraw(). */
export interface SpaceDebugDrawOptions {
	/** Draws a filled, stroked circle. */
	drawCircle(pos: Vect, angle: number, radius: number, outlineColor: SpaceDebugColor, fillColor: SpaceDebugColor): void;
	/** Draws a line segment. */
	drawSegment(a: Vect, b: Vect, color: SpaceDebugColor): void;
	/** Draws a thick line segment. */
	drawFatSegment(a: Vect, b: Vect, radius: number, outlineColor: SpaceDebugColor, fillColor: SpaceDebugColor): void;
	/** Draws a convex polygon. */
	drawPolygon(verts: readonly Vect[], radius: number, outlineColor: SpaceDebugColor, fillColor: SpaceDebugColor): void;
	/** Draws a dot. */
	drawDot(size: number, pos: Vect, color: SpaceDebugColor): void;

	/** Which things to draw, as a combination of SpaceDebugDrawFlags. */
	flags: number;

	/** Outline color passed to the shape drawing functions. */
	shapeOutlineColor: SpaceDebugColor;
	/** Decides the fill color to draw a shape with. */
	colorForShape(shape: Shape): SpaceDebugColor;
	/** Color passed to drawing functions for constraints. */
	constraintColor: SpaceDebugColor;
	/** Color passed to drawing functions for collision points. */
	collisionPointColor: SpaceDebugColor;
}

function drawShape(shape: Shape, options: SpaceDebugDrawOptions): void {
	const outlineColor = options.shapeOutlineColor;
	const fillColor = options.colorForShape(shape);

	switch (shape.shapeType) {
		case ShapeType.Circle: {
			const circle = shape as CircleShape;
			options.drawCircle(circle.tc, shape.body ? shape.body.a : 0, circle.r, outlineColor, fillColor);
			break;
		}
		case ShapeType.Segment: {
			const seg = shape as SegmentShape;
			options.drawFatSegment(seg.ta, seg.tb, seg.r, outlineColor, fillColor);
			break;
		}
		case ShapeType.Poly: {
			const poly = shape as PolyShape;
			const verts: Vect[] = [];
			for (let i = 0; i < poly.count; i++) verts.push(poly.planes[i].v0);
			options.drawPolygon(verts, poly.r, outlineColor, fillColor);
			break;
		}
	}
}

// The C table uses single precision literals.
const springVerts: readonly Vect[] = [
	[0.00, 0.0], [0.20, 0.0], [0.25, 3.0], [0.30, -6.0], [0.35, 6.0], [0.40, -6.0], [0.45, 6.0], [0.50, -6.0],
	[0.55, 6.0], [0.60, -6.0], [0.65, 6.0], [0.70, -3.0], [0.75, 6.0], [0.80, 0.0], [1.00, 0.0],
].map(([x, y]) => v(Math.fround(x), y));

function drawConstraint(constraint: Constraint, options: SpaceDebugDrawOptions): void {
	const color = options.constraintColor;

	const bodyA = constraint.a;
	const bodyB = constraint.b;

	if (constraint instanceof PinJoint || constraint instanceof SlideJoint) {
		const a = transformPoint(bodyA.transform, constraint.anchorA);
		const b = transformPoint(bodyB.transform, constraint.anchorB);

		options.drawDot(5, a, color);
		options.drawDot(5, b, color);
		options.drawSegment(a, b, color);
	} else if (constraint instanceof PivotJoint) {
		const a = transformPoint(bodyA.transform, constraint.anchorA);
		const b = transformPoint(bodyB.transform, constraint.anchorB);

		options.drawDot(5, a, color);
		options.drawDot(5, b, color);
	} else if (constraint instanceof GrooveJoint) {
		const a = transformPoint(bodyA.transform, constraint.grvA);
		const b = transformPoint(bodyA.transform, constraint.grvB);
		const c = transformPoint(bodyB.transform, constraint.anchorB);

		options.drawDot(5, c, color);
		options.drawSegment(a, b, color);
	} else if (constraint instanceof DampedSpring) {
		const a = transformPoint(bodyA.transform, constraint.anchorA);
		const b = transformPoint(bodyB.transform, constraint.anchorB);

		options.drawDot(5, a, color);
		options.drawDot(5, b, color);

		const delta = vsub(b, a);
		const cos = delta.x;
		const sin = delta.y;
		const s = 1 / vlength(delta);

		const r1 = v(cos, -sin * s);
		const r2 = v(sin, cos * s);

		const verts = springVerts.map(p => v(vdot(p, r1) + a.x, vdot(p, r2) + a.y));
		for (let i = 0; i < verts.length - 1; i++) {
			options.drawSegment(verts[i], verts[i + 1], color);
		}
	}
}

/** Debug draw the current state of the space using the supplied drawing options. */
export function spaceDebugDraw(space: Space, options: SpaceDebugDrawOptions): void {
	if (options.flags & SpaceDebugDrawFlags.Shapes) {
		space.eachShape(shape => drawShape(shape, options));
	}

	if (options.flags & SpaceDebugDrawFlags.Constraints) {
		space.eachConstraint(constraint => drawConstraint(constraint, options));
	}

	if (options.flags & SpaceDebugDrawFlags.CollisionPoints) {
		const color = options.collisionPointColor;

		for (const arb of space.arbiters) {
			const n = arb.n;

			for (const contact of arb.contacts) {
				const p1 = vadd(arb.bodyA.p, contact.r1);
				const p2 = vadd(arb.bodyB.p, contact.r2);

				const d = 2;
				const a = vadd(p1, vmult(n, -d));
				const b = vadd(p2, vmult(n, d));
				options.drawSegment(a, b, color);
			}
		}
	}
}
