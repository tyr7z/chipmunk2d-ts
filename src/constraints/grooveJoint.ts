import type { Body } from '../body.js';
import { Constraint } from '../constraint.js';
import { applyImpulses, biasCoef, kTensor, relativeVelocity } from '../impulse.js';
import { transformPoint, transformVect } from '../transform.js';
import {
	type Mat2x2, type Vect, mat2x2New, mat2x2Transform, vadd, vclamp, vcross, vdot, vlength, vmult, vnormalize, vperp, vproject, vsub, vzero,
} from '../vect.js';

/** Like a pivot joint, but the pivot on body a slides along a groove (a line segment). */
export class GrooveJoint extends Constraint {
	/** Groove normal in body a's local coordinates. */
	grvN: Vect;
	grvA: Vect;
	grvB: Vect;
	anchorB: Vect;

	/** Groove normal in world coordinates. */
	grvTn: Vect = vzero;
	/** 1 or -1 while the pivot is held at an end of the groove, otherwise 0. */
	clamp = 0;
	r1: Vect = vzero;
	r2: Vect = vzero;
	k: Mat2x2 = mat2x2New(0, 0, 0, 0);

	jAcc: Vect = vzero;
	bias: Vect = vzero;

	/** The groove runs from grooveA to grooveB on body a, and the pivot is anchorB on body b. All coordinates are body local. */
	constructor(a: Body, b: Body, grooveA: Vect, grooveB: Vect, anchorB: Vect) {
		super(a, b);

		this.grvA = grooveA;
		this.grvB = grooveB;
		this.grvN = vperp(vnormalize(vsub(grooveB, grooveA)));
		this.anchorB = anchorB;
	}

	preStep(dt: number): void {
		const a = this.a;
		const b = this.b;

		const ta = transformPoint(a.transform, this.grvA);
		const tb = transformPoint(a.transform, this.grvB);

		const n = transformVect(a.transform, this.grvN);
		const d = vdot(ta, n);

		this.grvTn = n;
		this.r2 = transformVect(b.transform, vsub(this.anchorB, b.cog));

		// Tangential distance of the pivot along the groove.
		const td = vcross(vadd(b.p, this.r2), n);
		if (td <= vcross(ta, n)) {
			this.clamp = 1;
			this.r1 = vsub(ta, a.p);
		} else if (td >= vcross(tb, n)) {
			this.clamp = -1;
			this.r1 = vsub(tb, a.p);
		} else {
			this.clamp = 0;
			this.r1 = vsub(vadd(vmult(vperp(n), -td), vmult(n, d)), a.p);
		}

		this.k = kTensor(a, b, this.r1, this.r2);

		const delta = vsub(vadd(b.p, this.r2), vadd(a.p, this.r1));
		this.bias = vclamp(vmult(delta, -biasCoef(this.errorBias, dt) / dt), this.maxBias);
	}

	applyCachedImpulse(dtCoef: number): void {
		applyImpulses(this.a, this.b, this.r1, this.r2, vmult(this.jAcc, dtCoef));
	}

	private grooveConstrain(j: Vect, dt: number): Vect {
		const n = this.grvTn;
		const jClamp = this.clamp * vcross(j, n) > 0 ? j : vproject(j, n);
		return vclamp(jClamp, this.maxForce * dt);
	}

	applyImpulse(dt: number): void {
		const a = this.a;
		const b = this.b;

		const r1 = this.r1;
		const r2 = this.r2;

		const vr = relativeVelocity(a, b, r1, r2);

		let j = mat2x2Transform(this.k, vsub(this.bias, vr));
		const jOld = this.jAcc;
		this.jAcc = this.grooveConstrain(vadd(jOld, j), dt);
		j = vsub(this.jAcc, jOld);

		applyImpulses(a, b, this.r1, this.r2, j);
	}

	getImpulse(): number {
		return vlength(this.jAcc);
	}

	/** First endpoint of the groove relative to the first body. */
	getGrooveA(): Vect {
		return this.grvA;
	}

	setGrooveA(grooveA: Vect): void {
		this.grvA = grooveA;
		this.grvN = vperp(vnormalize(vsub(this.grvB, grooveA)));

		this.activateBodies();
	}

	/** Second endpoint of the groove relative to the first body. */
	getGrooveB(): Vect {
		return this.grvB;
	}

	setGrooveB(grooveB: Vect): void {
		this.grvB = grooveB;
		this.grvN = vperp(vnormalize(vsub(grooveB, this.grvA)));

		this.activateBodies();
	}

	/** Location of the second anchor relative to the second body. */
	getAnchorB(): Vect {
		return this.anchorB;
	}

	setAnchorB(anchorB: Vect): void {
		this.activateBodies();
		this.anchorB = anchorB;
	}
}
