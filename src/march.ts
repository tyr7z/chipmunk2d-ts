import type { BB } from './bb.js';
import { flerp } from './types.js';
import { type Vect, v, veql } from './vect.js';

/** Samples an image function: returns the density at point. */
export type MarchSampleFunc = (point: Vect) => number;

/** Receives each line segment found by the marching squares algorithm. */
export type MarchSegmentFunc = (v0: Vect, v1: Vect) => void;

type MarchCellFunc = (
	t: number, a: number, b: number, c: number, d: number,
	x0: number, x1: number, y0: number, y1: number,
	segment: MarchSegmentFunc,
) => void;

function marchCells(
	bb: BB, xSamples: number, ySamples: number, t: number,
	segment: MarchSegmentFunc, sample: MarchSampleFunc, cell: MarchCellFunc,
): void {
	const xDenom = 1 / (xSamples - 1);
	const yDenom = 1 / (ySamples - 1);

	// Keeps the previous row so each sample is taken only once.
	const buffer = new Float64Array(xSamples);
	for (let i = 0; i < xSamples; i++) buffer[i] = sample(v(flerp(bb.l, bb.r, i * xDenom), bb.b));

	for (let j = 0; j < ySamples - 1; j++) {
		const y0 = flerp(bb.b, bb.t, j * yDenom);
		const y1 = flerp(bb.b, bb.t, (j + 1) * yDenom);

		let b = buffer[0];
		let d = sample(v(bb.l, y1));
		buffer[0] = d;

		for (let i = 0; i < xSamples - 1; i++) {
			const x0 = flerp(bb.l, bb.r, i * xDenom);
			const x1 = flerp(bb.l, bb.r, (i + 1) * xDenom);

			const a = b;
			b = buffer[i + 1];
			const c = d;
			d = sample(v(x1, y1));
			buffer[i + 1] = d;

			cell(t, a, b, c, d, x0, x1, y0, y1, segment);
		}
	}
}

// Emitting v1 before v0 is what winds the contours counter-clockwise around the dense side.
function seg(v0: Vect, v1: Vect, f: MarchSegmentFunc): void {
	if (!veql(v0, v1)) f(v1, v0);
}

// Lerps between two positions based on their sample values.
function midlerp(x0: number, x1: number, s0: number, s1: number, t: number): number {
	return flerp(x0, x1, (t - s0) / (s1 - s0));
}

function marchCellSoft(
	t: number, a: number, b: number, c: number, d: number,
	x0: number, x1: number, y0: number, y1: number,
	segment: MarchSegmentFunc,
): void {
	switch ((a > t ? 0x1 : 0) | (b > t ? 0x2 : 0) | (c > t ? 0x4 : 0) | (d > t ? 0x8 : 0)) {
		case 0x1: seg(v(x0, midlerp(y0, y1, a, c, t)), v(midlerp(x0, x1, a, b, t), y0), segment); break;
		case 0x2: seg(v(midlerp(x0, x1, a, b, t), y0), v(x1, midlerp(y0, y1, b, d, t)), segment); break;
		case 0x3: seg(v(x0, midlerp(y0, y1, a, c, t)), v(x1, midlerp(y0, y1, b, d, t)), segment); break;
		case 0x4: seg(v(midlerp(x0, x1, c, d, t), y1), v(x0, midlerp(y0, y1, a, c, t)), segment); break;
		case 0x5: seg(v(midlerp(x0, x1, c, d, t), y1), v(midlerp(x0, x1, a, b, t), y0), segment); break;
		case 0x6:
			seg(v(midlerp(x0, x1, a, b, t), y0), v(x1, midlerp(y0, y1, b, d, t)), segment);
			seg(v(midlerp(x0, x1, c, d, t), y1), v(x0, midlerp(y0, y1, a, c, t)), segment);
			break;
		case 0x7: seg(v(midlerp(x0, x1, c, d, t), y1), v(x1, midlerp(y0, y1, b, d, t)), segment); break;
		case 0x8: seg(v(x1, midlerp(y0, y1, b, d, t)), v(midlerp(x0, x1, c, d, t), y1), segment); break;
		case 0x9:
			seg(v(x0, midlerp(y0, y1, a, c, t)), v(midlerp(x0, x1, a, b, t), y0), segment);
			seg(v(x1, midlerp(y0, y1, b, d, t)), v(midlerp(x0, x1, c, d, t), y1), segment);
			break;
		case 0xA: seg(v(midlerp(x0, x1, a, b, t), y0), v(midlerp(x0, x1, c, d, t), y1), segment); break;
		case 0xB: seg(v(x0, midlerp(y0, y1, a, c, t)), v(midlerp(x0, x1, c, d, t), y1), segment); break;
		case 0xC: seg(v(x1, midlerp(y0, y1, b, d, t)), v(x0, midlerp(y0, y1, a, c, t)), segment); break;
		case 0xD: seg(v(x1, midlerp(y0, y1, b, d, t)), v(midlerp(x0, x1, a, b, t), y0), segment); break;
		case 0xE: seg(v(midlerp(x0, x1, a, b, t), y0), v(x0, midlerp(y0, y1, a, c, t)), segment); break;
	}
}

/**
 * Trace an anti-aliased contour of an image along a particular threshold.
 * The given number of samples will be taken and spread across the bounding box area using the sampling function.
 * The segment function will be called for each segment detected that lies along the density contour for threshold.
 */
export function marchSoft(
	bb: BB, xSamples: number, ySamples: number, threshold: number,
	segment: MarchSegmentFunc, sample: MarchSampleFunc,
): void {
	marchCells(bb, xSamples, ySamples, threshold, segment, sample, marchCellSoft);
}

function segs(a: Vect, b: Vect, c: Vect, f: MarchSegmentFunc): void {
	seg(b, c, f);
	seg(a, b, f);
}

function marchCellHard(
	t: number, a: number, b: number, c: number, d: number,
	x0: number, x1: number, y0: number, y1: number,
	segment: MarchSegmentFunc,
): void {
	const xm = flerp(x0, x1, 0.5);
	const ym = flerp(y0, y1, 0.5);

	switch ((a > t ? 0x1 : 0) | (b > t ? 0x2 : 0) | (c > t ? 0x4 : 0) | (d > t ? 0x8 : 0)) {
		case 0x1: segs(v(x0, ym), v(xm, ym), v(xm, y0), segment); break;
		case 0x2: segs(v(xm, y0), v(xm, ym), v(x1, ym), segment); break;
		case 0x3: seg(v(x0, ym), v(x1, ym), segment); break;
		case 0x4: segs(v(xm, y1), v(xm, ym), v(x0, ym), segment); break;
		case 0x5: seg(v(xm, y1), v(xm, y0), segment); break;
		case 0x6:
			segs(v(xm, y0), v(xm, ym), v(x0, ym), segment);
			segs(v(xm, y1), v(xm, ym), v(x1, ym), segment);
			break;
		case 0x7: segs(v(xm, y1), v(xm, ym), v(x1, ym), segment); break;
		case 0x8: segs(v(x1, ym), v(xm, ym), v(xm, y1), segment); break;
		case 0x9:
			segs(v(x1, ym), v(xm, ym), v(xm, y0), segment);
			segs(v(x0, ym), v(xm, ym), v(xm, y1), segment);
			break;
		case 0xA: seg(v(xm, y0), v(xm, y1), segment); break;
		case 0xB: segs(v(x0, ym), v(xm, ym), v(xm, y1), segment); break;
		case 0xC: seg(v(x1, ym), v(x0, ym), segment); break;
		case 0xD: segs(v(x1, ym), v(xm, ym), v(xm, y0), segment); break;
		case 0xE: segs(v(xm, y0), v(xm, ym), v(x0, ym), segment); break;
	}
}

/**
 * Trace an aliased curve of an image along a particular threshold.
 * The given number of samples will be taken and spread across the bounding box area using the sampling function.
 * The segment function will be called for each segment detected that lies along the density contour for threshold.
 */
export function marchHard(
	bb: BB, xSamples: number, ySamples: number, threshold: number,
	segment: MarchSegmentFunc, sample: MarchSampleFunc,
): void {
	marchCells(bb, xSamples, ySamples, threshold, segment, sample, marchCellHard);
}
