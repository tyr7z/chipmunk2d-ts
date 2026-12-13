import assert from 'node:assert/strict';
import { describe, it } from 'node:test';

import { bbNew } from '../src/bb.js';
import { areaForPoly } from '../src/chipmunk.js';
import { marchHard, marchSoft } from '../src/march.js';
import { PolylineSet, polylineIsClosed } from '../src/polyline.js';
import { fabs } from '../src/types.js';
import { type Vect, v, vdist } from '../src/vect.js';

// Sample spacing is 0.5 on both axes; the sample counts differ so a swapped axis shows up.
const bb = bbNew(-12, -11, 12, 11);
const xSamples = 49;
const ySamples = 45;
const center = v(1.5, -1);
const radius = 9.9;
const circleArea = Math.PI * radius * radius;

function density(point: Vect): number {
	return radius - vdist(point, center);
}

function trace(march: typeof marchSoft): Vect[][] {
	const set = new PolylineSet();
	march(bb, xSamples, ySamples, 0, (v0, v1) => set.collectSegment(v0, v1), density);
	return set.lines;
}

describe('marchSoft', () => {
	it('traces a circle as one counter-clockwise loop on the contour', () => {
		const lines = trace(marchSoft);

		assert.equal(lines.length, 1);
		const loop = lines[0];
		assert.ok(polylineIsClosed(loop));
		for (const vert of loop) {
			assert.ok(fabs(vdist(vert, center) - radius) < 0.01, `(${vert.x}, ${vert.y}) is off the contour`);
		}

		// Chords between 0.5 spaced crossings sag ~0.003 inside the circle.
		const area = areaForPoly(loop, 0);
		assert.ok(fabs(area - circleArea) < 0.002 * circleArea, `area ${area}`);
	});
});

describe('marchHard', () => {
	it('traces the outline of the sample cells inside a circle', () => {
		// Offsets in half units from the center. No sample lies within 5e-4 of the contour, so the
		// integer test agrees with the density function.
		let inside = 0;
		for (let j = 0; j < ySamples; j++) {
			for (let i = 0; i < xSamples; i++) {
				const dx = i - 27;
				const dy = j - 20;
				if (dx * dx + dy * dy < 4 * radius * radius) inside++;
			}
		}

		const lines = trace(marchHard);

		assert.equal(lines.length, 1);
		const loop = lines[0];
		assert.ok(polylineIsClosed(loop));

		// The outline runs along cell midlines, enclosing a 0.5 x 0.5 square around each inside sample.
		const area = areaForPoly(loop, 0);
		assert.ok(fabs(area - inside * 0.25) < 1e-9, `area ${area}, ${inside} samples inside`);
		assert.ok(fabs(area - circleArea) < 0.01 * circleArea, `area ${area}`);
	});
});
