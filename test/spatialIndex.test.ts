import assert from 'node:assert/strict';
import { describe, test } from 'node:test';
import {
	type BB, BBTree, SpaceHash, type SpatialIndex, Sweep1D, bbIntersects, bbIntersectsSegment, bbNew, v,
} from '../src/index.js';

interface Item {
	id: number;
	bb: BB;
}

function lcg(seed: number): () => number {
	let state = seed >>> 0;
	return () => {
		state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
		return state / 4294967296;
	};
}

function makeItems(count: number, seed: number, offset = 0): Item[] {
	const random = lcg(seed);
	return Array.from({ length: count }, (_, i) => {
		const x = random() * 400 - 200;
		const y = random() * 400 - 200;
		const w = 2 + random() * 30;
		const h = 2 + random() * 30;
		return { id: offset + i, bb: bbNew(x, y, x + w, y + h) };
	});
}

const bbOf = (item: Item): BB => item.bb;

const pairKey = (a: Item, b: Item): string => (a.id < b.id ? `${a.id}:${b.id}` : `${b.id}:${a.id}`);

function truePairs(items: Item[], others: Item[] = items): Set<string> {
	const pairs = new Set<string>();
	for (const a of items) {
		for (const b of others) {
			if (a !== b && bbIntersects(a.bb, b.bb)) pairs.add(pairKey(a, b));
		}
	}
	return pairs;
}

function collectPairs(index: SpatialIndex<Item>): string[] {
	const pairs: string[] = [];
	index.reindexQuery((a, b, id) => {
		pairs.push(pairKey(a, b));
		return id;
	});
	return pairs;
}

const kinds: { name: string; make: (staticIndex: SpatialIndex<Item> | null) => SpatialIndex<Item>; exact: boolean }[] = [
	{ name: 'BBTree', make: s => new BBTree<Item>(bbOf, s), exact: true },
	{ name: 'SpaceHash', make: s => new SpaceHash<Item>(20, 1000, bbOf, s), exact: false },
	{ name: 'Sweep1D', make: s => new Sweep1D<Item>(bbOf, s), exact: false },
];

for (const kind of kinds) {
	describe(kind.name, () => {
		const items = makeItems(150, 7);

		const filled = (staticIndex: SpatialIndex<Item> | null = null): SpatialIndex<Item> => {
			const index = kind.make(staticIndex);
			for (const item of items) index.insert(item, item.id);
			return index;
		};

		test('reindexQuery reports every overlapping pair exactly once', () => {
			const pairs = collectPairs(filled());
			assert.equal(new Set(pairs).size, pairs.length, 'no duplicates');

			const truth = truePairs(items);
			for (const pair of truth) assert.ok(pairs.includes(pair), `missing ${pair}`);
			if (kind.exact) assert.equal(pairs.length, truth.size);
		});

		test('query reports every overlapping object once', () => {
			const index = filled();
			const box = bbNew(-50, -40, 60, 30);

			const found: number[] = [];
			index.query(null, box, (_, item, id) => {
				found.push(item.id);
				return id;
			});
			assert.equal(new Set(found).size, found.length);

			const truth = items.filter(item => bbIntersects(item.bb, box)).map(item => item.id);
			for (const id of truth) assert.ok(found.includes(id), `missing ${id}`);
			if (kind.exact) assert.equal(found.length, truth.length);
		});

		test('segmentQuery visits every object the segment crosses', () => {
			const index = filled();
			const a = v(-210, -150);
			const b = v(190, 170);

			const visited = new Set<number>();
			index.segmentQuery(null, a, b, 1, (_, item) => {
				visited.add(item.id);
				return 1;
			});

			for (const item of items) {
				if (bbIntersectsSegment(item.bb, a, b)) assert.ok(visited.has(item.id), `missing ${item.id}`);
			}
		});

		test('removed objects are no longer counted or reported', () => {
			const index = filled();
			const removed = items.filter((_, i) => i % 4 === 0);
			for (const item of removed) index.remove(item, item.id);

			assert.equal(index.count(), items.length - removed.length);
			assert.equal(index.contains(removed[0], removed[0].id), false);
			assert.equal(index.contains(items[1], items[1].id), true);

			const removedIds = new Set(removed.map(item => item.id));
			for (const pair of collectPairs(index)) {
				for (const id of pair.split(':').map(Number)) assert.ok(!removedIds.has(id));
			}

			const seen: number[] = [];
			index.each(item => seen.push(item.id));
			assert.equal(seen.length, index.count());
		});

		test('pairs follow objects after they move', () => {
			const moving = items.slice(0, 20).map(item => ({ ...item }));
			const index = kind.make(null);
			for (const item of moving) index.insert(item, item.id);
			collectPairs(index);

			for (const item of moving) item.bb = bbNew(item.bb.l + 37, item.bb.b - 21, item.bb.r + 37, item.bb.t - 21);
			index.reindex();

			const pairs = collectPairs(index);
			for (const pair of truePairs(moving)) assert.ok(pairs.includes(pair), `missing ${pair}`);
		});

		// Pair the indexes before inserting, as Space does: the trees compare insertion stamps.
		test('a dynamic index also reports pairs with its static index', () => {
			const statics = makeItems(60, 99, 1000);
			const staticIndex = kind.make(null);
			const dynamic = kind.make(staticIndex);
			for (const item of statics) staticIndex.insert(item, item.id);
			for (const item of items) dynamic.insert(item, item.id);

			const pairs = collectPairs(dynamic);

			for (const pair of truePairs(items, statics)) assert.ok(pairs.includes(pair), `missing ${pair}`);
			for (const pair of pairs) {
				const [a, b] = pair.split(':').map(Number);
				assert.ok(a < 1000, 'static objects are never paired with each other');
				assert.ok(a !== b);
			}
		});
	});
}

test('BBTree optimize keeps query results unchanged', () => {
	const items = makeItems(200, 3);
	const tree = new BBTree<Item>(bbOf, null);
	for (const item of items) tree.insert(item, item.id);

	const query = (): number[] => {
		const found: number[] = [];
		tree.query(null, bbNew(-80, -80, 80, 80), (_, item, id) => {
			found.push(item.id);
			return id;
		});
		return found.sort((a, b) => a - b);
	};

	const before = query();
	tree.optimize();
	assert.deepEqual(query(), before);
});
