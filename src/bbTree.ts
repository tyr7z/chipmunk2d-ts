import { type BB, bbArea, bbContainsBB, bbIntersects, bbMerge, bbMergedArea, bbNew, bbSegmentQuery } from './bb.js';
import { HashSet } from './hashSet.js';
import { SpatialIndex, type SpatialIndexBBFunc, type SpatialIndexQueryFunc, type SpatialIndexSegmentQueryFunc } from './spatialIndex.js';
import { type CollisionID, type HashValue, assertHard, assertSoft, fabs, fmax, fmin } from './types.js';
import { type Vect, vmult } from './vect.js';

/** Returns an estimate of an object's velocity, used to fatten its bounding box in the direction it moves. */
export type BBTreeVelocityFunc<T> = (obj: T) => Vect;

// The C code multiplies by the single precision literal 0.1f.
const VELOCITY_COEF = Math.fround(0.1);

interface Branch<T> {
	obj: null;
	bb: BB;
	parent: Branch<T> | null;
	a: TreeNode<T>;
	b: TreeNode<T>;
}

interface Leaf<T> {
	obj: T;
	bb: BB;
	parent: Branch<T> | null;
	stamp: number;
	/** Head of the list of pairs this leaf belongs to. */
	pairs: Pair<T> | null;
}

type TreeNode<T> = Branch<T> | Leaf<T>;

/** One leaf's links in a pair: each pair sits in the pair lists of both of its leaves. */
interface Thread<T> {
	prev: Pair<T> | null;
	leaf: Leaf<T>;
	next: Pair<T> | null;
}

interface Pair<T> {
	a: Thread<T>;
	b: Thread<T>;
	id: CollisionID;
}

interface MarkContext<T extends object> {
	tree: BBTree<T>;
	staticRoot: TreeNode<T> | null;
	func: SpatialIndexQueryFunc<T, T>;
}

function isLeaf<T>(node: TreeNode<T>): node is Leaf<T> {
	return node.obj !== null;
}

function voidQueryFunc(_obj1: unknown, _obj2: unknown, id: CollisionID): CollisionID {
	return id;
}

function getBB<T extends object>(tree: BBTree<T>, obj: T): BB {
	const bb = tree.bbfunc(obj);

	const velocityFunc = tree.velocityFunc;
	if (velocityFunc) {
		const x = (bb.r - bb.l) * VELOCITY_COEF;
		const y = (bb.t - bb.b) * VELOCITY_COEF;

		const v = vmult(velocityFunc(obj), VELOCITY_COEF);
		return bbNew(bb.l + fmin(-x, v.x), bb.b + fmin(-y, v.y), bb.r + fmax(x, v.x), bb.t + fmax(y, v.y));
	}
	return bb;
}

function getTree<T extends object>(index: SpatialIndex<T> | null): BBTree<T> | null {
	return index instanceof BBTree ? index : null;
}

function getRootIfTree<T extends object>(index: SpatialIndex<T> | null): TreeNode<T> | null {
	return index instanceof BBTree ? index.root : null;
}

/** A static tree shares the stamp and pairs of the dynamic tree it is attached to. */
function getMasterTree<T extends object>(tree: BBTree<T>): BBTree<T> {
	return getTree(tree.dynamicIndex) ?? tree;
}

function incrementStamp<T extends object>(tree: BBTree<T>): void {
	getMasterTree(tree).stamp++;
}

function threadUnlink<T>(thread: Thread<T>): void {
	const next = thread.next;
	const prev = thread.prev;

	if (next) {
		if (next.a.leaf === thread.leaf) next.a.prev = prev; else next.b.prev = prev;
	}

	if (prev) {
		if (prev.a.leaf === thread.leaf) prev.a.next = next; else prev.b.next = next;
	} else {
		thread.leaf.pairs = next;
	}
}

function pairsClear<T>(leaf: Leaf<T>): void {
	let pair = leaf.pairs;
	leaf.pairs = null;

	while (pair) {
		if (pair.a.leaf === leaf) {
			const next = pair.a.next;
			threadUnlink(pair.b);
			pair = next;
		} else {
			const next = pair.b.next;
			threadUnlink(pair.a);
			pair = next;
		}
	}
}

function pairInsert<T>(a: Leaf<T>, b: Leaf<T>): void {
	const nextA = a.pairs;
	const nextB = b.pairs;
	const pair: Pair<T> = {
		a: { prev: null, leaf: a, next: nextA },
		b: { prev: null, leaf: b, next: nextB },
		id: 0,
	};
	a.pairs = b.pairs = pair;

	if (nextA) {
		if (nextA.a.leaf === a) nextA.a.prev = pair; else nextA.b.prev = pair;
	}

	if (nextB) {
		if (nextB.a.leaf === b) nextB.a.prev = pair; else nextB.b.prev = pair;
	}
}

function nodeSetA<T>(node: Branch<T>, value: TreeNode<T>): void {
	node.a = value;
	value.parent = node;
}

function nodeSetB<T>(node: Branch<T>, value: TreeNode<T>): void {
	node.b = value;
	value.parent = node;
}

function nodeNew<T>(a: TreeNode<T>, b: TreeNode<T>): Branch<T> {
	const node: Branch<T> = { obj: null, bb: bbMerge(a.bb, b.bb), parent: null, a, b };
	a.parent = node;
	b.parent = node;
	return node;
}

function nodeOther<T>(node: Branch<T>, child: TreeNode<T>): TreeNode<T> {
	return node.a === child ? node.b : node.a;
}

function nodeReplaceChild<T>(parent: Branch<T>, child: TreeNode<T>, value: TreeNode<T>): void {
	assertSoft(child === parent.a || child === parent.b, 'Internal Error: Node is not a child of parent.');

	if (parent.a === child) {
		nodeSetA(parent, value);
	} else {
		nodeSetB(parent, value);
	}

	for (let node: Branch<T> | null = parent; node; node = node.parent) {
		node.bb = bbMerge(node.a.bb, node.b.bb);
	}
}

function bbProximity(a: BB, b: BB): number {
	return fabs(a.l + a.r - b.l - b.r) + fabs(a.b + a.t - b.b - b.t);
}

function subtreeInsert<T>(subtree: TreeNode<T> | null, leaf: Leaf<T>): TreeNode<T> {
	if (subtree === null) return leaf;
	if (isLeaf(subtree)) return nodeNew(leaf, subtree);

	let costA = bbArea(subtree.b.bb) + bbMergedArea(subtree.a.bb, leaf.bb);
	let costB = bbArea(subtree.a.bb) + bbMergedArea(subtree.b.bb, leaf.bb);

	if (costA === costB) {
		costA = bbProximity(subtree.a.bb, leaf.bb);
		costB = bbProximity(subtree.b.bb, leaf.bb);
	}

	if (costB < costA) {
		nodeSetB(subtree, subtreeInsert(subtree.b, leaf));
	} else {
		nodeSetA(subtree, subtreeInsert(subtree.a, leaf));
	}

	subtree.bb = bbMerge(subtree.bb, leaf.bb);
	return subtree;
}

function subtreeQuery<T, U>(subtree: TreeNode<T>, obj: U, bb: BB, func: SpatialIndexQueryFunc<U, T>): void {
	if (bbIntersects(subtree.bb, bb)) {
		if (isLeaf(subtree)) {
			func(obj, subtree.obj, 0);
		} else {
			subtreeQuery(subtree.a, obj, bb, func);
			subtreeQuery(subtree.b, obj, bb, func);
		}
	}
}

function subtreeSegmentQuery<T, U>(
	subtree: TreeNode<T>, obj: U, a: Vect, b: Vect, tExit: number, func: SpatialIndexSegmentQueryFunc<U, T>,
): number {
	if (isLeaf(subtree)) return func(obj, subtree.obj);

	const tA = bbSegmentQuery(subtree.a.bb, a, b);
	const tB = bbSegmentQuery(subtree.b.bb, a, b);

	if (tA < tB) {
		if (tA < tExit) tExit = fmin(tExit, subtreeSegmentQuery(subtree.a, obj, a, b, tExit, func));
		if (tB < tExit) tExit = fmin(tExit, subtreeSegmentQuery(subtree.b, obj, a, b, tExit, func));
	} else {
		if (tB < tExit) tExit = fmin(tExit, subtreeSegmentQuery(subtree.b, obj, a, b, tExit, func));
		if (tA < tExit) tExit = fmin(tExit, subtreeSegmentQuery(subtree.a, obj, a, b, tExit, func));
	}

	return tExit;
}

function subtreeRemove<T>(subtree: TreeNode<T>, leaf: Leaf<T>): TreeNode<T> | null {
	if (leaf === subtree) return null;

	const parent = leaf.parent;
	assertSoft(parent !== null, 'Internal Error: Leaf is not in the tree.');

	if (parent === subtree) {
		const other = nodeOther(parent, leaf);
		other.parent = parent.parent;
		return other;
	}

	const grandparent = parent.parent;
	assertSoft(grandparent !== null, 'Internal Error: Leaf is not in the tree.');
	nodeReplaceChild(grandparent, parent, nodeOther(parent, leaf));
	return subtree;
}

// Pairs are inserted for leaves whose stamps show they moved since the last step. "left" means
// the leaf was reached from its own side of the tree, so only a pair is recorded and the
// callback runs when the pair is later visited from the other leaf.
function markLeafQuery<T extends object>(subtree: TreeNode<T>, leaf: Leaf<T>, left: boolean, context: MarkContext<T>): void {
	if (bbIntersects(leaf.bb, subtree.bb)) {
		if (isLeaf(subtree)) {
			if (left) {
				pairInsert(leaf, subtree);
			} else {
				if (subtree.stamp < leaf.stamp) pairInsert(subtree, leaf);
				context.func(leaf.obj, subtree.obj, 0);
			}
		} else {
			markLeafQuery(subtree.a, leaf, left, context);
			markLeafQuery(subtree.b, leaf, left, context);
		}
	}
}

function markLeaf<T extends object>(leaf: Leaf<T>, context: MarkContext<T>): void {
	const tree = context.tree;
	if (leaf.stamp === getMasterTree(tree).stamp) {
		const staticRoot = context.staticRoot;
		if (staticRoot) markLeafQuery(staticRoot, leaf, false, context);

		for (let node: TreeNode<T> = leaf; node.parent; node = node.parent) {
			if (node === node.parent.a) {
				markLeafQuery(node.parent.b, leaf, true, context);
			} else {
				markLeafQuery(node.parent.a, leaf, false, context);
			}
		}
	} else {
		let pair = leaf.pairs;
		while (pair) {
			if (leaf === pair.b.leaf) {
				pair.id = context.func(pair.a.leaf.obj, leaf.obj, pair.id);
				pair = pair.b.next;
			} else {
				pair = pair.a.next;
			}
		}
	}
}

function markSubtree<T extends object>(subtree: TreeNode<T>, context: MarkContext<T>): void {
	if (isLeaf(subtree)) {
		markLeaf(subtree, context);
	} else {
		markSubtree(subtree.a, context);
		markSubtree(subtree.b, context);
	}
}

function leafNew<T extends object>(tree: BBTree<T>, obj: T): Leaf<T> {
	return { obj, bb: getBB(tree, obj), parent: null, stamp: 0, pairs: null };
}

function leafUpdate<T extends object>(leaf: Leaf<T>, tree: BBTree<T>): boolean {
	const bb = tree.bbfunc(leaf.obj);
	if (bbContainsBB(leaf.bb, bb)) return false;

	const root = tree.root;
	assertSoft(root !== null, 'Internal Error: Leaf is not in the tree.');

	leaf.bb = getBB(tree, leaf.obj);
	tree.root = subtreeInsert(subtreeRemove(root, leaf), leaf);

	pairsClear(leaf);
	leaf.stamp = getMasterTree(tree).stamp;

	return true;
}

function leafAddPairs<T extends object>(leaf: Leaf<T>, tree: BBTree<T>): void {
	const dynamicIndex = tree.dynamicIndex;
	if (dynamicIndex) {
		const dynamicTree = getTree(dynamicIndex);
		if (dynamicTree && dynamicTree.root) {
			markLeafQuery(dynamicTree.root, leaf, true, { tree: dynamicTree, staticRoot: null, func: voidQueryFunc });
		}
	} else {
		const staticRoot = getRootIfTree(tree.staticIndex);
		markLeaf(leaf, { tree, staticRoot, func: voidQueryFunc });
	}
}

function partitionNodes<T>(nodes: Leaf<T>[], offset: number, count: number): TreeNode<T> {
	if (count === 1) return nodes[offset];
	if (count === 2) return nodeNew(nodes[offset], nodes[offset + 1]);

	// Find the AABB for these nodes.
	let bb = nodes[offset].bb;
	for (let i = 1; i < count; i++) bb = bbMerge(bb, nodes[offset + i].bb);

	// Split it on its longest axis.
	const splitWidth = bb.r - bb.l > bb.t - bb.b;

	// Sort the bounds and use the median as the splitting point.
	const bounds = new Float64Array(count * 2);
	for (let i = 0; i < count; i++) {
		const nodeBB = nodes[offset + i].bb;
		bounds[2 * i + 0] = splitWidth ? nodeBB.l : nodeBB.b;
		bounds[2 * i + 1] = splitWidth ? nodeBB.r : nodeBB.t;
	}
	bounds.sort();
	const split = (bounds[count - 1] + bounds[count]) * 0.5;

	const a = splitWidth ? bbNew(bb.l, bb.b, split, bb.t) : bbNew(bb.l, bb.b, bb.r, split);
	const b = splitWidth ? bbNew(split, bb.b, bb.r, bb.t) : bbNew(bb.l, split, bb.r, bb.t);

	// Partition the nodes.
	let right = count;
	for (let left = 0; left < right;) {
		const node = nodes[offset + left];
		if (bbMergedArea(node.bb, b) < bbMergedArea(node.bb, a)) {
			right--;
			nodes[offset + left] = nodes[offset + right];
			nodes[offset + right] = node;
		} else {
			left++;
		}
	}

	if (right === count) {
		// The split failed to separate anything; fall back to incremental insertion.
		let node = subtreeInsert(null, nodes[offset]);
		for (let i = 1; i < count; i++) node = subtreeInsert(node, nodes[offset + i]);
		return node;
	}

	return nodeNew(
		partitionNodes(nodes, offset, right),
		partitionNodes(nodes, offset + right, count - right),
	);
}

/**
 * Bounding box tree spatial index (cpBBTree). Uses temporal coherence through the pairs it
 * caches between leaves, and is the default index for spaces.
 */
export class BBTree<T extends object> extends SpatialIndex<T> {
	velocityFunc: BBTreeVelocityFunc<T> | null = null;
	leaves = new HashSet<T, Leaf<T>>(0, (obj, leaf) => obj === leaf.obj);
	root: TreeNode<T> | null = null;
	stamp = 0;

	constructor(bbfunc: SpatialIndexBBFunc<T>, staticIndex: SpatialIndex<T> | null) {
		super(bbfunc, staticIndex);
	}

	/** Set the velocity function to enable temporal coherence. */
	setVelocityFunc(func: BBTreeVelocityFunc<T> | null): void {
		this.velocityFunc = func;
	}

	count(): number {
		return this.leaves.count();
	}

	each(func: (obj: T) => void): void {
		this.leaves.each(leaf => func(leaf.obj));
	}

	contains(obj: T, hashid: HashValue): boolean {
		return this.leaves.find(hashid, obj) !== null;
	}

	insert(obj: T, hashid: HashValue): void {
		const leaf = this.leaves.insert(hashid, obj, o => leafNew(this, o));

		this.root = subtreeInsert(this.root, leaf);

		leaf.stamp = getMasterTree(this).stamp;
		leafAddPairs(leaf, this);
		incrementStamp(this);
	}

	remove(obj: T, hashid: HashValue): void {
		const leaf = this.leaves.remove(hashid, obj);
		assertHard(leaf !== null && this.root !== null, 'Cannot remove an object that is not in the tree.');

		this.root = subtreeRemove(this.root, leaf);
		pairsClear(leaf);
	}

	reindexQuery(func: SpatialIndexQueryFunc<T, T>): void {
		if (!this.root) return;

		// LeafUpdate() may modify this.root. Don't cache it.
		this.leaves.each(leaf => leafUpdate(leaf, this));

		const staticIndex = this.staticIndex;
		const staticRoot = getRootIfTree(staticIndex);

		const root = this.root;
		if (root) markSubtree(root, { tree: this, staticRoot, func });
		if (staticIndex && !staticRoot) this.collideStatic(staticIndex, func);

		incrementStamp(this);
	}

	reindex(): void {
		this.reindexQuery(voidQueryFunc);
	}

	reindexObject(obj: T, hashid: HashValue): void {
		const leaf = this.leaves.find(hashid, obj);
		if (leaf) {
			if (leafUpdate(leaf, this)) leafAddPairs(leaf, this);
			incrementStamp(this);
		}
	}

	segmentQuery<U>(obj: U, a: Vect, b: Vect, tExit: number, func: SpatialIndexSegmentQueryFunc<U, T>): void {
		const root = this.root;
		if (root) subtreeSegmentQuery(root, obj, a, b, tExit, func);
	}

	query<U>(obj: U, bb: BB, func: SpatialIndexQueryFunc<U, T>): void {
		if (this.root) subtreeQuery(this.root, obj, bb, func);
	}

	/** Perform a static top down optimization of the tree. */
	optimize(): void {
		if (!this.root) return;

		const nodes: Leaf<T>[] = [];
		this.leaves.each(leaf => nodes.push(leaf));
		this.root = partitionNodes(nodes, 0, nodes.length);
	}
}
