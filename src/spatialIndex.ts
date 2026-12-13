import type { BB } from './bb.js';
import { type CollisionID, type HashValue, assertHard } from './types.js';
import type { Vect } from './vect.js';

/** Returns the bounding box of an object stored in a spatial index. */
export type SpatialIndexBBFunc<T> = (obj: T) => BB;
/** Called for each pair of objects with overlapping bounding boxes. Returns the collision id to cache for the pair. */
export type SpatialIndexQueryFunc<A, B> = (obj1: A, obj2: B, id: CollisionID) => CollisionID;
/** Called for each object a segment query passes near. Returns the fraction along the segment where it was hit. */
export type SpatialIndexSegmentQueryFunc<A, B> = (obj1: A, obj2: B) => number;

/**
 * Spatial indexes accelerate collision detection and spatial queries. They store arbitrary
 * objects and ask the bbfunc callback for an object's bounding box when they need it.
 *
 * A dynamic index can be paired with a static index; reindexQuery() then also reports pairs
 * between the dynamic objects and the static ones.
 */
export abstract class SpatialIndex<T extends object> {
	staticIndex: SpatialIndex<T> | null;
	dynamicIndex: SpatialIndex<T> | null = null;

	constructor(public bbfunc: SpatialIndexBBFunc<T>, staticIndex: SpatialIndex<T> | null) {
		this.staticIndex = staticIndex;

		if (staticIndex) {
			assertHard(!staticIndex.dynamicIndex, 'This static index is already associated with a dynamic index.');
			staticIndex.dynamicIndex = this;
		}
	}

	/** Number of objects in the index. */
	abstract count(): number;
	/** Calls func once for each object in the index. */
	abstract each(func: (obj: T) => void): void;
	/** Returns true if the index contains obj. Most indexes use hashed storage, so the hash value is required too. */
	abstract contains(obj: T, hashid: HashValue): boolean;
	/** Add an object to the index. Most indexes use hashed storage, so the hash value is required too. */
	abstract insert(obj: T, hashid: HashValue): void;
	/** Remove an object from the index. Most indexes use hashed storage, so the hash value is required too. */
	abstract remove(obj: T, hashid: HashValue): void;
	/** Perform a full reindex. */
	abstract reindex(): void;
	/** Reindex a single object. */
	abstract reindexObject(obj: T, hashid: HashValue): void;
	/**
	 * Reindex and find all potentially overlapping pairs at once, calling func once for each.
	 * Objects in the paired static index are collided against too.
	 */
	abstract reindexQuery(func: SpatialIndexQueryFunc<T, T>): void;
	/** Rectangle query, calling func for each potential match. obj is passed through to func. */
	abstract query<U>(obj: U, bb: BB, func: SpatialIndexQueryFunc<U, T>): void;
	/** Segment query, calling func for each potential match. obj is passed through to func. */
	abstract segmentQuery<U>(obj: U, a: Vect, b: Vect, tExit: number, func: SpatialIndexSegmentQueryFunc<U, T>): void;

	/** Collide the objects in this index against the objects in staticIndex using func. */
	collideStatic(staticIndex: SpatialIndex<T> | null, func: SpatialIndexQueryFunc<T, T>): void {
		if (staticIndex && staticIndex.count() > 0) {
			this.each(obj => staticIndex.query(obj, this.bbfunc(obj), func));
		}
	}
}
