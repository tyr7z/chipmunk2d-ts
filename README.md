# chipmunk2d-ts

A TypeScript port of [Chipmunk2D](https://github.com/slembcke/Chipmunk2D) 7.0.3, the 2D rigid body physics library, ported from commit `f2f3d66`.

It covers bodies, circle/segment/polygon shapes, GJK/EPA collision, the impulse solver, sleeping, collision handlers, space queries, all ten joints, the BBTree, spatial hash and 1D sweep broadphases, debug drawing, and the polyline and marching squares utilities.

Given the same results from `sin`, `cos`, `pow`, `exp` and `acos`, the port's arithmetic matches the C library bit for bit. See [Verification](#verification).

## Usage

```ts
import { Body, CircleShape, SegmentShape, Space, momentForCircle, v, vzero } from 'chipmunk2d-ts';

const space = new Space();
space.setGravity(v(0, -100));

const ground = space.addShape(new SegmentShape(space.getStaticBody(), v(-20, 5), v(20, -5), 0));
ground.setFriction(1);

const radius = 5;
const mass = 1;
const ball = space.addBody(new Body(mass, momentForCircle(mass, 0, radius, vzero)));
ball.setPosition(v(0, 15));
space.addShape(new CircleShape(ball, radius, vzero)).setFriction(0.7);

for (let time = 0; time < 2; time += 1 / 60) {
	space.step(1 / 60);
}
```

## Build and test

```sh
npm install
npm run build   # compiles src/ to dist/ with declarations
npm test        # compiles src/ and test/ to build/ and runs node --test
```

Needs Node 22 or newer for the test runner's glob support.

## Mapping from the C API

The port drops the `cp` prefix. The rest of the mapping follows these rules:

| C | TypeScript |
| --- | --- |
| `cpBodyNew(m, i)`, `cpSpaceNew()` | `new Body(m, i)`, `new Space()` |
| `cpBodySetPosition(body, p)` | `body.setPosition(p)` |
| `cpv`, `cpvadd`, `cpvzero` | `v`, `vadd`, `vzero` |
| `cpBBNew`, `cpTransformMult`, `cpTransformbBB` | `bbNew`, `transformMult`, `transformBB` |
| `cpMomentForCircle`, `cpConvexHull` | `momentForCircle`, `convexHull` |
| `cpBodyNewStatic()`, `cpBodyNewKinematic()` | `Body.newStatic()`, `Body.newKinematic()` |
| `cpBoxShapeNew`, `cpBoxShapeNew2`, `cpPolyShapeNewRaw` | `PolyShape.box`, `PolyShape.box2`, `PolyShape.raw` |
| `cpPivotJointNew(a, b, pivot)`, `cpPivotJointNew2(...)` | `PivotJoint.fromPivot(a, b, pivot)`, `new PivotJoint(...)` |
| `CP_BODY_TYPE_STATIC`, `CP_SHAPE_FILTER_ALL` | `BodyType.Static`, `SHAPE_FILTER_ALL` |
| `cpBBTreeOptimize(index)`, `cpSpaceHashResize(hash, ...)` | `tree.optimize()`, `hash.resize(...)` |
| `cpCircleShapeSetRadius` and the rest of `chipmunk_unsafe.h` | `circle.setRadius(...)`, documented as unsafe |

Other differences:

- **Callbacks.** Closures replace the `void *data` arguments. Iterators receive only the object (`space.eachBody(body => ...)`). Collision handler callbacks keep the C signature `(arbiter, space, userData)`.
- **Out parameters become return values.**
  - `shape.pointQuery(p)` returns the info.
  - `shape.segmentQuery(a, b, r)`, `space.pointQueryNearest(...)` and `space.segmentQueryFirst(...)` return the info, or `null` on a miss.
  - `arbiter.getShapes()` and `arbiter.getBodies()` return pairs.
  - `convexHull(verts, tol)` returns `{ hull, first }`.
  - `ContactPointSet.points` is an array, so there is no `count` field.
- **Memory.** Alloc/Init/Destroy/Free and the internal object pools are gone; the garbage collector handles all of it.
- **Types.** Collision types, groups and bitmasks are numbers. `WILDCARD_COLLISION_TYPE` is `-1`. Only the double precision build is ported.
- **Assertions.** Hard and soft assertions throw an `Error`; soft assertions are the checks the C library runs in debug builds. Warnings go to `console.warn`.
- **Struct fields.** The fields of `Body`, `Shape`, `Space` and the rest mirror `chipmunk_structs.h` in camelCase (`m_inv` becomes `mInv`). Like the C structs they are private API: use the accessors.
- **Not ported.** `cpHastySpace`, the multithreaded solver, is left out because it needs pthreads. The FFI and Objective-C blocks entry points are left out too.

## Behavior kept from the C library

The port reproduces these upstream behaviors on purpose, so simulations stay identical to the C library:

- `space.setGravity()` deletes from the sleeping component list while iterating it, so with several separate sleeping groups it wakes only some of them. With 4 sleeping bodies resting apart, 2 stay asleep.
- `space.reindexStatic()` doesn't pair a moved static shape with dynamic shapes that aren't moving. `space.reindexShape()` and `space.reindexShapesForBody()` do. The reference scenes include both cases.
- `SegmentShape.setEndpoints()` computes the normal with `vperp`, while the constructor uses `vrperp`.
- A segment query that starts inside a shape reports alpha 0, but the point is the query's end point.
- `constraint.collideBodies` defaults to `true`. The C header documents the default as false, but the code sets it to true.

Two orderings can differ from the C library without affecting any positions:

- When several pairs separate in the same step, their separate callbacks can fire in a different order. The C library orders its arbiter cache by memory address.
- `Sweep1D` sorts with the stable `Array.prototype.sort`, so cells with equal minimums can be visited in a different order than C's `qsort` visits them.

## Verification

`test/reference/harness.c` runs 8 scenes against the C library and prints the state of every body at regular intervals, plus query results, callback counts and geometry results. The scenes cover:

- stacking under the BBTree and under the spatial hash
- every joint type
- sleeping and waking, and kinematic bodies
- collision handlers, wildcards and sensors
- all space queries
- segment terrain with neighbors
- reindexing
- polylines and marching squares, shape collisions and queries, moments and transforms

`test/reference/scenes.ts` runs the same scenes against the port, and `test/reference.test.ts` compares the two outputs in two ways:

1. **Within tolerance (1e-5 relative), always.** V8's `Math.sin`/`cos`/`pow` can differ from the C runtime's in the last bit, and the stacking scenes amplify that to at most about 2e-7 relative over 600 steps. Every label, count and flag still has to match exactly.
2. **Bit for bit, when `test/reference/math.log` exists.** The harness records every transcendental call the C library makes. The test replays those results inside the port, then requires every one of the 1,495 output lines to be identical, and every call to have the same arguments as in C.

`expected.txt` is committed. `math.log` is about 9 MB, so it isn't committed. To regenerate both with MSVC from a Chipmunk2D checkout:

```powershell
./test/reference/build.ps1 -ChipmunkDir path/to/Chipmunk2D
```

The other test files hold the unit tests:

- the hash arithmetic, against `BigInt`
- the three spatial indexes, against brute force
- the joints
- polylines and marching squares
- the space API

A pyramid of 210 boxes (about 400 contacting pairs) steps in about 3.6 ms on Node 22.

## License

MIT, as Chipmunk2D. See [LICENSE](LICENSE).
