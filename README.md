# chipmunk2d-ts

A TypeScript port of [Chipmunk2D](https://github.com/slembcke/Chipmunk2D) 7.0.3, the 2D rigid body physics library, ported from commit `f2f3d66`.

It covers bodies, circle/segment/polygon shapes, GJK/EPA collision, the impulse solver, sleeping, collision handlers, space queries, all ten joints, the BBTree, spatial hash and 1D sweep broadphases, debug drawing, the polyline and marching squares utilities, and `HastySpace` with its faster and multithreaded solver.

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

## HastySpace

`HastySpace` is the port of `cpHastySpace`: a `Space` with a faster impulse solver, which can also run on two threads.

```ts
import { HastySpace } from 'chipmunk2d-ts';

const space = new HastySpace(); // one thread: steps bit for bit like Space
space.setThreads(2);            // optional: solve on this thread and a worker
// Build and step it like a Space.
space.free();                   // stops the worker
```

- **One thread, the default.** The solver runs on typed arrays instead of the `Body` and `Contact` objects. The results are bit-identical to `Space`, and contact-heavy steps take less than half the time.
- **Two threads.** Steps with more than 50 arbiters and constraints run the solver on the calling thread and a worker at once, each doing half the iterations over shared memory. Like the C library's threads, they race on body velocities, so these steps aren't deterministic. In the benchmarks below the second thread doesn't make steps faster. Both threads write the same body velocities, and collision detection, which stays on one thread, is now most of a step.
- **Requirements.** The typed-array solver needs growable `SharedArrayBuffer`s: Node 20, Chrome 111, Firefox 119 or Safari 16.4. Browsers only provide `SharedArrayBuffer` to [cross-origin isolated](https://developer.mozilla.org/en-US/docs/Web/API/Window/crossOriginIsolated) pages. Without it, `HastySpace` solves like `Space` and `setThreads(2)` throws.
- **Workers.** The worker runs `dist/hastyWorker.js`, started with `new Worker(new URL('./hastyWorker.js', import.meta.url), { type: 'module' })`, the form bundlers such as Vite and webpack 5 detect. Node uses `node:worker_threads` (Node 20.16 or 22.3 and newer), and the worker doesn't keep the process alive.
- **Starting.** `setThreads()` waits up to 10 seconds for the worker to start. A browser's main thread can't block, so there steps solve on one thread until the worker is running.
- **Custom joints.** The typed-array solver only has the built-in joints' solvers. A step with a joint that overrides `applyImpulse()` solves like `Space`.
- **Differences from C.** `setThreads(0)` uses one thread per logical processor, capped at 2, on every platform. The C library does that only on Apple platforms and uses 1 thread elsewhere. `free()` only stops the worker; the space keeps working. The typed-array solver takes the place of the C library's ARM NEON solver.

Milliseconds per step on Node 22 with 10 iterations, for box pyramids of 20 and 40 rows:

| Scene | `Space` | `HastySpace`, 1 thread | `HastySpace`, 2 threads |
| --- | --- | --- | --- |
| 210 boxes, about 400 arbiters | 3.6 | 1.4 | 1.6 |
| 820 boxes, about 1,600 arbiters | 20 | 7.9 | 7.8 |

At 40 iterations the 820-box pyramid takes 33 ms with `Space`, 10.3 ms with one thread and 10.9 ms with two. In Chromium, the 210-box pyramid takes 1.7 ms with `Space` and 0.9 ms with one thread.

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
| `cpHastySpaceNew()`, `cpHastySpaceStep(space, dt)`, `cpHastySpaceFree(space)` | `new HastySpace()`, `space.step(dt)`, `space.free()` |
| `cpHastySpaceSetThreads(space, n)`, `cpHastySpaceGetThreads(space)` | `space.setThreads(n)`, `space.getThreads()` |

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
- **Not ported.** The FFI and Objective-C blocks entry points.

## Fixed upstream bugs

These two behaviors differ from the C library on purpose. The reference scenes exercise neither.

- `space.setGravity()` wakes every sleeping body. The C code deletes from the sleeping component list while iterating it, so with several separate sleeping groups it wakes only some of them, although the 7.0.1 changelog says that changing gravity wakes up all objects.
- A segment query that starts inside a shape reports its start point as the hit point. The C library reports alpha 0 with the query's end point.

## Behavior kept from the C library

The port reproduces these upstream behaviors on purpose, so simulations stay identical to the C library:

- `space.reindexStatic()` doesn't pair a moved static shape with dynamic shapes that aren't moving. `space.reindexShape()` and `space.reindexShapesForBody()` do. The reference scenes include both cases.
- `SegmentShape.setEndpoints()` computes the normal with `vperp`, while the constructor uses `vrperp`. This only swaps the order of a segment's contact points.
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
- `HastySpace`: the typed-array solver against the object solver, bit for bit with every joint type, and the worker thread

## License

MIT, as Chipmunk2D. See [LICENSE](LICENSE). `cpPolyline.c`, `cpMarch.c` and `cpHastySpace.c` still carry "All rights reserved" headers from when they were Chipmunk Pro features. The 7.0.0 changelog made all Chipmunk Pro features free and open source, so the repository's MIT license covers them.
