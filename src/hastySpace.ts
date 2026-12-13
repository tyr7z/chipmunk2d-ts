import {
	COMMAND_EXIT, COMMAND_SOLVE, CONTROL_COMMAND, CONTROL_DONE, CONTROL_FAILED, CONTROL_LENGTH, CONTROL_READY, CONTROL_SEQ,
	SolverBuffers, hasGrowableSharedMemory, solvePacked,
} from './hastySolver.js';
import { Space } from './space.js';
import { assertHard } from './types.js';

// Host APIs, declared here because the library compiles without DOM or Node types.
interface URL {
	readonly href: string;
}
declare const URL: new (url: string, base: string) => URL;
interface SolverThread {
	postMessage(init: { control: SharedArrayBuffer; ints: SharedArrayBuffer; floats: SharedArrayBuffer }): void;
	terminate(): void;
}
declare const Worker: (new (url: URL, options: { type: 'module' }) => SolverThread & {
	addEventListener(type: 'error', listener: (event: unknown) => void): void;
}) | undefined;
declare const process: {
	getBuiltinModule?(id: 'node:worker_threads'): {
		Worker: new (url: URL) => SolverThread & { on(event: 'error', listener: (error: unknown) => void): void; unref(): void };
	};
} | undefined;
declare const navigator: { hardwareConcurrency?: number } | undefined;

// Right now using more than 2 threads probably won't help your performance any.
const MAX_THREADS = 2;

// Number of constraints (plus contacts) that must exist per step to start the worker threads.
const CONSTRAINT_COUNT_THRESHOLD = 50;

const THREAD_START_TIMEOUT_MS = 10_000;

interface SolverWorker {
	readonly thread: SolverThread;
	readonly control: Int32Array;
	/** Seq of the last command sent. */
	seq: number;
	/** Set by the thread's error event. */
	failure: { cause: unknown } | null;
}

function sendCommand(worker: SolverWorker, command: number): void {
	Atomics.store(worker.control, CONTROL_COMMAND, command);
	worker.seq = Atomics.add(worker.control, CONTROL_SEQ, 1) + 1;
	Atomics.notify(worker.control, CONTROL_SEQ);
}

function threadFailed(worker: SolverWorker): boolean {
	return worker.failure !== null || Atomics.load(worker.control, CONTROL_FAILED) !== 0;
}

function threadFailure(worker: SolverWorker): Error {
	return new Error('Chipmunk error: A HastySpace solver thread failed.', worker.failure ?? undefined);
}

// Atomics.wait() throws on a browser's main thread.
function hostCanBlock(): boolean {
	try {
		Atomics.wait(new Int32Array(new SharedArrayBuffer(Int32Array.BYTES_PER_ELEMENT)), 0, 1, 0);
		return true;
	} catch (error) {
		if (error instanceof TypeError) return false;
		throw error;
	}
}

function spawnSolverThread(onError: (error: unknown) => void): SolverThread {
	if (typeof Worker === 'function') {
		const worker = new Worker(new URL('./hastyWorker.js', import.meta.url), { type: 'module' });
		worker.addEventListener('error', onError);
		return worker;
	}

	const workerThreads = typeof process === 'object' ? process.getBuiltinModule?.('node:worker_threads') : undefined;
	assertHard(workerThreads !== undefined, 'HastySpace threads need Web Workers or node:worker_threads (Node 20.16 or newer).');
	const worker = new workerThreads.Worker(new URL('./hastyWorker.js', import.meta.url));
	worker.on('error', onError);
	// An idle solver thread shouldn't keep the process alive.
	worker.unref();
	return worker;
}

function startWorker(buffers: SolverBuffers): SolverWorker {
	const controlBuffer = new SharedArrayBuffer(CONTROL_LENGTH * Int32Array.BYTES_PER_ELEMENT);
	const worker: SolverWorker = {
		thread: spawnSolverThread(error => { worker.failure = { cause: error }; }),
		control: new Int32Array(controlBuffer),
		seq: 0,
		failure: null,
	};
	worker.thread.postMessage({ control: controlBuffer, ints: buffers.ints, floats: buffers.floats });
	return worker;
}

function hostConcurrency(): number {
	return typeof navigator === 'object' && navigator.hardwareConcurrency !== undefined ? navigator.hardwareConcurrency : 1;
}

/**
 * A space with a faster impulse solver that can also run on two threads, like cpHastySpace.
 *
 * On one thread, the default, it solves on typed arrays and steps bit for bit like Space. With two
 * threads, steps with more than 50 arbiters and constraints run the solver on the calling thread
 * and a worker at once, each doing half the iterations over shared memory. The threads race on body
 * velocities like the C library's do, so those steps are not deterministic.
 *
 * The typed-array solver needs growable SharedArrayBuffers. Browsers only provide SharedArrayBuffer
 * to cross-origin isolated pages; without it the space solves like Space, on one thread. Steps with
 * a joint that overrides applyImpulse() also solve like Space. Call free() to stop the worker.
 */
export class HastySpace extends Space {
	private threads = 1;
	private workers: SolverWorker[] = [];
	private readonly buffers = hasGrowableSharedMemory() ? new SolverBuffers() : null;

	/** Number of threads the solver uses. */
	getThreads(): number {
		return this.threads;
	}

	/**
	 * Set the number of threads the solver uses, at most 2. 0 uses one thread per logical
	 * processor. Waits for the worker to start where the host allows blocking. A browser's main
	 * thread can't block, so there steps stay on one thread until the worker is running.
	 */
	setThreads(threads: number): void {
		assertHard(Number.isInteger(threads) && threads >= 0, 'The thread count must be a non-negative integer.');
		this.haltThreads();

		const count = Math.min(threads === 0 ? hostConcurrency() : threads, MAX_THREADS);
		if (count === 1) return;

		const buffers = this.buffers;
		assertHard(
			buffers !== null,
			'HastySpace threads need growable SharedArrayBuffers: Node 20, Chrome 111, Firefox 119 or Safari 16.4, ' +
			'and in browsers a cross-origin isolated page.',
		);
		for (let i = 1; i < count; i++) {
			this.workers.push(startWorker(buffers));
		}
		this.threads = count;

		if (!hostCanBlock()) return;
		for (const worker of this.workers) {
			if (Atomics.wait(worker.control, CONTROL_READY, 0, THREAD_START_TIMEOUT_MS) === 'timed-out') {
				this.haltThreads();
				throw new Error(`Chipmunk error: The HastySpace solver thread did not start within ${THREAD_START_TIMEOUT_MS} ms.`);
			}
		}
	}

	/** Stops the solver thread. The space keeps working on one thread. */
	free(): void {
		this.haltThreads();
	}

	protected override solveImpulses(dt: number): void {
		const buffers = this.buffers;
		const workers = this.workers;
		const threaded = workers.length > 0 &&
			this.arbiters.length + this.constraints.length > CONSTRAINT_COUNT_THRESHOLD &&
			this.workersReady();
		const iterations = Math.ceil(this.iterations / (threaded ? this.threads : 1));
		if (buffers === null || !buffers.pack(this.arbiters, this.constraints, dt, iterations)) {
			super.solveImpulses(dt);
			return;
		}

		if (threaded) {
			for (const worker of workers) sendCommand(worker, COMMAND_SOLVE);
		}
		solvePacked(buffers.intView, buffers.floatView);
		if (threaded) {
			for (const worker of workers) {
				while (Atomics.load(worker.control, CONTROL_DONE) !== worker.seq) {
					// Spin: the worker runs as many iterations as this thread, and a browser's main
					// thread can't use Atomics.wait().
				}
				if (threadFailed(worker)) throw threadFailure(worker);
			}
		}

		buffers.unpack(this.arbiters, this.constraints);
	}

	private workersReady(): boolean {
		for (const worker of this.workers) {
			if (threadFailed(worker)) throw threadFailure(worker);
			if (Atomics.load(worker.control, CONTROL_READY) === 0) return false;
		}
		return true;
	}

	private haltThreads(): void {
		for (const worker of this.workers) {
			sendCommand(worker, COMMAND_EXIT);
			worker.thread.terminate();
		}
		this.workers = [];
		this.threads = 1;
	}
}
