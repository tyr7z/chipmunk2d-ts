// Entry point of a HastySpace solver thread. It blocks on its control block and runs
// solvePacked() each time the main thread asks.
import {
	COMMAND_EXIT, CONTROL_COMMAND, CONTROL_DONE, CONTROL_FAILED, CONTROL_READY, CONTROL_SEQ,
	type SolverThreadInit, float64View, int32View, solvePacked,
} from './hastySolver.js';

// Host APIs, declared here because the library compiles without DOM or Node types.
declare const addEventListener: ((type: 'message', listener: (event: { data: SolverThreadInit }) => void) => void) | undefined;
declare const process: {
	getBuiltinModule?(id: 'node:worker_threads'): {
		parentPort: { on(event: 'message', listener: (init: SolverThreadInit) => void): void } | null;
	};
} | undefined;

function serve(init: SolverThreadInit): void {
	const control = new Int32Array(init.control);
	let ints = int32View(init.ints);
	let floats = float64View(init.floats);

	Atomics.store(control, CONTROL_READY, 1);
	Atomics.notify(control, CONTROL_READY);

	let seq = 0;
	for (;;) {
		Atomics.wait(control, CONTROL_SEQ, seq);
		seq = Atomics.load(control, CONTROL_SEQ);
		if (Atomics.load(control, CONTROL_COMMAND) === COMMAND_EXIT) return;

		// The main thread grows the buffers before it sends the command.
		if (ints.byteLength !== init.ints.byteLength) ints = int32View(init.ints);
		if (floats.byteLength !== init.floats.byteLength) floats = float64View(init.floats);

		try {
			solvePacked(ints, floats);
		} catch (error) {
			Atomics.store(control, CONTROL_FAILED, 1);
			throw error;
		} finally {
			Atomics.store(control, CONTROL_DONE, seq);
			Atomics.notify(control, CONTROL_DONE);
		}
	}
}

if (typeof addEventListener === 'function') {
	addEventListener('message', event => serve(event.data));
} else {
	const port = typeof process === 'object' ? process.getBuiltinModule?.('node:worker_threads').parentPort : null;
	if (!port) throw new Error('Chipmunk error: hastyWorker.js must run as a worker thread.');
	port.on('message', serve);
}
