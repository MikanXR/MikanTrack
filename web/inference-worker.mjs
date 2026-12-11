// The inference worker: runs the tracker's models under onnxruntime-web.
//
// The tracker module sleeps in its own worker while a model runs, so it cannot
// await a session itself. It writes a request block into its memory, which is
// shared with this worker, posts the block's address down the port, and
// sleeps on the block's first word. This worker answers in place and wakes it.
//
// Messages on the worker itself, from the page:
//   { type: 'init', port, ortUrl, modelBase, webgpuModels }
//   { type: 'timings' }          answered with every model's runs and their time
// Messages on the port, from the tracker worker:
//   { type: 'memory', memory }   the tracker module's WebAssembly.Memory
//   <number>                     the address of a request block

// The request block as 32-bit words, in the order OnnxSessionWeb.cpp declares
const STATE = 0, OP = 1, SESSION_ID = 2, PATH_PTR = 3, PATH_LENGTH = 4, PREFER_GPU = 5;
const REPLY_PTR = 6, REPLY_CAPACITY = 7, REPLY_LENGTH = 8;
const INPUT_PTR = 9, INPUT_COUNT = 10, INPUT_RANK = 11, INPUT_SHAPE = 12;
const MAX_RANK = 8, MAX_OUTPUTS = 8;
const OUTPUT_COUNT = INPUT_SHAPE + MAX_RANK;
const OUTPUTS = OUTPUT_COUNT + 1;
const OUT_PTR = 0, OUT_CAPACITY = 1, OUT_COUNT = 2, OUT_RANK = 3, OUT_SHAPE = 4, OUT_WORDS = 4 + MAX_RANK;
const BLOCK_WORDS = OUTPUTS + MAX_OUTPUTS * OUT_WORDS;

const STATE_DONE = 2, STATE_FAILED = 3, STATE_NEED_ROOM = 4;
const OP_CREATE = 1, OP_RUN = 2, OP_FETCH = 3, OP_RELEASE = 4;

let ort = null;
let memory = null;
let modelBase = '';
let webgpuModels = [];
let hasWebGpu = false;
const sessions = new Map();

// The memory's buffer changes when the module grows it, so every view is
// made at the moment of use
const words = (blockPtr) => new Int32Array(memory.buffer, blockPtr, BLOCK_WORDS);

function writeReply(block, text) {
	const bytes = new TextEncoder().encode(text);
	const length = Math.min(bytes.length, block[REPLY_CAPACITY]);
	new Uint8Array(memory.buffer, block[REPLY_PTR] >>> 0, length).set(bytes.subarray(0, length));
	block[REPLY_LENGTH] = length;
}

async function createSession(block) {
	// A copy first: a decoder takes no view of shared memory
	const pathBytes = new Uint8Array(memory.buffer, block[PATH_PTR] >>> 0, block[PATH_LENGTH]).slice();
	const path = new TextDecoder().decode(pathBytes);
	const fileName = path.substring(path.lastIndexOf('/') + 1);
	const response = await fetch(new URL(path, modelBase));
	if (!response.ok)
		throw new Error(`${path}: HTTP ${response.status}`);
	const bytes = new Uint8Array(await response.arrayBuffer());

	// The small models run faster on the WASM provider than on WebGPU, so
	// only the models the page names go to the GPU
	const wantGpu = hasWebGpu && block[PREFER_GPU] !== 0 && webgpuModels.includes(fileName);
	let session = null;
	let provider = 'WASM';
	if (wantGpu) {
		try {
			session = await ort.InferenceSession.create(bytes, { executionProviders: ['webgpu'], graphOptimizationLevel: 'all' });
			provider = 'WebGPU';
		} catch (error) {
			console.warn(`inference: ${fileName} failed on WebGPU (${error}), falling back to WASM`);
		}
	}
	if (session === null)
		session = await ort.InferenceSession.create(bytes, { executionProviders: ['wasm'], graphOptimizationLevel: 'all' });

	const describe = (names, metadata) => names.map((name, index) => ({
		name,
		shape: (metadata?.[index]?.shape ?? []).map((dimension) => (typeof dimension === 'number' ? dimension : -1)),
	}));
	sessions.set(block[SESSION_ID], { session, last: null, model: fileName, provider, runs: 0, runMs: 0 });
	writeReply(block, JSON.stringify({
		ep: provider,
		inputs: describe(session.inputNames, session.inputMetadata),
		outputs: describe(session.outputNames, session.outputMetadata),
	}));
}

// Writes each held output's size and shape, and its floats when every
// output fits the room the block gives
function copyOutputs(block, entry) {
	const tensors = entry.last;
	let fits = tensors.length <= block[OUTPUT_COUNT];
	tensors.forEach((tensor, index) => {
		const base = OUTPUTS + index * OUT_WORDS;
		block[base + OUT_COUNT] = tensor.data.length;
		block[base + OUT_RANK] = Math.min(tensor.dims.length, MAX_RANK);
		for (let dimension = 0; dimension < block[base + OUT_RANK]; ++dimension)
			block[base + OUT_SHAPE + dimension] = tensor.dims[dimension];
		if (tensor.data.length > block[base + OUT_CAPACITY])
			fits = false;
	});
	if (!fits)
		return STATE_NEED_ROOM;
	tensors.forEach((tensor, index) => {
		const base = OUTPUTS + index * OUT_WORDS;
		new Float32Array(memory.buffer, block[base + OUT_PTR] >>> 0, tensor.data.length).set(tensor.data);
	});
	return STATE_DONE;
}

async function runSession(block, entry) {
	// A copy: the provider may keep the input past this call's return
	const input = new Float32Array(memory.buffer, block[INPUT_PTR] >>> 0, block[INPUT_COUNT]).slice();
	const shape = Array.from(block.subarray(INPUT_SHAPE, INPUT_SHAPE + block[INPUT_RANK]));
	const session = entry.session;
	const results = await session.run({ [session.inputNames[0]]: new ort.Tensor('float32', input, shape) });
	entry.last = session.outputNames.map((name) => results[name]);
}

async function handleRequest(blockPtr) {
	let state = STATE_DONE;
	try {
		const block = words(blockPtr);
		const op = block[OP];
		const entry = sessions.get(block[SESSION_ID]);
		if (op === OP_CREATE) {
			await createSession(block);
		} else if (entry === undefined) {
			throw new Error(`no session ${block[SESSION_ID]}`);
		} else if (op === OP_RUN) {
			// A run's time as the tracker waits for it: the model and its
			// outputs' copy
			const started = performance.now();
			await runSession(block, entry);
			state = copyOutputs(words(blockPtr), entry);
			entry.runs++;
			entry.runMs += performance.now() - started;
		} else if (op === OP_FETCH) {
			state = copyOutputs(block, entry);
		} else if (op === OP_RELEASE) {
			sessions.delete(block[SESSION_ID]);
			await entry.session.release();
		}
	} catch (error) {
		state = STATE_FAILED;
		writeReply(words(blockPtr), String(error?.message ?? error));
	}
	const block = words(blockPtr);
	Atomics.store(block, STATE, state);
	Atomics.notify(block, STATE);
}

self.onmessage = async (event) => {
	const message = event.data;
	if (message.type === 'timings') {
		self.postMessage({
			type: 'timings',
			models: Array.from(sessions.values(), (entry) => ({
				model: entry.model, provider: entry.provider, runs: entry.runs, runMs: entry.runMs,
			})),
		});
		return;
	}
	if (message.type !== 'init')
		return;
	try {
		ort = await import(message.ortUrl);
		ort.env.wasm.wasmPaths = message.ortUrl.substring(0, message.ortUrl.lastIndexOf('/') + 1);
		modelBase = message.modelBase;
		webgpuModels = message.webgpuModels ?? [];
		hasWebGpu = webgpuModels.length > 0 && !!(await navigator.gpu?.requestAdapter());
		message.port.onmessage = (portEvent) => {
			if (typeof portEvent.data === 'number')
				handleRequest(portEvent.data);
			else if (portEvent.data?.type === 'memory')
				memory = portEvent.data.memory;
		};
		self.postMessage({ type: 'ready', webgpu: hasWebGpu });
	} catch (error) {
		self.postMessage({ type: 'error', message: String(error?.message ?? error) });
	}
};
