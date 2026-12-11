// The tracker worker: hosts the tracker module and feeds it frames.
//
// The module sleeps inside a call while a model runs in the inference worker,
// so this worker answers nothing during a frame. The page sends the next
// frame once the last one's datagrams have come back.
//
// Messages from the page:
//   { type: 'init', port, moduleUrl }          port reaches the inference worker
//   { type: 'create', configJson, width, height, fovDegrees, modelDir, bodyModel, camera, tableUrl }
//                                              camera: { vendorId, productId } as numbers, looked up in the
//                                              webcam table at tableUrl, or nothing
//   { type: 'avatar', bytes, rigJson }         bytes: an ArrayBuffer, or null for no avatar
//   { type: 'frame', id, timestampMs, image }  image: a VideoFrame or an ImageBitmap
//   { type: 'frame', id, timestampMs, rgba, width, height }  raw RGBA rows, top row first
//   { type: 'idle', id, timestampMs }          a step with no camera frame, answered as a frame is
//   { type: 'neutral' }
//   { type: 'audioPort', port }                port delivers { type: 'audio', samples } from the microphone's worklet
//   { type: 'audio', samples, id }             mono samples at 16 kHz. With an id, answered with the mouth frames.
//   { type: 'audioLevels', gainDb, gateDbfs }
//   { type: 'audioStop' }
// Messages to the page:
//   { type: 'ready' } { type: 'avatar', ok }
//   { type: 'created', ok, lens }              lens: { source, diagonalFovDegrees, camera, scaled }
//   { type: 'neutral', ok, neutral }           neutral: the project's frontCamera fields that carry it, or null
//   { type: 'datagrams', id, packets, solved, landmarks, trackMs }
//   { type: 'mouthFrames', id, frames }        per frame its stream index, then its viseme weights
//   { type: 'error', message }

let Module = null;
let canvas = null;
let context = null;
let framePtr = 0;
let frameCapacity = 0;
let audioPtr = 0;
let audioCapacity = 0;

// The memory's buffer changes when the module grows it, so every view is
// made at the moment of use
const bytesAt = (pointer, length) => new Uint8Array(Module.wasmMemory.buffer, pointer, length);

function withText(text, call) {
	const pointer = Module.stringToNewUTF8(text ?? '');
	try {
		return call(pointer);
	} finally {
		Module._free(pointer);
	}
}

function readPixels(image) {
	const width = image.displayWidth ?? image.width;
	const height = image.displayHeight ?? image.height;
	if (canvas === null || canvas.width !== width || canvas.height !== height) {
		canvas = new OffscreenCanvas(width, height);
		context = canvas.getContext('2d', { willReadFrequently: true });
	}
	context.drawImage(image, 0, 0);
	image.close?.();
	return { rgba: context.getImageData(0, 0, width, height).data, width, height };
}

function pushFrame(message) {
	const readStarted = performance.now();
	const pixels = message.image !== undefined ? readPixels(message.image) : message;
	const byteCount = pixels.width * pixels.height * 4;
	if (byteCount > frameCapacity) {
		if (framePtr !== 0)
			Module._free(framePtr);
		framePtr = Module._malloc(byteCount);
		frameCapacity = byteCount;
	}
	bytesAt(framePtr, byteCount).set(pixels.rgba.subarray(0, byteCount));

	const started = performance.now();
	const packetCount = Module._mikanTrackPushFrame(framePtr, pixels.width, pixels.height, message.timestampMs);
	postDatagrams(message, packetCount, performance.now() - started, started - readStarted);
}

function pushIdle(message) {
	const started = performance.now();
	const packetCount = Module._mikanTrackPushIdle(message.timestampMs);
	postDatagrams(message, packetCount, performance.now() - started, 0);
}

// trackMs is the tracker's time on the frame, and readMs the time it took to
// read the frame's pixels and hand them to the module before that
function postDatagrams(message, packetCount, trackMs, readMs) {
	// Copies: the module reuses the datagrams' bytes on the next frame
	const packets = [];
	for (let index = 0; index < packetCount; ++index)
		packets.push(bytesAt(Module._mikanTrackPacketData(index), Module._mikanTrackPacketSize(index)).slice());
	self.postMessage({
		type: 'datagrams',
		id: message.id,
		packets,
		solved: Module._mikanTrackLastFrameSolved() !== 0,
		landmarks: message.wantLandmarks ? Module.UTF8ToString(Module._mikanTrackBodyLandmarks()) : '',
		trackMs,
		readMs,
	}, packets.map((packet) => packet.buffer));
}

function pushAudio(message) {
	const samples = message.samples;
	if (samples.length > audioCapacity) {
		if (audioPtr !== 0)
			Module._free(audioPtr);
		audioPtr = Module._malloc(samples.length * 4);
		audioCapacity = samples.length;
	}
	new Float32Array(Module.wasmMemory.buffer, audioPtr, samples.length).set(samples);
	const frameCount = Module._mikanTrackPushAudio(audioPtr, samples.length);
	if (message.id === undefined)
		return;
	const valueCount = frameCount * (1 + Module._mikanTrackVisemeCount());
	const frames = new Float32Array(Module.wasmMemory.buffer, Module._mikanTrackAudioFrames(), valueCount).slice();
	self.postMessage({ type: 'mouthFrames', id: message.id, frames }, [frames.buffer]);
}

// The webcam table's text into the module, for a camera to look up. A table
// that does not load leaves the camera on the lens it would have without one.
async function loadWebcamTable(url) {
	try {
		const response = await fetch(url);
		if (response.ok)
			withText(await response.text(), (tablePtr) => Module._mikanTrackSetWebcamTable(tablePtr));
	} catch (error) {
		console.warn('MikanTrack: no webcam table at', url);
	}
}

function setAvatar(message) {
	if (message.bytes === null)
		return Module._mikanTrackSetAvatar(0, 0, 0) !== 0;
	const source = new Uint8Array(message.bytes);
	const pointer = Module._malloc(source.length);
	try {
		bytesAt(pointer, source.length).set(source);
		return withText(message.rigJson, (rigPtr) => Module._mikanTrackSetAvatar(pointer, source.length, rigPtr)) !== 0;
	} finally {
		Module._free(pointer);
	}
}

self.onmessage = async (event) => {
	const message = event.data;
	try {
		if (message.type === 'init') {
			const createModule = (await import(message.moduleUrl)).default;
			Module = await createModule({ mikanInferencePort: message.port });
			message.port.postMessage({ type: 'memory', memory: Module.wasmMemory });
			self.postMessage({ type: 'ready' });
		} else if (message.type === 'create') {
			const camera = message.camera ?? null;
			if (camera !== null && message.tableUrl)
				await loadWebcamTable(message.tableUrl);
			const ok = withText(message.configJson, (configPtr) =>
				withText(message.modelDir, (modelDirPtr) =>
					withText(message.bodyModel, (bodyModelPtr) =>
						Module._mikanTrackCreate(configPtr, message.width, message.height, message.fovDegrees ?? 0,
							modelDirPtr, bodyModelPtr, camera?.vendorId ?? 0, camera?.productId ?? 0)))) !== 0;
			const lens = ok ? JSON.parse(Module.UTF8ToString(Module._mikanTrackLens())) : null;
			self.postMessage({ type: 'created', ok, lens });
		} else if (message.type === 'avatar') {
			self.postMessage({ type: 'avatar', ok: setAvatar(message) });
		} else if (message.type === 'frame') {
			pushFrame(message);
		} else if (message.type === 'idle') {
			pushIdle(message);
		} else if (message.type === 'audioPort') {
			message.port.onmessage = (portEvent) => {
				if (Module !== null && portEvent.data?.type === 'audio')
					pushAudio(portEvent.data);
			};
		} else if (message.type === 'audio') {
			pushAudio(message);
		} else if (message.type === 'audioLevels') {
			Module._mikanTrackSetAudioLevels(message.gainDb, message.gateDbfs);
		} else if (message.type === 'audioStop') {
			Module._mikanTrackStopAudio();
		} else if (message.type === 'neutral') {
			const ok = Module._mikanTrackCaptureNeutral() !== 0;
			const text = ok ? Module.UTF8ToString(Module._mikanTrackNeutral()) : '';
			self.postMessage({ type: 'neutral', ok, neutral: text ? JSON.parse(text) : null });
		}
	} catch (error) {
		self.postMessage({ type: 'error', message: String(error?.stack ?? error) });
	}
};
