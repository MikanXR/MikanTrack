// The page's side of the browser tracker: starts the tracker worker and the
// inference worker, and turns frames into VMC datagrams.
//
//   const tracker = await createMikanTrack({ width: 640, height: 480, onDatagrams });
//   await tracker.setAvatar(vrmArrayBuffer);
//   tracker.start(videoElement);
//   await tracker.startMicrophone();
//
// The page must be cross-origin isolated: the tracker module's memory is
// shared with the inference worker.
//
// Options:
//   width, height   the frame size the lens is made for
//   fovDegrees      the lens's diagonal field of view. Zero keeps the project's own lens,
//                   or the default field of view when it has none.
//   camera          { vendorId, productId }, the camera's USB ids as numbers. A camera the
//                   shipped webcam table lists at the frame size takes the table's lens
//                   over fovDegrees and the project's. usbIdsFromLabel reads the ids a
//                   browser puts in a camera's label.
//   configJson      a MikanTrack project's JSON, or nothing for the defaults. A neutral
//                   captureNeutral returned goes back in as its frontCamera's fields.
//   baseUrl         where this file's siblings are (the workers and the module)
//   ortUrl          onnxruntime-web's module, beside its .wasm files
//   modelBase       the URL modelDir is resolved against
//   modelDir        the model folder under modelBase
//   bodyModel       the whole-body model's file name
//   webgpuModels    the model files that run on WebGPU where the browser has it
//   onDatagrams(packets, info)  one call per frame: packets is an array of Uint8Array,
//                   each a complete OSC bundle. info: { id, solved, landmarks, trackMs,
//                   readMs }: the tracker's time on the frame, and before it the time
//                   to read the frame's pixels.
//   wantLandmarks   fills info.landmarks with "x y v" per body landmark

const DEFAULT_BODY_MODEL = 'rtmw_m_256_web_fp16.onnx';
// How often a tracker with no video steps, in milliseconds
const IDLE_STEP_MS = 33;

// The USB ids in a camera's label as some browsers write it,
// "HD Pro Webcam C920 (046d:082d)", or null for a label with none
export function usbIdsFromLabel(label) {
	const match = /\(([0-9a-f]{4}):([0-9a-f]{4})\)\s*$/i.exec(label ?? '');
	return match ? { vendorId: parseInt(match[1], 16), productId: parseInt(match[2], 16) } : null;
}

export async function createMikanTrack(options = {}) {
	if (!globalThis.crossOriginIsolated)
		throw new Error('MikanTrack needs a cross-origin isolated page (COOP and COEP headers)');

	const baseUrl = options.baseUrl ?? new URL('./', import.meta.url).href;
	const bodyModel = options.bodyModel ?? DEFAULT_BODY_MODEL;
	const inference = new Worker(new URL('inference-worker.mjs', baseUrl), { type: 'module' });
	const tracker = new Worker(new URL('tracker-worker.mjs', baseUrl), { type: 'module' });
	const channel = new MessageChannel();

	// One reply at a time per kind: the tracker worker answers in order
	const waiting = new Map();
	const expect = (worker, type) => new Promise((resolve, reject) => {
		waiting.set(type, { resolve, reject, worker });
	});
	let onFrameDone = null;
	const totals = { frames: 0, trackMs: 0, readMs: 0 };
	const onMessage = (event) => {
		const message = event.data;
		if (message.type === 'error') {
			for (const entry of waiting.values())
				entry.reject(new Error(message.message));
			waiting.clear();
			console.error('MikanTrack:', message.message);
			return;
		}
		if (message.type === 'datagrams') {
			totals.frames++;
			totals.trackMs += message.trackMs;
			totals.readMs += message.readMs;
			options.onDatagrams?.(message.packets, message);
			onFrameDone?.(message);
			return;
		}
		const entry = waiting.get(message.type);
		if (entry !== undefined) {
			waiting.delete(message.type);
			entry.resolve(message);
		}
	};
	inference.onmessage = onMessage;
	tracker.onmessage = onMessage;

	const inferenceReady = expect(inference, 'ready');
	inference.postMessage({
		type: 'init',
		port: channel.port1,
		ortUrl: options.ortUrl ?? new URL('ort/ort.webgpu.min.mjs', baseUrl).href,
		modelBase: options.modelBase ?? baseUrl,
		webgpuModels: options.webgpuModels ?? [bodyModel],
	}, [channel.port1]);
	const { webgpu } = await inferenceReady;

	const trackerReady = expect(tracker, 'ready');
	tracker.postMessage({
		type: 'init',
		port: channel.port2,
		moduleUrl: new URL('mikantrack_web.mjs', baseUrl).href,
	}, [channel.port2]);
	await trackerReady;

	const created = expect(tracker, 'created');
	tracker.postMessage({
		type: 'create',
		configJson: options.configJson ?? '',
		width: options.width ?? 640,
		height: options.height ?? 480,
		fovDegrees: options.fovDegrees ?? 0,
		modelDir: options.modelDir ?? 'models',
		bodyModel,
		camera: options.camera ?? null,
		tableUrl: new URL('webcam_table.json', baseUrl).href,
	});
	const { ok: createdOk, lens } = await created;
	if (!createdOk) {
		inference.terminate();
		tracker.terminate();
		throw new Error('MikanTrack did not start: see the console for the model that failed');
	}

	let nextFrameId = 0;
	let nextAudioId = 0;
	let audioContext = null;
	let audioStream = null;
	let busy = false;
	let running = false;
	// Counts the starts, so a video's frames stop when another start follows
	let startCount = 0;
	let idleTimer = 0;

	// Sends one frame and resolves with its datagram message. image is a
	// VideoFrame or an ImageBitmap (transferred), or { rgba, width, height }.
	const pushFrame = (image, timestampMs) => new Promise((resolve) => {
		busy = true;
		onFrameDone = (message) => {
			busy = false;
			onFrameDone = null;
			resolve(message);
		};
		const message = { type: 'frame', id: nextFrameId++, timestampMs, wantLandmarks: !!options.wantLandmarks };
		if (image.rgba !== undefined)
			tracker.postMessage({ ...message, rgba: image.rgba, width: image.width, height: image.height });
		else
			tracker.postMessage({ ...message, image }, [image]);
	});

	// One step with no camera frame, resolved as a frame is
	const pushIdle = (timestampMs) => new Promise((resolve) => {
		busy = true;
		onFrameDone = (message) => {
			busy = false;
			onFrameDone = null;
			resolve(message);
		};
		tracker.postMessage({ type: 'idle', id: nextFrameId++, timestampMs, wantLandmarks: false });
	});

	return {
		webgpu,

		// The lens the tracker runs on: { source, diagonalFovDegrees }, source
		// one of 'table', 'nominal' and 'project', and for a table lens the
		// camera's name and whether its values were scaled from another size
		lens,

		// The avatar from a VRM file's bytes, with its rig settings as JSON.
		// The buffer is transferred. null clears the avatar.
		async setAvatar(bytes, rigJson = '') {
			const reply = expect(tracker, 'avatar');
			tracker.postMessage({ type: 'avatar', bytes, rigJson }, bytes ? [bytes] : []);
			return (await reply).ok;
		},

		// Takes the last frames as the neutral pose. Resolves with the
		// neutral, an object to keep and hand back as fields of a project's
		// frontCamera at the next createMikanTrack, or with null when no
		// torso had been solved to take it from.
		async captureNeutral() {
			const reply = expect(tracker, 'neutral');
			tracker.postMessage({ type: 'neutral' });
			const answer = await reply;
			return answer.ok ? answer.neutral ?? {} : null;
		},

		pushFrame,
		pushIdle,

		// What the frames have cost since the tracker was made, as running
		// totals a caller differences over its own window: { frames, trackMs,
		// readMs, models }, and per model its file, its provider ('WebGPU' or
		// 'WASM'), its runs and runMs, the time the tracker waited on them
		async timings() {
			const reply = expect(inference, 'timings');
			inference.postMessage({ type: 'timings' });
			const { models } = await reply;
			return { ...totals, models };
		},

		// Tracks a playing video element. The tracker takes the newest frame
		// the video has shown: at once when it is free, and the moment it
		// finishes a frame when another was shown meanwhile, so it never waits
		// for the camera's next frame with one in hand. A frame shown while a
		// newer one waits is skipped.
		start(video) {
			clearInterval(idleTimer);
			idleTimer = 0;
			running = true;
			const mine = ++startCount;
			let shownAt = 0;
			let taken = true;
			const take = async () => {
				while (running && mine === startCount && !busy && !taken && video.readyState >= 2) {
					taken = true;
					const timestampMs = shownAt;
					const image = globalThis.VideoFrame !== undefined
						? new VideoFrame(video, { timestamp: Math.round(timestampMs * 1000) })
						: await createImageBitmap(video);
					await pushFrame(image, timestampMs);
				}
			};
			const onVideoFrame = (now) => {
				if (!running || mine !== startCount)
					return;
				shownAt = now;
				taken = false;
				take();
				video.requestVideoFrameCallback(onVideoFrame);
			};
			video.requestVideoFrameCallback(onVideoFrame);
		},

		// Steps with no video, for a performer whose camera is off: the
		// microphone's mouth and the face stream, and the body holds no pose
		startWithoutVideo() {
			running = false;
			++startCount;
			clearInterval(idleTimer);
			idleTimer = setInterval(() => {
				if (!busy)
					pushIdle(performance.now());
			}, IDLE_STEP_MS);
		},

		stop() {
			running = false;
			clearInterval(idleTimer);
			idleTimer = 0;
		},

		// Opens the microphone (or takes a MediaStream with an audio track)
		// and drives the mouth from it. The samples go from an audio worklet
		// straight to the tracker worker. No audio leaves the page.
		async startMicrophone(stream = null) {
			audioStream = stream ?? await navigator.mediaDevices.getUserMedia({
				audio: { channelCount: 1, echoCancellation: false, noiseSuppression: false, autoGainControl: false },
			});
			audioContext = new AudioContext({ sampleRate: 16000 });
			await audioContext.audioWorklet.addModule(new URL('audio-worklet.js', baseUrl));
			const node = new AudioWorkletNode(audioContext, 'mikantrack-microphone', {
				numberOfInputs: 1, numberOfOutputs: 0, channelCount: 1, channelCountMode: 'explicit',
			});
			const audioChannel = new MessageChannel();
			node.port.postMessage({ port: audioChannel.port1 }, [audioChannel.port1]);
			tracker.postMessage({ type: 'audioPort', port: audioChannel.port2 }, [audioChannel.port2]);
			audioContext.createMediaStreamSource(audioStream).connect(node);
			await audioContext.resume();
		},

		async stopMicrophone() {
			await audioContext?.close();
			audioContext = null;
			audioStream?.getTracks().forEach((track) => track.stop());
			audioStream = null;
			tracker.postMessage({ type: 'audioStop' });
		},

		setAudioLevels(gainDb, gateDbfs) {
			tracker.postMessage({ type: 'audioLevels', gainDb, gateDbfs });
		},

		// Mono samples at 16 kHz, as a Float32Array, in place of a
		// microphone. Resolves with the mouth frames they made due: per frame
		// its stream index, then its viseme weights.
		async pushAudio(samples) {
			const reply = expect(tracker, 'mouthFrames');
			tracker.postMessage({ type: 'audio', samples, id: nextAudioId++ });
			return (await reply).frames;
		},

		dispose() {
			running = false;
			clearInterval(idleTimer);
			audioContext?.close();
			audioStream?.getTracks().forEach((track) => track.stop());
			inference.terminate();
			tracker.terminate();
		},
	};
}
