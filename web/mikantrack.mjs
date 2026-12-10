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
//   configJson      a MikanTrack project's JSON, or nothing for the defaults
//   baseUrl         where this file's siblings are (the workers and the module)
//   ortUrl          onnxruntime-web's module, beside its .wasm files
//   modelBase       the URL modelDir is resolved against
//   modelDir        the model folder under modelBase
//   bodyModel       the whole-body model's file name
//   webgpuModels    the model files that run on WebGPU where the browser has it
//   onDatagrams(packets, info)  one call per frame: packets is an array of Uint8Array,
//                   each a complete OSC bundle. info: { id, solved, landmarks, trackMs }.
//   wantLandmarks   fills info.landmarks with "x y v" per body landmark

const DEFAULT_BODY_MODEL = 'rtmw_m_256_fp16.onnx';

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
		ortUrl: options.ortUrl ?? new URL('ort/ort.all.min.mjs', baseUrl).href,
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
	});
	if (!(await created).ok) {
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

	return {
		webgpu,

		// The avatar from a VRM file's bytes, with its rig settings as JSON.
		// The buffer is transferred. null clears the avatar.
		async setAvatar(bytes, rigJson = '') {
			const reply = expect(tracker, 'avatar');
			tracker.postMessage({ type: 'avatar', bytes, rigJson }, bytes ? [bytes] : []);
			return (await reply).ok;
		},

		async captureNeutral() {
			const reply = expect(tracker, 'neutral');
			tracker.postMessage({ type: 'neutral' });
			return (await reply).ok;
		},

		pushFrame,

		// Tracks a playing video element: each of its frames goes to the
		// tracker unless the last one is still in it
		start(video) {
			running = true;
			const onVideoFrame = async (now) => {
				if (!running)
					return;
				if (!busy && video.readyState >= 2) {
					const image = globalThis.VideoFrame !== undefined
						? new VideoFrame(video, { timestamp: Math.round(now * 1000) })
						: await createImageBitmap(video);
					pushFrame(image, now);
				}
				video.requestVideoFrameCallback(onVideoFrame);
			};
			video.requestVideoFrameCallback(onVideoFrame);
		},

		stop() {
			running = false;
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
			audioContext?.close();
			audioStream?.getTracks().forEach((track) => track.stop());
			inference.terminate();
			tracker.terminate();
		},
	};
}
