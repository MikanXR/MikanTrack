// The microphone's audio worklet: mono samples at 16 kHz, sent in blocks down
// the port it is handed, which reaches the tracker worker.
//
// The page opens its AudioContext at 16 kHz, so the browser resamples the
// microphone and the samples pass through. A browser that opens the context
// at another rate gets a linear resample here.
const TARGET_RATE = 16000;
// 50 ms: half a hop of the mouth chain
const BLOCK_SAMPLES = 800;

class MikanTrackMicrophone extends AudioWorkletProcessor {
	constructor() {
		super();
		this.out = null;
		this.block = new Float32Array(BLOCK_SAMPLES);
		this.filled = 0;
		// The position of the next output sample in input samples, and the
		// last input sample of the block before
		this.step = sampleRate / TARGET_RATE;
		this.position = 0;
		this.previous = 0;
		this.port.onmessage = (event) => {
			if (event.data?.port)
				this.out = event.data.port;
		};
	}

	emit(sample) {
		this.block[this.filled++] = sample;
		if (this.filled === BLOCK_SAMPLES) {
			this.out?.postMessage({ type: 'audio', samples: this.block.slice() });
			this.filled = 0;
		}
	}

	process(inputs) {
		const input = inputs[0]?.[0];
		if (input === undefined)
			return true;
		if (this.step === 1) {
			for (let index = 0; index < input.length; ++index)
				this.emit(input[index]);
			return true;
		}
		// position counts from this block's first sample, with -1 the
		// previous block's last
		while (this.position < input.length) {
			const whole = Math.floor(this.position);
			const before = whole === 0 ? this.previous : input[whole - 1];
			const fraction = this.position - whole;
			this.emit(before + (input[whole] - before) * fraction);
			this.position += this.step;
		}
		this.position -= input.length;
		this.previous = input[input.length - 1];
		return true;
	}
}

registerProcessor('mikantrack-microphone', MikanTrackMicrophone);
