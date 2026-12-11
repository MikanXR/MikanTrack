#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// What a model tells its session about a GPU provider that compiles the graph for its
// device before it runs, which of the desktop providers is CoreML alone. DirectML and CUDA
// run a graph as it is and read none of this.
struct OnnxCompiledProviderConfig
{
	// Whether "gpu" attaches such a provider. It can end the process on a graph it cannot
	// build, with nothing thrown to fall back from, so a model says yes only once its
	// graph is known to build and to come out ahead of the CPU.
	bool bAllowed= false;

	// The folder the compiled graph is kept in between sessions. Empty compiles it for
	// every session.
	std::string cacheDirectory;
};

// One output of a run: the tensor's floats and its shape. The floats belong
// to the session and stay valid until its next run, or until it is destroyed.
struct OnnxOutput
{
	const float* data= nullptr;
	std::vector<int64_t> shape;
};

// A loaded model with cached input/output metadata, run with one float input.
// The runtime behind it is the build's: ONNX Runtime with GPU-first execution
// provider selection on the desktop (MikanCommon's OnnxProviders, DirectML on
// Windows, CUDA on Linux and CoreML on macOS), and the page's inference worker
// in a browser.
// No runtime type appears here, so the model classes compile against either.
//
// THREAD AFFINITY: All OnnxSession instances are expected to be created, run,
// and destroyed on the single inference (vision) thread. No session is used
// concurrently anywhere in this app.
class OnnxSession
{
public:
	OnnxSession();
	~OnnxSession();

	// Non-copyable
	OnnxSession(const OnnxSession&)= delete;
	OnnxSession& operator=(const OnnxSession&)= delete;

	// Loads the model at modelPath.
	// preferredEp: "gpu" tries the platform's GPU EP first. On Windows that is
	// DirectML (on the highest-performance GPU, never the adapter index) with
	// the session options DML requires (mem pattern disabled, sequential
	// execution). On Linux it is CUDA, which needs an NVIDIA driver for CUDA 12
	// and the GPU package of ONNX Runtime with the NVIDIA libraries. On ANY
	// failure it logs why and falls back to a plain CPU session. Anything else
	// ("cpu", empty) goes straight to CPU.
	// On macOS it is CoreML, and only for a model whose compiledProvider allows it.
	// Returns false if the model can't be loaded at all.
	bool create(const std::string& modelPath, const std::string& preferredEp,
				const OnnxCompiledProviderConfig& compiledProvider= OnnxCompiledProviderConfig());

	bool isValid() const;

	// "DirectML", "CUDA", "CoreML" or "CPU" (or "none" before create succeeds)
	const char* activeEp() const { return m_activeEp.c_str(); }

	// Whether an activeEp() name is a GPU provider's
	static bool isGpuProvider(const char* activeEp);

	size_t getInputCount() const { return m_inputNames.size(); }
	size_t getOutputCount() const { return m_outputNames.size(); }
	const std::string& getInputName(size_t index) const { return m_inputNames[index]; }
	const std::string& getOutputName(size_t index) const { return m_outputNames[index]; }
	const std::vector<int64_t>& getInputShape(size_t index= 0) const { return m_inputShapes[index]; }
	const std::vector<int64_t>& getOutputShape(size_t index) const { return m_outputShapes[index]; }

	// Index of the first output whose last dimension equals lastDim, or -1.
	// Used to map detector outputs (scores vs box+keypoint regressors) by
	// shape rather than by graph order, since the opencv_zoo conversions
	// don't order them consistently across models.
	int findOutputByLastDim(int64_t lastDim) const;

	// Runs the session over all outputs, in model output order, with the one
	// float input the caller prepared: inputElementCount floats in the shape
	// given. The caller's buffer is read in place and must outlive the call.
	const std::vector<OnnxOutput>& run(
		const float* inputData, size_t inputElementCount,
		const int64_t* inputShape, size_t inputRank);

private:
	// The runtime's session and the tensors of its last run
	struct Runtime;

	void logModelInfo(const std::string& modelPath) const;

	std::unique_ptr<Runtime> m_runtime;
	std::vector<OnnxOutput> m_outputs;
	std::string m_activeEp= "none";
	// The path create() was given, carried as the text of each run's profiler zone
	std::string m_modelPath;

	std::vector<std::string> m_inputNames;
	std::vector<std::string> m_outputNames;
	std::vector<std::vector<int64_t>> m_inputShapes;
	std::vector<std::vector<int64_t>> m_outputShapes;
};
