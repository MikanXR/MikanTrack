#include <chrono>
#include <thread>
#include "TestCommon.h"

#include "OnnxSession.h"

// Loads one model on the CPU provider and then on the GPU provider, runs each on the same
// input, and reports how long each takes to load and to run and how far their outputs are
// apart. It is how a model is found to build on CoreML, which can end the process on a
// graph it cannot build, so each model is probed in a process of its own: a log that ends
// after the CPU lines is that model's answer.
//
// The input is noise, the same for both sessions. It times a model and catches a provider
// that computes something else, and says nothing about accuracy on a picture.

namespace
{
constexpr int k_warmupRuns= 3;

// One run's outputs, copied out of the session
using ProbeOutputs= std::vector<std::vector<float>>;

struct ProbeTiming
{
	double loadMs= 0.0;
	double firstRunMs= 0.0;
	double medianRunMs= 0.0;
	double minRunMs= 0.0;
};

double elapsedMs(std::chrono::steady_clock::time_point start)
{
	return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

size_t elementCount(const std::vector<int64_t>& shape)
{
	size_t count= 1;
	for (int64_t dimension : shape)
		count*= (size_t)dimension;
	return count;
}

// Loads the model and runs it, with the outputs of the last run copied out; false when the
// model does not load
bool probeSession(const std::string& modelPath, const std::string& preferredEp,
				  const OnnxCompiledProviderConfig& compiledProvider, const std::vector<float>& input,
				  std::vector<int64_t> inputShape, int runCount, int pauseMs, ProbeTiming& outTiming,
				  ProbeOutputs& outOutputs, std::string& outActiveEp)
{
	OnnxSession session;
	const std::chrono::steady_clock::time_point loadStart= std::chrono::steady_clock::now();
	if (!session.create(modelPath, preferredEp, compiledProvider))
		return false;
	outTiming.loadMs= elapsedMs(loadStart);
	outActiveEp= session.activeEp();

	std::vector<double> runMs;
	for (int runIndex= 0; runIndex < k_warmupRuns + runCount; ++runIndex)
	{
		// The live loop runs a model once a frame and waits for the next frame, which a
		// run straight after the last one does not show
		if (pauseMs > 0)
			std::this_thread::sleep_for(std::chrono::milliseconds(pauseMs));

		const std::chrono::steady_clock::time_point runStart= std::chrono::steady_clock::now();
		const std::vector<OnnxOutput>& outputs=
			session.run(input.data(), input.size(), inputShape.data(), inputShape.size());
		const double milliseconds= elapsedMs(runStart);

		if (runIndex == 0)
			outTiming.firstRunMs= milliseconds;
		if (runIndex >= k_warmupRuns)
			runMs.push_back(milliseconds);

		if (runIndex == k_warmupRuns + runCount - 1)
		{
			outOutputs.clear();
			for (const OnnxOutput& output : outputs)
				outOutputs.emplace_back(output.data, output.data + elementCount(output.shape));
		}
	}

	std::sort(runMs.begin(), runMs.end());
	outTiming.minRunMs= runMs.front();
	outTiming.medianRunMs= runMs[runMs.size() / 2];
	return true;
}

void logTiming(const std::string& activeEp, const ProbeTiming& timing)
{
	MIKAN_LOG_INFO("onnx-probe") << activeEp << ": load " << timing.loadMs << " ms, first run " << timing.firstRunMs
								 << " ms, median run " << timing.medianRunMs << " ms, fastest run "
								 << timing.minRunMs << " ms";
}
} // namespace

static int runOnnxProbeTool(const TestArgs& args)
{
	if (args.empty())
	{
		MIKAN_LOG_ERROR("onnx-probe")
			<< "usage: --onnx-probe <model.onnx> [runs=<count>] [pause=<ms>] [cache=<folder>]";
		return 1;
	}

	const std::string modelPath= args[0];
	int runCount= 50;
	int pauseMs= 0;
	OnnxCompiledProviderConfig compiledProvider;
	compiledProvider.bAllowed= true;
	for (size_t argIndex= 1; argIndex < args.size(); ++argIndex)
	{
		const std::string& arg= args[argIndex];
		if (arg.rfind("runs=", 0) == 0)
			runCount= std::max(1, atoi(arg.c_str() + 5));
		else if (arg.rfind("pause=", 0) == 0)
			pauseMs= std::max(0, atoi(arg.c_str() + 6));
		else if (arg.rfind("cache=", 0) == 0)
			compiledProvider.cacheDirectory= arg.substr(6);
		else
		{
			MIKAN_LOG_ERROR("onnx-probe") << "Unknown argument " << arg;
			return 1;
		}
	}

	// The input's shape is the model's, with one of each dimension it leaves open
	std::vector<int64_t> inputShape;
	{
		OnnxSession shapeSession;
		if (!shapeSession.create(modelPath, "cpu"))
			return 1;
		inputShape= shapeSession.getInputShape();
	}
	for (int64_t& dimension : inputShape)
	{
		if (dimension < 1)
			dimension= 1;
	}

	// The same noise on every run of the tool
	std::vector<float> input(elementCount(inputShape));
	uint32_t noiseState= 0x9E3779B9u;
	for (float& value : input)
	{
		noiseState= noiseState * 1664525u + 1013904223u;
		value= (float)(noiseState >> 8) / 16777216.f;
	}

	ProbeTiming cpuTiming;
	ProbeOutputs cpuOutputs;
	std::string cpuEp;
	if (!probeSession(modelPath, "cpu", OnnxCompiledProviderConfig(), input, inputShape, runCount, pauseMs, cpuTiming,
					  cpuOutputs, cpuEp))
	{
		return 1;
	}
	logTiming(cpuEp, cpuTiming);

	ProbeTiming gpuTiming;
	ProbeOutputs gpuOutputs;
	std::string gpuEp;
	if (!probeSession(modelPath, "gpu", compiledProvider, input, inputShape, runCount, pauseMs, gpuTiming, gpuOutputs,
					  gpuEp))
	{
		return 1;
	}
	logTiming(gpuEp, gpuTiming);
	if (!OnnxSession::isGpuProvider(gpuEp.c_str()))
	{
		MIKAN_LOG_ERROR("onnx-probe") << "The GPU session fell back to " << gpuEp;
		return 1;
	}

	bool bSameShape= gpuOutputs.size() == cpuOutputs.size();
	for (size_t outputIndex= 0; bSameShape && outputIndex < cpuOutputs.size(); ++outputIndex)
	{
		const std::vector<float>& cpuValues= cpuOutputs[outputIndex];
		const std::vector<float>& gpuValues= gpuOutputs[outputIndex];
		if (cpuValues.size() != gpuValues.size())
		{
			bSameShape= false;
			break;
		}

		float largestValue= 0.f;
		float largestDifference= 0.f;
		for (size_t valueIndex= 0; valueIndex < cpuValues.size(); ++valueIndex)
		{
			largestValue= std::max(largestValue, fabsf(cpuValues[valueIndex]));
			largestDifference= std::max(largestDifference, fabsf(cpuValues[valueIndex] - gpuValues[valueIndex]));
		}
		MIKAN_LOG_INFO("onnx-probe") << "output " << outputIndex << ": " << cpuValues.size()
									 << " values, largest " << largestValue << ", largest difference "
									 << largestDifference;
	}
	if (!bSameShape)
	{
		MIKAN_LOG_ERROR("onnx-probe") << "The two sessions' outputs differ in count or size";
		return 1;
	}

	MIKAN_LOG_INFO("onnx-probe") << gpuEp << " runs in " << (gpuTiming.medianRunMs / cpuTiming.medianRunMs)
								 << " of the CPU's time";
	return 0;
}

MIKAN_REGISTER_TEST("--onnx-probe",
					"Load one model on the CPU and the GPU provider and report each one's load and run time and how far their outputs are apart (<model.onnx> [runs=<count>] [pause=<ms>] [cache=<folder>])",
					eTestCategory::Tool, runOnnxProbeTool)
