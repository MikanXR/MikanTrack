#include "OnnxSession.h"

#include <cstring>
#include <filesystem>
#include <sstream>

#include "onnxruntime_cxx_api.h"

#include "Logger.h"
#include "MikanProfiler.h"
#include "OnnxProviders.h"

// ONNX Runtime's session, the name pointers its Run takes, and the output
// tensors of the last run, which own the floats the OnnxOutput views point at
struct OnnxSession::Runtime
{
	std::unique_ptr<Ort::Session> session;
	std::vector<const char*> inputNamePtrs;
	std::vector<const char*> outputNamePtrs;
	std::vector<Ort::Value> outputValues;
};

static Ort::Env& getSharedEnv()
{
	// One process-wide environment shared by every session.
	// Constructed on first use (on the inference thread) and intentionally
	// leaked at process exit (function-local static).
	static Ort::Env s_env(ORT_LOGGING_LEVEL_WARNING, "MikanTrack");
	return s_env;
}

// CPU memory info for building input tensors over the caller's buffers
static const Ort::MemoryInfo& getCpuMemoryInfo()
{
	static Ort::MemoryInfo s_memoryInfo= Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
	return s_memoryInfo;
}

// Whether the platform's GPU provider compiles a graph for its device, and so is attached
// only for a model that allows it
#if defined(__APPLE__)
static constexpr bool k_bGpuProviderCompiles= true;
#else
static constexpr bool k_bGpuProviderCompiles= false;
#endif

OnnxSession::OnnxSession()= default;
OnnxSession::~OnnxSession()= default;

bool OnnxSession::isValid() const
{
	return m_runtime != nullptr && m_runtime->session != nullptr;
}

bool OnnxSession::isGpuProvider(const char* activeEp)
{
	return activeEp != nullptr && std::strcmp(activeEp, OnnxProviders::getGpuProviderName()) == 0;
}

// A session's worker threads spin by default while they wait for work. The tracker runs
// several models one after another each frame, so the waiting workers of every other session
// hold the cores the running one needs. On macOS, where the hand and person models run on
// the CPU, that kept the vision thread under the camera's frame rate. Workers that sleep
// make one model on its own slower to start and the frame as a whole faster.
static void applyThreadOptions(Ort::SessionOptions& sessionOptions)
{
#if defined(__APPLE__)
	sessionOptions.AddConfigEntry("session.intra_op.allow_spinning", "0");
#else
	(void)sessionOptions;
#endif
}

bool OnnxSession::create(const std::string& modelPath, const std::string& preferredEp,
						 const OnnxCompiledProviderConfig& compiledProvider)
{
	// ONNX Runtime takes the path in the platform's native character type
	// (ORTCHAR_T), which is the one std::filesystem::path stores
	const std::filesystem::path fsPath(modelPath);
	const std::basic_string<ORTCHAR_T> nativePath= fsPath.native();

	m_runtime= std::make_unique<Runtime>();
	m_outputs.clear();
	m_activeEp= "none";
	m_modelPath= modelPath;

	if (preferredEp == "gpu" && (!k_bGpuProviderCompiles || compiledProvider.bAllowed))
	{
		try
		{
			Ort::SessionOptions sessionOptions;
			sessionOptions.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
			applyThreadOptions(sessionOptions);
			// The environment exists before the provider is attached, which CoreML needs
			Ort::Env& env= getSharedEnv();

			OnnxProviders::GpuProviderConfig providerConfig;
			providerConfig.compiledModelCacheDirectory= compiledProvider.cacheDirectory;
			// Adds the session options the provider requires along with it
			OnnxProviders::appendGpuProvider(sessionOptions, providerConfig);

			m_runtime->session= std::make_unique<Ort::Session>(env, nativePath.c_str(), sessionOptions);
			m_activeEp= OnnxProviders::getGpuProviderName();
		}
		catch (const std::exception& e)
		{
			MIKAN_MT_LOG_WARNING("OnnxSession::create")
				<< OnnxProviders::getGpuProviderName() << " session failed for " << modelPath
				<< " (" << e.what() << ") - falling back to CPU";
			m_runtime->session= nullptr;
		}
	}

	if (m_runtime->session == nullptr)
	{
		try
		{
			Ort::SessionOptions sessionOptions;
			sessionOptions.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
			applyThreadOptions(sessionOptions);

			m_runtime->session= std::make_unique<Ort::Session>(getSharedEnv(), nativePath.c_str(), sessionOptions);
			m_activeEp= "CPU";
		}
		catch (const std::exception& e)
		{
			MIKAN_MT_LOG_ERROR("OnnxSession::create")
				<< "Failed to load model " << modelPath << " : " << e.what();
			m_runtime= nullptr;
			m_activeEp= "none";
			return false;
		}
	}

	try
	{
		m_inputNames.clear();
		m_outputNames.clear();
		m_inputShapes.clear();
		m_outputShapes.clear();

		Ort::Session& session= *m_runtime->session;
		Ort::AllocatorWithDefaultOptions allocator;

		const size_t inputCount= session.GetInputCount();
		for (size_t i= 0; i < inputCount; ++i)
		{
			Ort::AllocatedStringPtr name= session.GetInputNameAllocated(i, allocator);
			m_inputNames.push_back(name.get());
			m_inputShapes.push_back(session.GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
		}

		const size_t outputCount= session.GetOutputCount();
		for (size_t i= 0; i < outputCount; ++i)
		{
			Ort::AllocatedStringPtr name= session.GetOutputNameAllocated(i, allocator);
			m_outputNames.push_back(name.get());
			m_outputShapes.push_back(session.GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
		}

		// Pointer arrays must be built after the string vectors stop reallocating
		for (const std::string& name : m_inputNames)
			m_runtime->inputNamePtrs.push_back(name.c_str());
		for (const std::string& name : m_outputNames)
			m_runtime->outputNamePtrs.push_back(name.c_str());
	}
	catch (const std::exception& e)
	{
		MIKAN_MT_LOG_ERROR("OnnxSession::create")
			<< "Failed to query I/O metadata for " << modelPath << " : " << e.what();
		m_runtime= nullptr;
		m_activeEp= "none";
		return false;
	}

	logModelInfo(modelPath);
	return true;
}

static std::string shapeToString(const std::vector<int64_t>& shape)
{
	std::ostringstream ss;
	ss << "[";
	for (size_t i= 0; i < shape.size(); ++i)
	{
		if (i > 0)
			ss << "x";
		ss << shape[i];
	}
	ss << "]";
	return ss.str();
}

void OnnxSession::logModelInfo(const std::string& modelPath) const
{
	std::ostringstream ss;
	ss << "Loaded " << modelPath << " (EP: " << m_activeEp << ")";
	for (size_t i= 0; i < m_inputNames.size(); ++i)
		ss << " | in " << m_inputNames[i] << " " << shapeToString(m_inputShapes[i]);
	for (size_t i= 0; i < m_outputNames.size(); ++i)
		ss << " | out " << m_outputNames[i] << " " << shapeToString(m_outputShapes[i]);

	MIKAN_MT_LOG_INFO("OnnxSession") << ss.str();
}

int OnnxSession::findOutputByLastDim(int64_t lastDim) const
{
	for (size_t i= 0; i < m_outputShapes.size(); ++i)
	{
		const std::vector<int64_t>& shape= m_outputShapes[i];
		if (!shape.empty() && shape.back() == lastDim)
			return (int)i;
	}
	return -1;
}

const std::vector<OnnxOutput>& OnnxSession::run(
	const float* inputData, size_t inputElementCount,
	const int64_t* inputShape, size_t inputRank)
{
	MIKAN_PROFILE_SCOPE_TEXT("ONNX run", m_modelPath.c_str(), m_modelPath.size());

	// The tensor wraps the caller's buffer and is only read
	Ort::Value inputTensor= Ort::Value::CreateTensor<float>(
		getCpuMemoryInfo(),
		const_cast<float*>(inputData), inputElementCount,
		inputShape, inputRank);

	m_runtime->outputValues= m_runtime->session->Run(
		Ort::RunOptions{nullptr},
		m_runtime->inputNamePtrs.data(), &inputTensor, 1,
		m_runtime->outputNamePtrs.data(), m_runtime->outputNamePtrs.size());

	m_outputs.resize(m_runtime->outputValues.size());
	for (size_t i= 0; i < m_outputs.size(); ++i)
	{
		m_outputs[i].data= m_runtime->outputValues[i].GetTensorData<float>();
		m_outputs[i].shape= m_runtime->outputValues[i].GetTensorTypeAndShapeInfo().GetShape();
	}
	return m_outputs;
}
