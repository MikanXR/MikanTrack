#include "OnnxSession.h"

#include <cstring>
#include <filesystem>
#include <sstream>

#include "Logger.h"
#include "MikanProfiler.h"
#include "OnnxProviders.h"

bool OnnxSession::isGpuProvider(const char* activeEp)
{
	return activeEp != nullptr && std::strcmp(activeEp, OnnxProviders::getGpuProviderName()) == 0;
}

Ort::Env& OnnxSession::getSharedEnv()
{
	// One process-wide environment shared by every session.
	// Constructed on first use (on the inference thread) and intentionally
	// leaked at process exit (function-local static).
	static Ort::Env s_env(ORT_LOGGING_LEVEL_WARNING, "MikanTrack");
	return s_env;
}

const Ort::MemoryInfo& OnnxSession::getCpuMemoryInfo()
{
	static Ort::MemoryInfo s_memoryInfo= Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
	return s_memoryInfo;
}

bool OnnxSession::create(const std::string& modelPath, const std::string& preferredEp)
{
	// ONNX Runtime takes the path in the platform's native character type
	// (ORTCHAR_T), which is the one std::filesystem::path stores
	const std::filesystem::path fsPath(modelPath);
	const std::basic_string<ORTCHAR_T> nativePath= fsPath.native();

	m_session= nullptr;
	m_activeEp= "none";
	m_modelPath= modelPath;

	if (preferredEp == "gpu")
	{
		try
		{
			Ort::SessionOptions sessionOptions;
			sessionOptions.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
			// Adds the session options the provider requires along with it
			OnnxProviders::appendGpuProvider(sessionOptions);

			m_session= std::make_unique<Ort::Session>(getSharedEnv(), nativePath.c_str(), sessionOptions);
			m_activeEp= OnnxProviders::getGpuProviderName();
		}
		catch (const std::exception& e)
		{
			MIKAN_MT_LOG_WARNING("OnnxSession::create")
				<< OnnxProviders::getGpuProviderName() << " session failed for " << modelPath
				<< " (" << e.what() << ") - falling back to CPU";
			m_session= nullptr;
		}
	}

	if (m_session == nullptr)
	{
		try
		{
			Ort::SessionOptions sessionOptions;
			sessionOptions.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

			m_session= std::make_unique<Ort::Session>(getSharedEnv(), nativePath.c_str(), sessionOptions);
			m_activeEp= "CPU";
		}
		catch (const std::exception& e)
		{
			MIKAN_MT_LOG_ERROR("OnnxSession::create")
				<< "Failed to load model " << modelPath << " : " << e.what();
			m_session= nullptr;
			m_activeEp= "none";
			return false;
		}
	}

	try
	{
		cacheIoMetadata();
	}
	catch (const std::exception& e)
	{
		MIKAN_MT_LOG_ERROR("OnnxSession::create")
			<< "Failed to query I/O metadata for " << modelPath << " : " << e.what();
		m_session= nullptr;
		m_activeEp= "none";
		return false;
	}

	logModelInfo(modelPath);
	return true;
}

void OnnxSession::cacheIoMetadata()
{
	m_inputNames.clear();
	m_outputNames.clear();
	m_inputNamePtrs.clear();
	m_outputNamePtrs.clear();
	m_inputShapes.clear();
	m_outputShapes.clear();

	Ort::AllocatorWithDefaultOptions allocator;

	const size_t inputCount= m_session->GetInputCount();
	for (size_t i= 0; i < inputCount; ++i)
	{
		Ort::AllocatedStringPtr name= m_session->GetInputNameAllocated(i, allocator);
		m_inputNames.push_back(name.get());
		m_inputShapes.push_back(m_session->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
	}

	const size_t outputCount= m_session->GetOutputCount();
	for (size_t i= 0; i < outputCount; ++i)
	{
		Ort::AllocatedStringPtr name= m_session->GetOutputNameAllocated(i, allocator);
		m_outputNames.push_back(name.get());
		m_outputShapes.push_back(m_session->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape());
	}

	// Pointer arrays must be built after the string vectors stop reallocating
	for (const std::string& name : m_inputNames)
		m_inputNamePtrs.push_back(name.c_str());
	for (const std::string& name : m_outputNames)
		m_outputNamePtrs.push_back(name.c_str());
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

std::vector<Ort::Value> OnnxSession::run(const Ort::Value* inputs, size_t inputCount)
{
	MIKAN_PROFILE_SCOPE_TEXT("ONNX run", m_modelPath.c_str(), m_modelPath.size());
	return m_session->Run(
		Ort::RunOptions{nullptr},
		m_inputNamePtrs.data(), inputs, inputCount,
		m_outputNamePtrs.data(), m_outputNamePtrs.size());
}

std::vector<Ort::Value> OnnxSession::runOutputs(
	const Ort::Value* inputs, size_t inputCount,
	const int* outputIndices, size_t outputIndexCount)
{
	MIKAN_PROFILE_SCOPE_TEXT("ONNX run", m_modelPath.c_str(), m_modelPath.size());
	std::vector<const char*> requestedNames;
	requestedNames.reserve(outputIndexCount);
	for (size_t i= 0; i < outputIndexCount; ++i)
	{
		const int outputIndex= outputIndices[i];
		if (outputIndex < 0 || outputIndex >= (int)m_outputNamePtrs.size())
			return {}; // caller mapped an output that doesn't exist
		requestedNames.push_back(m_outputNamePtrs[outputIndex]);
	}

	return m_session->Run(
		Ort::RunOptions{nullptr},
		m_inputNamePtrs.data(), inputs, inputCount,
		requestedNames.data(), requestedNames.size());
}
