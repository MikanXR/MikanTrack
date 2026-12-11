#include "OnnxSession.h"

#include <cstring>

#include <emscripten.h>

#include "nlohmann/json.hpp"

#include "Logger.h"

// The session in a browser. The models run in the page's inference worker,
// under onnxruntime-web, and this module's memory is shared with it. A call
// writes a request block into that memory, posts the block's address to the
// worker, and sleeps on the block's state word until the worker has answered
// in place. The worker reads the input floats from this module's memory and
// writes the output floats into the buffers the block names.
//
// The module runs in a worker of its own, where sleeping is allowed. Every
// session is used from that one thread, so one block serves them all.
namespace
{
constexpr const char* k_logLabel= "OnnxSession";

constexpr int k_maxRank= 8;
constexpr int k_maxOutputs= 8;
constexpr int k_replyCapacity= 8192;

enum eRequestState : int32_t
{
	k_stateIdle= 0,
	// Posted to the worker and not answered yet
	k_statePosted= 1,
	k_stateDone= 2,
	// The reply text holds the reason
	k_stateFailed= 3,
	// A run whose outputs did not fit the buffers given. The outputs' counts
	// are filled in and the worker holds the tensors for a fetch.
	k_stateNeedRoom= 4,
};

enum eRequestOp : int32_t
{
	k_opCreate= 1,
	k_opRun= 2,
	// Copies the outputs of the session's last run into the buffers given
	k_opFetch= 3,
	k_opRelease= 4,
};

// The block the worker reads and answers. Every field is four bytes, and
// the worker reads it as an array of 32-bit words in this order.
struct RequestOutput
{
	uint32_t dataPtr;
	int32_t capacity;
	int32_t count;
	int32_t rank;
	int32_t shape[k_maxRank];
};

struct RequestBlock
{
	int32_t state;
	int32_t op;
	int32_t sessionId;
	// Create: the model's path under the model folder, and "gpu" or "cpu"
	uint32_t pathPtr;
	int32_t pathLength;
	int32_t bPreferGpu;
	// Create: the session's metadata as JSON. A failure: the reason.
	uint32_t replyPtr;
	int32_t replyCapacity;
	int32_t replyLength;
	// Run: the one float input
	uint32_t inputPtr;
	int32_t inputCount;
	int32_t inputRank;
	int32_t inputShape[k_maxRank];
	int32_t outputCount;
	RequestOutput outputs[k_maxOutputs];
};

RequestBlock s_block;
char s_reply[k_replyCapacity];
int s_nextSessionId= 1;
} // namespace

// Posts the block's address to the inference worker and sleeps until the
// block's state leaves "posted"
EM_JS(void, mikanOnnxPost, (int blockPtr), {
	Module["mikanInferencePort"].postMessage(blockPtr);
	Atomics.wait(new Int32Array(wasmMemory.buffer), blockPtr >> 2, 1);
});

namespace
{
int32_t postRequest()
{
	s_block.state= k_statePosted;
	s_block.replyPtr= (uint32_t)(uintptr_t)s_reply;
	s_block.replyCapacity= k_replyCapacity;
	s_block.replyLength= 0;
	mikanOnnxPost((int)(uintptr_t)&s_block);
	// The worker wrote the block from another thread
	return __atomic_load_n(&s_block.state, __ATOMIC_SEQ_CST);
}

std::string replyText()
{
	return std::string(s_reply, (size_t)std::max(0, std::min(s_block.replyLength, k_replyCapacity)));
}
} // namespace

// The session's id in the worker and the buffers its outputs are written to
struct OnnxSession::Runtime
{
	int sessionId= 0;
	std::vector<std::vector<float>> outputBuffers;
};

OnnxSession::OnnxSession()= default;

OnnxSession::~OnnxSession()
{
	if (m_runtime != nullptr && m_runtime->sessionId != 0)
	{
		s_block.op= k_opRelease;
		s_block.sessionId= m_runtime->sessionId;
		postRequest();
	}
}

bool OnnxSession::isValid() const
{
	return m_runtime != nullptr && m_runtime->sessionId != 0;
}

bool OnnxSession::isGpuProvider(const char* activeEp)
{
	return activeEp != nullptr && std::strcmp(activeEp, "WebGPU") == 0;
}

bool OnnxSession::create(const std::string& modelPath, const std::string& preferredEp,
						 const OnnxCompiledProviderConfig&)
{
	m_runtime= nullptr;
	m_outputs.clear();
	m_activeEp= "none";
	m_modelPath= modelPath;
	m_inputNames.clear();
	m_outputNames.clear();
	m_inputShapes.clear();
	m_outputShapes.clear();

	const int sessionId= s_nextSessionId++;
	s_block.op= k_opCreate;
	s_block.sessionId= sessionId;
	s_block.pathPtr= (uint32_t)(uintptr_t)modelPath.data();
	s_block.pathLength= (int32_t)modelPath.size();
	s_block.bPreferGpu= preferredEp == "gpu" ? 1 : 0;
	if (postRequest() != k_stateDone)
	{
		MIKAN_LOG_ERROR(k_logLabel) << "Failed to load model " << modelPath << " : " << replyText();
		return false;
	}

	// {"ep": "...", "inputs": [{"name": "...", "shape": [..]}], "outputs": [..]}
	// A dimension the model leaves open arrives as -1
	const nlohmann::json metadata= nlohmann::json::parse(replyText(), nullptr, false);
	if (!metadata.is_object() || !metadata.contains("inputs") || !metadata.contains("outputs"))
	{
		MIKAN_LOG_ERROR(k_logLabel) << "Unreadable metadata for " << modelPath;
		return false;
	}
	for (const nlohmann::json& input : metadata["inputs"])
	{
		m_inputNames.push_back(input.value("name", std::string()));
		m_inputShapes.push_back(input.value("shape", std::vector<int64_t>()));
	}
	for (const nlohmann::json& output : metadata["outputs"])
	{
		m_outputNames.push_back(output.value("name", std::string()));
		m_outputShapes.push_back(output.value("shape", std::vector<int64_t>()));
	}
	if (m_outputNames.size() > (size_t)k_maxOutputs)
	{
		MIKAN_LOG_ERROR(k_logLabel) << modelPath << " has more outputs than a request carries";
		return false;
	}
	m_activeEp= metadata.value("ep", std::string("WASM"));

	m_runtime= std::make_unique<Runtime>();
	m_runtime->sessionId= sessionId;
	// Room for each output whose shape the model fixes, so the first run
	// needs no second trip
	m_runtime->outputBuffers.resize(m_outputNames.size());
	for (size_t outputIndex= 0; outputIndex < m_outputShapes.size(); ++outputIndex)
	{
		int64_t elementCount= 1;
		for (int64_t dimension : m_outputShapes[outputIndex])
			elementCount*= dimension;
		if (elementCount > 0)
			m_runtime->outputBuffers[outputIndex].resize((size_t)elementCount);
	}

	logModelInfo(modelPath);
	return true;
}

void OnnxSession::logModelInfo(const std::string& modelPath) const
{
	MIKAN_LOG_INFO(k_logLabel) << "Loaded " << modelPath << " (EP: " << m_activeEp << ", " << m_inputNames.size()
							   << " inputs, " << m_outputNames.size() << " outputs)";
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

const std::vector<OnnxOutput>& OnnxSession::run(const float* inputData, size_t inputElementCount,
												 const int64_t* inputShape, size_t inputRank)
{
	std::vector<std::vector<float>>& buffers= m_runtime->outputBuffers;
	const auto nameBuffers= [&buffers]() {
		s_block.outputCount= (int32_t)buffers.size();
		for (size_t outputIndex= 0; outputIndex < buffers.size(); ++outputIndex)
		{
			s_block.outputs[outputIndex].dataPtr= (uint32_t)(uintptr_t)buffers[outputIndex].data();
			s_block.outputs[outputIndex].capacity= (int32_t)buffers[outputIndex].size();
		}
	};

	s_block.op= k_opRun;
	s_block.sessionId= m_runtime->sessionId;
	s_block.inputPtr= (uint32_t)(uintptr_t)inputData;
	s_block.inputCount= (int32_t)inputElementCount;
	s_block.inputRank= (int32_t)std::min(inputRank, (size_t)k_maxRank);
	for (int dimension= 0; dimension < s_block.inputRank; ++dimension)
		s_block.inputShape[dimension]= (int32_t)inputShape[dimension];
	nameBuffers();

	int32_t state= postRequest();
	if (state == k_stateNeedRoom)
	{
		for (size_t outputIndex= 0; outputIndex < buffers.size(); ++outputIndex)
			buffers[outputIndex].resize((size_t)std::max(s_block.outputs[outputIndex].count, 0));
		s_block.op= k_opFetch;
		nameBuffers();
		state= postRequest();
	}

	// A failed run leaves each buffer as the last run wrote it and gives its
	// output no shape
	m_outputs.resize(buffers.size());
	for (size_t outputIndex= 0; outputIndex < buffers.size(); ++outputIndex)
	{
		const RequestOutput& written= s_block.outputs[outputIndex];
		OnnxOutput& output= m_outputs[outputIndex];
		output.data= buffers[outputIndex].data();
		output.shape.clear();
		if (state == k_stateDone)
		{
			for (int dimension= 0; dimension < written.rank && dimension < k_maxRank; ++dimension)
				output.shape.push_back(written.shape[dimension]);
		}
	}
	if (state != k_stateDone)
		MIKAN_LOG_ERROR(k_logLabel) << "Run failed for " << m_modelPath << " : " << replyText();
	return m_outputs;
}
