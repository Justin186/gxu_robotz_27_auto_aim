#include "trt_infer.hpp"

#include <NvInfer.h>
#include <NvOnnxParser.h>
#include <cuda_runtime_api.h>
#if NV_TENSORRT_MAJOR >= 10
#include <NvInferRuntime.h>
#endif

#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "tools/logger.hpp"

namespace auto_aim
{
namespace
{

class TRTLogger : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * msg) noexcept override
  {
    if (severity > Severity::kWARNING) return;
    if (tools::logger()) {
      tools::logger()->warn("[TRT] {}", msg);
    } else {
      std::cout << "[TRT] " << msg << std::endl;
    }
  }
};

bool has_dynamic_dim(const nvinfer1::Dims & dims)
{
  for (int i = 0; i < dims.nbDims; ++i) {
    if (dims.d[i] < 0) return true;
  }
  return false;
}

std::vector<int64_t> to_vector(const nvinfer1::Dims & dims)
{
  std::vector<int64_t> shape(static_cast<size_t>(dims.nbDims));
  for (int i = 0; i < dims.nbDims; ++i) shape[static_cast<size_t>(i)] = dims.d[i];
  return shape;
}

std::string to_string(const std::vector<int64_t> & dims)
{
  std::string text;
  for (size_t i = 0; i < dims.size(); ++i) {
    if (i) text += ", ";
    text += std::to_string(dims[i]);
  }
  return text;
}

size_t element_count(const std::vector<int64_t> & dims)
{
  size_t count = 1;
  for (const auto d : dims) {
    if (d < 0) throw std::runtime_error("[TRT] 输出维度里还有动态维，无法确定元素个数");
    count *= static_cast<size_t>(d);
  }
  return count;
}

size_t dtype_size(nvinfer1::DataType type)
{
  switch (type) {
    case nvinfer1::DataType::kFLOAT:
      return sizeof(float);
    case nvinfer1::DataType::kHALF:
      return sizeof(uint16_t);
    case nvinfer1::DataType::kINT32:
      return sizeof(int32_t);
#if NV_TENSORRT_MAJOR >= 8
    case nvinfer1::DataType::kBOOL:
      return sizeof(bool);
#endif
    default:
      throw std::runtime_error("[TRT] 不支持的张量数据类型");
  }
}

// Jetson（aarch64）上直接借用硬件半精度类型，x86 上没有 __fp16，用手写位运算。
// 注意：这两个函数只在 jetson 编译配置下被编译，但为了以后移植方便仍然保留
// 非 aarch64 的实现。
#ifndef __aarch64__
void convert_fp32_to_fp16(const float * src, uint16_t * dst, size_t count)
{
  for (size_t i = 0; i < count; ++i) {
    const float x = src[i];
    uint32_t bits;
    std::memcpy(&bits, &x, sizeof(float));
    const uint32_t sign = (bits >> 16) & 0x8000u;
    uint32_t mantissa = bits & 0x007fffffu;
    int32_t exp = static_cast<int32_t>((bits >> 23) & 0xffu) - 127 + 15;

    if (exp <= 0) {
      if (exp < -10) {
        dst[i] = static_cast<uint16_t>(sign);
      } else {
        mantissa = (mantissa | 0x00800000u) >> (1 - exp);
        dst[i] = static_cast<uint16_t>(sign | ((mantissa + 0x00001000u) >> 13));
      }
    } else if (exp >= 31) {
      dst[i] = static_cast<uint16_t>(sign | 0x7c00u);
    } else {
      dst[i] = static_cast<uint16_t>(
        sign | (static_cast<uint32_t>(exp) << 10) | ((mantissa + 0x00001000u) >> 13));
    }
  }
}

void convert_fp16_to_fp32(const uint16_t * src, float * dst, size_t count)
{
  for (size_t i = 0; i < count; ++i) {
    const uint32_t h = src[i];
    const uint32_t sign = (h & 0x8000u) << 16;
    uint32_t exp = (h >> 10) & 0x1fu;
    uint32_t mantissa = h & 0x03ffu;
    uint32_t bits;

    if (exp == 0) {
      if (mantissa == 0) {
        bits = sign;
      } else {
        exp = 1;
        while ((mantissa & 0x0400u) == 0) {
          mantissa <<= 1;
          --exp;
        }
        mantissa &= 0x03ffu;
        bits = sign | ((exp + 127 - 15) << 23) | (mantissa << 13);
      }
    } else if (exp == 31) {
      bits = sign | 0x7f800000u | (mantissa << 13);
    } else {
      bits = sign | ((exp + 127 - 15) << 23) | (mantissa << 13);
    }

    std::memcpy(&dst[i], &bits, sizeof(float));
  }
}
#else
void convert_fp32_to_fp16(const float * src, uint16_t * dst, size_t count)
{
  auto * out = reinterpret_cast<__fp16 *>(dst);
  for (size_t i = 0; i < count; ++i) out[i] = static_cast<__fp16>(src[i]);
}

void convert_fp16_to_fp32(const uint16_t * src, float * dst, size_t count)
{
  const auto * in = reinterpret_cast<const __fp16 *>(src);
  for (size_t i = 0; i < count; ++i) dst[i] = static_cast<float>(in[i]);
}
#endif

}  // namespace

struct TRTInfer::Impl
{
  explicit Impl(const std::string & model_path);
  ~Impl();

  void bind(int input_w, int input_h, int input_c);
  void run(
    size_t input_count, const void * input_host, bool input_is_fp16, void * output_host,
    bool output_is_fp16, size_t output_count);

  void load_engine(const std::string & engine_path);
  void build_from_onnx(const std::string & onnx_path);

  TRTLogger logger_;
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  cudaStream_t stream_{nullptr};

  void * device_input_{nullptr};
  void * device_output_{nullptr};
  void * host_input_{nullptr};
  void * host_output_{nullptr};
  // TRT < 10 的 enqueueV2 需要按 binding 下标组织的指针数组
  void * bindings_[2]{nullptr, nullptr};

  size_t input_bytes_{0};
  size_t output_bytes_{0};
  size_t output_count_{0};

  nvinfer1::DataType input_dtype_{nvinfer1::DataType::kFLOAT};
  nvinfer1::DataType output_dtype_{nvinfer1::DataType::kFLOAT};
  int input_index_{0};
  int output_index_{1};
  std::string input_name_;
  std::string output_name_;
  std::vector<int64_t> output_dims_;
  bool bound_{false};

  // 类型转换用的中转缓冲，避免每次推理都申请内存
  std::vector<uint16_t> input_fp16_buffer_;
  std::vector<float> input_fp32_buffer_;
  std::vector<uint16_t> output_fp16_buffer_;
};

TRTInfer::Impl::Impl(const std::string & model_path)
{
  const cudaError_t status = cudaStreamCreate(&stream_);
  if (status != cudaSuccess) {
    throw std::runtime_error("[TRT] cudaStreamCreate 失败");
  }

  // 构造途中抛异常时析构函数不会被调用，这里自己把 stream 收掉
  try {
    const auto ext = std::filesystem::path(model_path).extension().string();
    if (ext == ".engine" || ext == ".trt") {
      load_engine(model_path);
    } else if (ext == ".onnx") {
      build_from_onnx(model_path);
    } else {
      throw std::runtime_error(
        "[TRT] 不认识的模型格式 '" + ext + "'，TensorRT 只能吃 .trt / .engine / .onnx");
    }
    if (!engine_) throw std::runtime_error("[TRT] 引擎加载失败: " + model_path);
    context_ = std::unique_ptr<nvinfer1::IExecutionContext>(engine_->createExecutionContext());
    if (!context_) throw std::runtime_error("[TRT] createExecutionContext 失败");
  } catch (...) {
    if (stream_) {
      cudaStreamDestroy(stream_);
      stream_ = nullptr;
    }
    throw;
  }
}

TRTInfer::Impl::~Impl()
{
  if (device_input_) cudaFree(device_input_);
  if (device_output_) cudaFree(device_output_);
  if (host_input_) cudaFreeHost(host_input_);
  if (host_output_) cudaFreeHost(host_output_);
  if (stream_) cudaStreamDestroy(stream_);
}

void TRTInfer::Impl::load_engine(const std::string & engine_path)
{
  std::ifstream file(engine_path, std::ios::binary);
  if (!file.good()) throw std::runtime_error("[TRT] 引擎文件打不开: " + engine_path);

  file.seekg(0, std::ios::end);
  const size_t size = static_cast<size_t>(file.tellg());
  file.seekg(0, std::ios::beg);
  std::vector<char> stream(size);
  file.read(stream.data(), static_cast<std::streamsize>(size));
  file.close();

  runtime_ = std::unique_ptr<nvinfer1::IRuntime>(nvinfer1::createInferRuntime(logger_));
  if (!runtime_) throw std::runtime_error("[TRT] createInferRuntime 失败");
  engine_ = std::unique_ptr<nvinfer1::ICudaEngine>(
    runtime_->deserializeCudaEngine(stream.data(), size));
  if (!engine_) {
    throw std::runtime_error(
      "[TRT] 引擎反序列化失败（多半是引擎与本机 TensorRT 版本 / 架构不匹配，"
      "可用同名 .onnx 重新构建）: " +
      engine_path);
  }
}

void TRTInfer::Impl::build_from_onnx(const std::string & onnx_path)
{
  auto builder = std::unique_ptr<nvinfer1::IBuilder>(nvinfer1::createInferBuilder(logger_));
  if (!builder) throw std::runtime_error("[TRT] createInferBuilder 失败");
  auto network = std::unique_ptr<nvinfer1::INetworkDefinition>(builder->createNetworkV2(
    1U << static_cast<uint32_t>(nvinfer1::NetworkDefinitionCreationFlag::kEXPLICIT_BATCH)));
  auto parser = std::unique_ptr<nvonnxparser::IParser>(
    nvonnxparser::createParser(*network, logger_));
  if (!parser) throw std::runtime_error("[TRT] createParser 失败");

  if (!parser->parseFromFile(
        onnx_path.c_str(), static_cast<int>(nvinfer1::ILogger::Severity::kWARNING))) {
    throw std::runtime_error("[TRT] ONNX 解析失败: " + onnx_path);
  }

  auto config = std::unique_ptr<nvinfer1::IBuilderConfig>(builder->createBuilderConfig());
  config->setFlag(nvinfer1::BuilderFlag::kFP16);
#if NV_TENSORRT_MAJOR < 8
  config->setMaxWorkspaceSize(1ULL << 30);
  builder->setMaxBatchSize(1);
#else
  config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE, 1ULL << 30);
#endif

  tools::logger()->info("[TRT] 正在从 {} 构建引擎（首次较慢，请稍候）", onnx_path);
  auto serialized = std::unique_ptr<nvinfer1::IHostMemory>(
    builder->buildSerializedNetwork(*network, *config));
  if (!serialized) throw std::runtime_error("[TRT] 引擎构建失败: " + onnx_path);

  runtime_ = std::unique_ptr<nvinfer1::IRuntime>(nvinfer1::createInferRuntime(logger_));
  if (!runtime_) throw std::runtime_error("[TRT] createInferRuntime 失败");
  engine_ = std::unique_ptr<nvinfer1::ICudaEngine>(
    runtime_->deserializeCudaEngine(serialized->data(), serialized->size()));
}

void TRTInfer::Impl::bind(int input_w, int input_h, int input_c)
{
  if (bound_) return;
  if (!engine_ || !context_) throw std::runtime_error("[TRT] 引擎未就绪");

  const size_t input_count =
    static_cast<size_t>(input_w) * static_cast<size_t>(input_h) * static_cast<size_t>(input_c);

  std::vector<int64_t> in_dims;

#if NV_TENSORRT_MAJOR >= 10
  input_index_ = -1;
  output_index_ = -1;
  const int io_count = engine_->getNbIOTensors();
  for (int i = 0; i < io_count; ++i) {
    const char * name = engine_->getIOTensorName(i);
    if (!name) continue;
    if (engine_->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT) {
      input_index_ = i;
      input_name_ = name;
    } else {
      output_index_ = i;
      output_name_ = name;
    }
  }
  if (input_index_ < 0 || output_index_ < 0) {
    throw std::runtime_error("[TRT] 找不到输入 / 输出张量");
  }

  input_dtype_ = engine_->getTensorDataType(input_name_.c_str());
  output_dtype_ = engine_->getTensorDataType(output_name_.c_str());

  const auto engine_input_dims = engine_->getTensorShape(input_name_.c_str());
  in_dims = to_vector(engine_input_dims);
  if (has_dynamic_dim(engine_input_dims)) {
    context_->setInputShape(
      input_name_.c_str(),
      nvinfer1::Dims4{1, input_c, input_h, input_w});
  }
  output_dims_ = to_vector(context_->getTensorShape(output_name_.c_str()));
#else
  input_index_ = 0;
  for (int i = 0; i < engine_->getNbBindings(); ++i) {
    if (engine_->bindingIsInput(i)) {
      input_index_ = i;
      break;
    }
  }
  output_index_ = 1 - input_index_;

  input_dtype_ = engine_->getBindingDataType(input_index_);
  output_dtype_ = engine_->getBindingDataType(output_index_);

  const auto engine_input_dims = engine_->getBindingDimensions(input_index_);
  in_dims = to_vector(engine_input_dims);
  if (has_dynamic_dim(engine_input_dims)) {
    context_->setBindingDimensions(input_index_, nvinfer1::Dims4{1, input_c, input_h, input_w});
  }
  output_dims_ = to_vector(context_->getBindingDimensions(output_index_));
#endif

  output_count_ = element_count(output_dims_);
  input_bytes_ = input_count * dtype_size(input_dtype_);
  output_bytes_ = output_count_ * dtype_size(output_dtype_);

  if (cudaMalloc(&device_input_, input_bytes_) != cudaSuccess) {
    throw std::runtime_error("[TRT] cudaMalloc(输入) 失败");
  }
  if (cudaMalloc(&device_output_, output_bytes_) != cudaSuccess) {
    throw std::runtime_error("[TRT] cudaMalloc(输出) 失败");
  }
  if (cudaHostAlloc(&host_input_, input_bytes_, cudaHostAllocDefault) != cudaSuccess) {
    throw std::runtime_error("[TRT] cudaHostAlloc(输入) 失败");
  }
  if (cudaHostAlloc(&host_output_, output_bytes_, cudaHostAllocDefault) != cudaSuccess) {
    throw std::runtime_error("[TRT] cudaHostAlloc(输出) 失败");
  }

#if NV_TENSORRT_MAJOR >= 10
  context_->setTensorAddress(input_name_.c_str(), device_input_);
  context_->setTensorAddress(output_name_.c_str(), device_output_);
#else
  bindings_[input_index_] = device_input_;
  bindings_[output_index_] = device_output_;
#endif

  bound_ = true;
  tools::logger()->info(
    "[TRT] 输入 dims=[{}] dtype={} / 输出 dims=[{}] dtype={}", to_string(in_dims),
    static_cast<int>(input_dtype_), to_string(output_dims_), static_cast<int>(output_dtype_));
}

void TRTInfer::Impl::run(
  size_t input_count, const void * input_host, bool input_is_fp16, void * output_host,
  bool output_is_fp16, size_t output_count)
{
  const bool engine_wants_fp16 = input_dtype_ == nvinfer1::DataType::kHALF;
  const void * src = input_host;
  if (engine_wants_fp16 && !input_is_fp16) {
    input_fp16_buffer_.resize(input_count);
    convert_fp32_to_fp16(
      static_cast<const float *>(input_host), input_fp16_buffer_.data(), input_count);
    src = input_fp16_buffer_.data();
  } else if (!engine_wants_fp16 && input_is_fp16) {
    input_fp32_buffer_.resize(input_count);
    convert_fp16_to_fp32(
      static_cast<const uint16_t *>(input_host), input_fp32_buffer_.data(), input_count);
    src = input_fp32_buffer_.data();
  }

  std::memcpy(host_input_, src, input_bytes_);

  cudaMemcpyAsync(device_input_, host_input_, input_bytes_, cudaMemcpyHostToDevice, stream_);
#if NV_TENSORRT_MAJOR >= 10
  context_->enqueueV3(stream_);
#else
  context_->enqueueV2(bindings_, stream_, nullptr);
#endif
  cudaMemcpyAsync(host_output_, device_output_, output_bytes_, cudaMemcpyDeviceToHost, stream_);
  cudaStreamSynchronize(stream_);

  const bool engine_outputs_fp16 = output_dtype_ == nvinfer1::DataType::kHALF;
  if (engine_outputs_fp16 && !output_is_fp16) {
    convert_fp16_to_fp32(
      static_cast<const uint16_t *>(host_output_), static_cast<float *>(output_host), output_count);
  } else if (!engine_outputs_fp16 && output_is_fp16) {
    convert_fp32_to_fp16(
      static_cast<const float *>(host_output_), static_cast<uint16_t *>(output_host),
      output_count);
  } else {
    std::memcpy(output_host, host_output_, output_bytes_);
  }
}

TRTInfer::TRTInfer(const std::string & model_path) : impl_(std::make_unique<Impl>(model_path)) {}

TRTInfer::~TRTInfer() = default;

void TRTInfer::bind(int input_w, int input_h, int input_c)
{
  impl_->bind(input_w, input_h, input_c);
}

std::vector<int64_t> TRTInfer::output_dims() const { return impl_->output_dims_; }

size_t TRTInfer::output_element_count() const { return impl_->output_count_; }

bool TRTInfer::input_is_fp16() const
{
  return impl_->input_dtype_ == nvinfer1::DataType::kHALF;
}

bool TRTInfer::output_is_fp16() const
{
  return impl_->output_dtype_ == nvinfer1::DataType::kHALF;
}

void TRTInfer::infer(
  const float * input, float * output, int input_w, int input_h, int input_c)
{
  bind(input_w, input_h, input_c);
  impl_->run(
    static_cast<size_t>(input_w) * static_cast<size_t>(input_h) * static_cast<size_t>(input_c),
    input, false, output, false, impl_->output_count_);
}

void TRTInfer::infer(
  const float * input, uint16_t * output, int input_w, int input_h, int input_c)
{
  bind(input_w, input_h, input_c);
  impl_->run(
    static_cast<size_t>(input_w) * static_cast<size_t>(input_h) * static_cast<size_t>(input_c),
    input, false, output, true, impl_->output_count_);
}

void TRTInfer::infer(
  const uint16_t * input, float * output, int input_w, int input_h, int input_c)
{
  bind(input_w, input_h, input_c);
  impl_->run(
    static_cast<size_t>(input_w) * static_cast<size_t>(input_h) * static_cast<size_t>(input_c),
    input, true, output, false, impl_->output_count_);
}

void TRTInfer::infer(
  const uint16_t * input, uint16_t * output, int input_w, int input_h, int input_c)
{
  bind(input_w, input_h, input_c);
  impl_->run(
    static_cast<size_t>(input_w) * static_cast<size_t>(input_h) * static_cast<size_t>(input_c),
    input, true, output, true, impl_->output_count_);
}

void TRTInfer::infer(
  const std::vector<float> & input, std::vector<float> & output, int input_w, int input_h,
  int input_c)
{
  bind(input_w, input_h, input_c);
  output.resize(impl_->output_count_);
  impl_->run(
    static_cast<size_t>(input_w) * static_cast<size_t>(input_h) * static_cast<size_t>(input_c),
    input.data(), false, output.data(), false, impl_->output_count_);
}

std::pair<int, int> output_matrix_shape(const std::vector<int64_t> & dims)
{
  if (dims.size() == 3 && dims[0] == 1) {
    return {static_cast<int>(dims[1]), static_cast<int>(dims[2])};
  }
  if (dims.size() == 2) {
    return {static_cast<int>(dims[0]), static_cast<int>(dims[1])};
  }
  throw std::runtime_error("[TRT] 不认识的输出形状 [" + to_string(dims) + "]，期望 [1, rows, cols]");
}

}  // namespace auto_aim
