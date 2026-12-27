#ifndef AUTO_AIM__TRT_INFER_HPP
#define AUTO_AIM__TRT_INFER_HPP

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace auto_aim
{

// TensorRT 推理封装。只在 SP_ARCH=jetson 的编译配置下存在（见顶层 CMakeLists），
// x86 编译配置里这一整个文件都不会被任何源文件 include。
//
// - 模型给 .engine / .trt：直接反序列化
// - 模型给 .onnx：启动时用 nvonnxparser 现场 build（开 FP16），不落盘
//
// 输入输出的 FP32 / FP16 转换都在内部做，调用方只管按自己的需要选重载：
//   float*     → 内部按引擎要求的类型转换
//   uint16_t*  → 半精度，调用方自己已经准备好 fp16（省一次转换）
//
// 用法：
//   auto trt = std::make_unique<TRTInfer>(model_path);
//   trt->bind(640, 640, 3);                  // 绑定输入尺寸，之后才能拿到输出形状
//   std::vector<float> out(trt->output_element_count());
//   trt->infer(input_chw, out.data(), 640, 640, 3);
class TRTInfer
{
public:
  explicit TRTInfer(const std::string & model_path);
  ~TRTInfer();

  TRTInfer(const TRTInfer &) = delete;
  TRTInfer & operator=(const TRTInfer &) = delete;

  // 绑定输入尺寸（宽、高、通道）。动态 shape 的引擎必须在第一次 infer 前调用；
  // 固定 shape 的引擎也会用它来推断输出尺寸。重复调用直接返回。
  void bind(int input_w, int input_h, int input_c);

  // 输出张量维度（原样返回引擎给的维度，一般形如 {1, 50, 8400}）
  std::vector<int64_t> output_dims() const;

  // 输出元素个数（所有维度相乘）
  size_t output_element_count() const;

  bool input_is_fp16() const;
  bool output_is_fp16() const;

  void infer(
    const float * input, float * output, int input_w, int input_h, int input_c);
  void infer(
    const float * input, uint16_t * output, int input_w, int input_h, int input_c);
  void infer(
    const uint16_t * input, float * output, int input_w, int input_h, int input_c);
  void infer(
    const uint16_t * input, uint16_t * output, int input_w, int input_h, int input_c);
  void infer(
    const std::vector<float> & input, std::vector<float> & output, int input_w, int input_h,
    int input_c);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// 把形如 {1, rows, cols} 的输出维度取成 (rows, cols)；
// 其它形状直接抛异常，避免把维度猜错了还继续跑。
std::pair<int, int> output_matrix_shape(const std::vector<int64_t> & dims);

}  // namespace auto_aim

#endif  // AUTO_AIM__TRT_INFER_HPP
