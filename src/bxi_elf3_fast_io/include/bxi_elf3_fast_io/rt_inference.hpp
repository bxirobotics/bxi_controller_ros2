#ifndef BXI_ELF3_FAST_IO_RT_INFERENCE_HPP_
#define BXI_ELF3_FAST_IO_RT_INFERENCE_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace bxi_elf3_fast_io {

struct RtTensorView {
  const char* name = nullptr;
  float* data = nullptr;
  size_t num_elements = 0;
};

struct RtConstTensorView {
  const char* name = nullptr;
  const float* data = nullptr;
  size_t num_elements = 0;
};

/**
 * Abstract zero-GIL C++ inference session.
 * All dynamic allocations occur during open(); run() is strictly zero-alloc.
 */
class RtInferenceSession {
 public:
  virtual ~RtInferenceSession() = default;

  virtual const char* backend_name() const noexcept = 0;

  virtual size_t input_count() const noexcept = 0;
  virtual size_t output_count() const noexcept = 0;

  virtual const std::string& input_name(size_t idx) const = 0;
  virtual const std::string& output_name(size_t idx) const = 0;

  virtual const std::vector<int64_t>& input_shape(size_t idx) const = 0;
  virtual const std::vector<int64_t>& output_shape(size_t idx) const = 0;

  virtual int find_input(const std::string& name) const noexcept = 0;
  virtual int find_output(const std::string& name) const noexcept = 0;

  /**
   * Bind caller-owned persistent float32 buffers to model inputs/outputs for
   * zero-copy execution where supported (ORT CreateTensorWithDataAsOrtValue /
   * RKNN zero-copy IO memory sync). Returns true on success.
   */
  virtual bool bind_buffers(
      const std::vector<RtConstTensorView>& inputs,
      const std::vector<RtTensorView>& outputs,
      std::string* out_error = nullptr) = 0;

  /**
   * Execute one inference pass using the bound buffers. Zero heap allocations.
   */
  virtual bool run_bound(std::string* out_error = nullptr) noexcept = 0;
};

struct OnnxOpenOptions {
  std::string model_path;
  std::string library_path;  // optional explicit path to libonnxruntime.so / .dll
  int intra_op_threads = 1;
};

struct RknnOpenOptions {
  std::string model_path;
  std::string library_path;  // optional explicit path to librknnrt.so
  int core_mask = 0;         // 0 = AUTO, 1 = CORE_0, 2 = CORE_1, 4 = CORE_2, 7 = 0_1_2
};

/**
 * Dynamically load ONNX Runtime C API via dlopen/LoadLibrary and open a session.
 * Returns nullptr and populates out_error on failure.
 */
std::unique_ptr<RtInferenceSession> OpenOnnxSession(
    const OnnxOpenOptions& opts,
    std::string* out_error = nullptr);

/**
 * Dynamically load Rockchip RKNN C API (librknnrt.so) via dlopen and open a session.
 * Returns nullptr and populates out_error on failure.
 */
std::unique_ptr<RtInferenceSession> OpenRknnSession(
    const RknnOpenOptions& opts,
    std::string* out_error = nullptr);

}  // namespace bxi_elf3_fast_io

#endif  // BXI_ELF3_FAST_IO_RT_INFERENCE_HPP_
