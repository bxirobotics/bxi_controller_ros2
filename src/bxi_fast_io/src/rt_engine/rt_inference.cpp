#include "bxi_fast_io/rt_engine/rt_inference.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <mutex>
#include <utility>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#define BXI_ORT_CALL __stdcall
using OrtCharType = wchar_t;
#else
#include <dlfcn.h>
#define BXI_ORT_CALL
using OrtCharType = char;
#endif

namespace bxi_fast_io {

namespace {

// ------------------------ Cross-platform dynamic loader ----------------------

void* DynOpen(const char* path) noexcept {
  if (path == nullptr || path[0] == '\0') {
    return nullptr;
  }
#ifdef _WIN32
  return reinterpret_cast<void*>(LoadLibraryA(path));
#else
  return dlopen(path, RTLD_NOW | RTLD_LOCAL);
#endif
}

void* DynSym(void* handle, const char* symbol) noexcept {
  if (handle == nullptr || symbol == nullptr) {
    return nullptr;
  }
#ifdef _WIN32
  return reinterpret_cast<void*>(
      GetProcAddress(reinterpret_cast<HMODULE>(handle), symbol));
#else
  return dlsym(handle, symbol);
#endif
}

std::string DynError() {
#ifdef _WIN32
  const DWORD code = GetLastError();
  return "Win32 error code " + std::to_string(code);
#else
  const char* err = dlerror();
  return err ? std::string(err) : std::string("unknown dlopen error");
#endif
}

// ---------------- Minimal ONNX Runtime C API v10+ ABI Table ------------------
// Matches upstream microsoft/onnxruntime (MIT License) binary vtable layout.

struct OrtEnv;
struct OrtStatus;
struct OrtMemoryInfo;
struct OrtIoBinding;
struct OrtSession;
struct OrtValue;
struct OrtRunOptions;
struct OrtTypeInfo;
struct OrtTensorTypeAndShapeInfo;
struct OrtSessionOptions;
struct OrtCustomOpDomain;
struct OrtModelMetadata;

struct OrtAllocator {
  uint32_t version;
  void*(BXI_ORT_CALL* Alloc)(OrtAllocator* this_, size_t size);
  void(BXI_ORT_CALL* Free)(OrtAllocator* this_, void* p);
  const OrtMemoryInfo*(BXI_ORT_CALL* Info)(const OrtAllocator* this_);
};

enum BxiOnnxTensorElementDataType : int {
  kOrtTypeUndefined = 0,
  kOrtTypeFloat = 1,
};

enum BxiOrtLoggingLevel : int {
  kOrtLogWarning = 2,
  kOrtLogError = 3,
};

enum BxiGraphOptimizationLevel : int {
  kOrtEnableAll = 99,
};

enum BxiExecutionMode : int {
  kOrtSequential = 0,
};

enum BxiOrtAllocatorType : int {
  kOrtDeviceAllocator = 0,
  kOrtArenaAllocator = 1,
};

enum BxiOrtMemType : int {
  kOrtMemTypeDefault = 0,
};

// Exact slot-for-slot prefix of `struct OrtApi` through `AddSessionConfigEntry` (slot 103).
struct BxiOrtApiPrefix {
  /* 0  */ void* CreateStatus;
  /* 1  */ void* GetErrorCode;
  /* 2  */ const char*(BXI_ORT_CALL* GetErrorMessage)(const OrtStatus* status) noexcept;
  /* 3  */ OrtStatus*(BXI_ORT_CALL* CreateEnv)(int log_level, const char* logid, OrtEnv** out) noexcept;
  /* 4  */ void* CreateEnvWithCustomLogger;
  /* 5  */ void* EnableTelemetryEvents;
  /* 6  */ void* DisableTelemetryEvents;
  /* 7  */ OrtStatus*(BXI_ORT_CALL* CreateSession)(const OrtEnv* env, const OrtCharType* model_path, const OrtSessionOptions* options, OrtSession** out) noexcept;
  /* 8  */ void* CreateSessionFromArray;
  /* 9  */ OrtStatus*(BXI_ORT_CALL* Run)(OrtSession* session, const OrtRunOptions* run_options, const char* const* input_names, const OrtValue* const* inputs, size_t input_len, const char* const* output_names, size_t output_names_len, OrtValue** outputs) noexcept;
  /* 10 */ OrtStatus*(BXI_ORT_CALL* CreateSessionOptions)(OrtSessionOptions** options) noexcept;
  /* 11 */ void* SetOptimizedModelFilePath;
  /* 12 */ void* CloneSessionOptions;
  /* 13 */ OrtStatus*(BXI_ORT_CALL* SetSessionExecutionMode)(OrtSessionOptions* options, int execution_mode) noexcept;
  /* 14 */ void* EnableProfiling;
  /* 15 */ OrtStatus*(BXI_ORT_CALL* DisableProfiling)(OrtSessionOptions* options) noexcept;
  /* 16 */ OrtStatus*(BXI_ORT_CALL* EnableMemPattern)(OrtSessionOptions* options) noexcept;
  /* 17 */ void* DisableMemPattern;
  /* 18 */ OrtStatus*(BXI_ORT_CALL* EnableCpuMemArena)(OrtSessionOptions* options) noexcept;
  /* 19 */ void* DisableCpuMemArena;
  /* 20 */ void* SetSessionLogId;
  /* 21 */ void* SetSessionLogVerbosityLevel;
  /* 22 */ void* SetSessionLogSeverityLevel;
  /* 23 */ OrtStatus*(BXI_ORT_CALL* SetSessionGraphOptimizationLevel)(OrtSessionOptions* options, int graph_opt_level) noexcept;
  /* 24 */ OrtStatus*(BXI_ORT_CALL* SetIntraOpNumThreads)(OrtSessionOptions* options, int intra_op_num_threads) noexcept;
  /* 25 */ OrtStatus*(BXI_ORT_CALL* SetInterOpNumThreads)(OrtSessionOptions* options, int inter_op_num_threads) noexcept;
  /* 26 */ void* CreateCustomOpDomain;
  /* 27 */ void* CustomOpDomain_Add;
  /* 28 */ void* AddCustomOpDomain;
  /* 29 */ void* RegisterCustomOpsLibrary;
  /* 30 */ OrtStatus*(BXI_ORT_CALL* SessionGetInputCount)(const OrtSession* session, size_t* out) noexcept;
  /* 31 */ OrtStatus*(BXI_ORT_CALL* SessionGetOutputCount)(const OrtSession* session, size_t* out) noexcept;
  /* 32 */ void* SessionGetOverridableInitializerCount;
  /* 33 */ OrtStatus*(BXI_ORT_CALL* SessionGetInputTypeInfo)(const OrtSession* session, size_t index, OrtTypeInfo** type_info) noexcept;
  /* 34 */ OrtStatus*(BXI_ORT_CALL* SessionGetOutputTypeInfo)(const OrtSession* session, size_t index, OrtTypeInfo** type_info) noexcept;
  /* 35 */ void* SessionGetOverridableInitializerTypeInfo;
  /* 36 */ OrtStatus*(BXI_ORT_CALL* SessionGetInputName)(const OrtSession* session, size_t index, OrtAllocator* allocator, char** value) noexcept;
  /* 37 */ OrtStatus*(BXI_ORT_CALL* SessionGetOutputName)(const OrtSession* session, size_t index, OrtAllocator* allocator, char** value) noexcept;
  /* 38 */ void* SessionGetOverridableInitializerName;
  /* 39 */ void* CreateRunOptions;
  /* 40 */ void* RunOptionsSetRunLogVerbosityLevel;
  /* 41 */ void* RunOptionsSetRunLogSeverityLevel;
  /* 42 */ void* RunOptionsSetRunTag;
  /* 43 */ void* RunOptionsGetRunLogVerbosityLevel;
  /* 44 */ void* RunOptionsGetRunLogSeverityLevel;
  /* 45 */ void* RunOptionsGetRunTag;
  /* 46 */ void* RunOptionsSetTerminate;
  /* 47 */ void* RunOptionsUnsetTerminate;
  /* 48 */ void* CreateTensorAsOrtValue;
  /* 49 */ OrtStatus*(BXI_ORT_CALL* CreateTensorWithDataAsOrtValue)(const OrtMemoryInfo* info, void* p_data, size_t p_data_len, const int64_t* shape, size_t shape_len, int type, OrtValue** out) noexcept;
  /* 50 */ void* IsTensor;
  /* 51 */ OrtStatus*(BXI_ORT_CALL* GetTensorMutableData)(OrtValue* value, void** out) noexcept;
  /* 52 */ void* FillStringTensor;
  /* 53 */ void* GetStringTensorDataLength;
  /* 54 */ void* GetStringTensorContent;
  /* 55 */ OrtStatus*(BXI_ORT_CALL* CastTypeInfoToTensorInfo)(const OrtTypeInfo* type_info, const OrtTensorTypeAndShapeInfo** out) noexcept;
  /* 56 */ void* GetOnnxTypeFromTypeInfo;
  /* 57 */ void* CreateTensorTypeAndShapeInfo;
  /* 58 */ void* SetTensorElementType;
  /* 59 */ void* SetDimensions;
  /* 60 */ OrtStatus*(BXI_ORT_CALL* GetTensorElementType)(const OrtTensorTypeAndShapeInfo* info, int* out) noexcept;
  /* 61 */ OrtStatus*(BXI_ORT_CALL* GetDimensionsCount)(const OrtTensorTypeAndShapeInfo* info, size_t* out) noexcept;
  /* 62 */ OrtStatus*(BXI_ORT_CALL* GetDimensions)(const OrtTensorTypeAndShapeInfo* info, int64_t* dim_values, size_t dim_values_length) noexcept;
  /* 63 */ void* GetSymbolicDimensions;
  /* 64 */ void* GetTensorShapeElementCount;
  /* 65 */ void* GetTensorTypeAndShape;
  /* 66 */ void* GetTypeInfo;
  /* 67 */ void* GetValueType;
  /* 68 */ void* CreateMemoryInfo;
  /* 69 */ OrtStatus*(BXI_ORT_CALL* CreateCpuMemoryInfo)(int allocator_type, int mem_type, OrtMemoryInfo** out) noexcept;
  /* 70 */ void* CompareMemoryInfo;
  /* 71 */ void* MemoryInfoGetName;
  /* 72 */ void* MemoryInfoGetId;
  /* 73 */ void* MemoryInfoGetMemType;
  /* 74 */ void* MemoryInfoGetType;
  /* 75 */ void* AllocatorAlloc;
  /* 76 */ OrtStatus*(BXI_ORT_CALL* AllocatorFree)(OrtAllocator* ort_allocator, void* p) noexcept;
  /* 77 */ void* AllocatorGetInfo;
  /* 78 */ OrtStatus*(BXI_ORT_CALL* GetAllocatorWithDefaultOptions)(OrtAllocator** out) noexcept;
  /* 79 */ void* AddFreeDimensionOverride;
  /* 80 */ void* GetValue;
  /* 81 */ void* GetValueCount;
  /* 82 */ void* CreateValue;
  /* 83 */ void* CreateOpaqueValue;
  /* 84 */ void* GetOpaqueValue;
  /* 85 */ void* KernelInfoGetAttribute_float;
  /* 86 */ void* KernelInfoGetAttribute_int64;
  /* 87 */ void* KernelInfoGetAttribute_string;
  /* 88 */ void* KernelContext_GetInputCount;
  /* 89 */ void* KernelContext_GetOutputCount;
  /* 90 */ void* KernelContext_GetInput;
  /* 91 */ void* KernelContext_GetOutput;
  /* 92 */ void(BXI_ORT_CALL* ReleaseEnv)(OrtEnv* input) noexcept;
  /* 93 */ void(BXI_ORT_CALL* ReleaseStatus)(OrtStatus* input) noexcept;
  /* 94 */ void(BXI_ORT_CALL* ReleaseMemoryInfo)(OrtMemoryInfo* input) noexcept;
  /* 95 */ void(BXI_ORT_CALL* ReleaseSession)(OrtSession* input) noexcept;
  /* 96 */ void(BXI_ORT_CALL* ReleaseValue)(OrtValue* input) noexcept;
  /* 97 */ void(BXI_ORT_CALL* ReleaseRunOptions)(OrtRunOptions* input) noexcept;
  /* 98 */ void(BXI_ORT_CALL* ReleaseTypeInfo)(OrtTypeInfo* input) noexcept;
  /* 99 */ void(BXI_ORT_CALL* ReleaseTensorTypeAndShapeInfo)(OrtTensorTypeAndShapeInfo* input) noexcept;
  /* 100*/ void(BXI_ORT_CALL* ReleaseSessionOptions)(OrtSessionOptions* input) noexcept;
  /* 101*/ void* ReleaseCustomOpDomain;
  /* 102*/ void* GetDenotationFromTypeInfo;
  /* 103*/ void* CastTypeInfoToMapTypeInfo;
  /* 104*/ void* CastTypeInfoToSequenceTypeInfo;
  /* 105*/ void* GetMapKeyType;
  /* 106*/ void* GetMapValueType;
  /* 107*/ void* GetSequenceElementType;
  /* 108*/ void* ReleaseMapTypeInfo;
  /* 109*/ void* ReleaseSequenceTypeInfo;
  /* 110*/ void* SessionEndProfiling;
  /* 111*/ void* SessionGetModelMetadata;
  /* 112*/ void* ModelMetadataGetProducerName;
  /* 113*/ void* ModelMetadataGetGraphName;
  /* 114*/ void* ModelMetadataGetDomain;
  /* 115*/ void* ModelMetadataGetDescription;
  /* 116*/ void* ModelMetadataLookupCustomMetadataMap;
  /* 117*/ void* ModelMetadataGetVersion;
  /* 118*/ void* ReleaseModelMetadata;
  /* 119*/ void* CreateEnvWithGlobalThreadPools;
  /* 120*/ void* DisablePerSessionThreads;
  /* 121*/ void* CreateThreadingOptions;
  /* 122*/ void* ReleaseThreadingOptions;
  /* 123*/ void* ModelMetadataGetCustomMetadataMapKeys;
  /* 124*/ void* AddFreeDimensionOverrideByName;
  /* 125*/ void* GetAvailableProviders;
  /* 126*/ void* ReleaseAvailableProviders;
  /* 127*/ void* GetStringTensorElementLength;
  /* 128*/ void* GetStringTensorElement;
  /* 129*/ void* FillStringTensorElement;
  /* 130*/ OrtStatus*(BXI_ORT_CALL* AddSessionConfigEntry)(OrtSessionOptions* options, const char* config_key, const char* config_value) noexcept;
};

struct BxiOrtApiBase {
  const BxiOrtApiPrefix*(BXI_ORT_CALL* GetApi)(uint32_t version) noexcept;
  const char*(BXI_ORT_CALL* GetVersionString)(void) noexcept;
};

using OrtGetApiBaseFn = const BxiOrtApiBase*(BXI_ORT_CALL*)(void) noexcept;

struct OrtGlobalRuntime {
  std::mutex mtx;
  void* lib_handle = nullptr;
  const BxiOrtApiPrefix* api = nullptr;
  OrtEnv* env = nullptr;
  OrtMemoryInfo* cpu_mem_info = nullptr;
};

OrtGlobalRuntime& GetOrtGlobal() {
  static OrtGlobalRuntime instance;
  return instance;
}

bool EnsureOrtLoaded(
    const std::string& explicit_lib,
    const BxiOrtApiPrefix** out_api,
    OrtEnv** out_env,
    OrtMemoryInfo** out_mem_info,
    std::string* out_error) {
  auto& g = GetOrtGlobal();
  std::lock_guard<std::mutex> lock(g.mtx);
  if (g.api != nullptr && g.env != nullptr && g.cpu_mem_info != nullptr) {
    *out_api = g.api;
    *out_env = g.env;
    *out_mem_info = g.cpu_mem_info;
    return true;
  }

  std::vector<std::string> candidates;
  if (!explicit_lib.empty()) {
    candidates.push_back(explicit_lib);
  }
  if (const char* env_lib = std::getenv("BXI_ORT_LIB")) {
    if (env_lib[0] != '\0') {
      candidates.emplace_back(env_lib);
    }
  }
#ifdef _WIN32
  candidates.emplace_back("onnxruntime.dll");
#else
  candidates.emplace_back("libonnxruntime.so");
  candidates.emplace_back("libonnxruntime.so.1");
  candidates.emplace_back("/usr/lib/libonnxruntime.so");
  candidates.emplace_back("/usr/local/lib/libonnxruntime.so");
#endif

  std::string last_err;
  for (const auto& candidate : candidates) {
    g.lib_handle = DynOpen(candidate.c_str());
    if (g.lib_handle != nullptr) {
      break;
    }
    last_err = DynError();
  }
  if (g.lib_handle == nullptr) {
    if (out_error != nullptr) {
      *out_error = "failed to dlopen libonnxruntime: " + last_err;
    }
    return false;
  }

  auto get_base = reinterpret_cast<OrtGetApiBaseFn>(
      DynSym(g.lib_handle, "OrtGetApiBase"));
  if (get_base == nullptr) {
    if (out_error != nullptr) {
      *out_error = "OrtGetApiBase symbol missing in libonnxruntime";
    }
    return false;
  }

  const BxiOrtApiBase* base = get_base();
  if (base == nullptr || base->GetApi == nullptr) {
    if (out_error != nullptr) {
      *out_error = "OrtGetApiBase returned null";
    }
    return false;
  }

  // Request API version 10 (compatible with all ORT 1.10 through 1.30+).
  g.api = base->GetApi(10);
  if (g.api == nullptr) {
    g.api = base->GetApi(1);
  }
  if (g.api == nullptr) {
    if (out_error != nullptr) {
      *out_error = "OrtApiBase::GetApi returned null";
    }
    return false;
  }

  OrtStatus* st = g.api->CreateEnv(kOrtLogError, "bxi_rt", &g.env);
  if (st != nullptr) {
    if (out_error != nullptr) {
      *out_error = std::string("ORT CreateEnv failed: ") + g.api->GetErrorMessage(st);
    }
    g.api->ReleaseStatus(st);
    return false;
  }

  st = g.api->CreateCpuMemoryInfo(kOrtDeviceAllocator, kOrtMemTypeDefault, &g.cpu_mem_info);
  if (st != nullptr) {
    if (out_error != nullptr) {
      *out_error = std::string("ORT CreateCpuMemoryInfo failed: ") +
                   g.api->GetErrorMessage(st);
    }
    g.api->ReleaseStatus(st);
    return false;
  }

  *out_api = g.api;
  *out_env = g.env;
  *out_mem_info = g.cpu_mem_info;
  return true;
}

class OnnxNativeSession final : public RtInferenceSession {
 public:
  OnnxNativeSession(
      const BxiOrtApiPrefix* api,
      OrtMemoryInfo* mem_info,
      OrtSession* session,
      std::vector<std::string> in_names,
      std::vector<std::vector<int64_t>> in_shapes,
      std::vector<std::string> out_names,
      std::vector<std::vector<int64_t>> out_shapes)
      : api_(api),
        mem_info_(mem_info),
        session_(session),
        in_names_(std::move(in_names)),
        in_shapes_(std::move(in_shapes)),
        out_names_(std::move(out_names)),
        out_shapes_(std::move(out_shapes)) {}

  ~OnnxNativeSession() override {
    release_bound_values();
    if (session_ != nullptr && api_ != nullptr) {
      api_->ReleaseSession(session_);
      session_ = nullptr;
    }
  }

  const char* backend_name() const noexcept override { return "onnxruntime_c"; }

  size_t input_count() const noexcept override { return in_names_.size(); }
  size_t output_count() const noexcept override { return out_names_.size(); }

  const std::string& input_name(size_t idx) const override {
    return in_names_.at(idx);
  }
  const std::string& output_name(size_t idx) const override {
    return out_names_.at(idx);
  }
  const std::vector<int64_t>& input_shape(size_t idx) const override {
    return in_shapes_.at(idx);
  }
  const std::vector<int64_t>& output_shape(size_t idx) const override {
    return out_shapes_.at(idx);
  }

  int find_input(const std::string& name) const noexcept override {
    for (size_t i = 0; i < in_names_.size(); ++i) {
      if (in_names_[i] == name) return static_cast<int>(i);
    }
    return -1;
  }

  int find_output(const std::string& name) const noexcept override {
    for (size_t i = 0; i < out_names_.size(); ++i) {
      if (out_names_[i] == name) return static_cast<int>(i);
    }
    return -1;
  }

  bool bind_buffers(
      const std::vector<RtConstTensorView>& inputs,
      const std::vector<RtTensorView>& outputs,
      std::string* out_error) override {
    release_bound_values();

    for (const auto& view : inputs) {
      if (view.name == nullptr || view.data == nullptr) {
        if (out_error != nullptr) *out_error = "null input tensor view";
        return false;
      }
      const int idx = find_input(view.name);
      if (idx < 0) {
        if (out_error != nullptr) {
          *out_error = std::string("unknown ORT input: ") + view.name;
        }
        return false;
      }
      std::vector<int64_t> concrete = resolve_shape(
          in_shapes_[static_cast<size_t>(idx)], view.num_elements);
      if (concrete.empty()) {
        if (out_error != nullptr) {
          *out_error = std::string("ORT input element count mismatch for ") + view.name;
        }
        return false;
      }
      OrtValue* val = nullptr;
      OrtStatus* st = api_->CreateTensorWithDataAsOrtValue(
          mem_info_,
          const_cast<float*>(view.data),
          view.num_elements * sizeof(float),
          concrete.data(),
          concrete.size(),
          kOrtTypeFloat,
          &val);
      if (st != nullptr) {
        if (out_error != nullptr) {
          *out_error = std::string("CreateTensorWithDataAsOrtValue(in) failed: ") +
                       api_->GetErrorMessage(st);
        }
        api_->ReleaseStatus(st);
        release_bound_values();
        return false;
      }
      bound_in_names_.push_back(in_names_[static_cast<size_t>(idx)].c_str());
      bound_in_vals_.push_back(val);
    }

    for (const auto& view : outputs) {
      if (view.name == nullptr || view.data == nullptr) {
        if (out_error != nullptr) *out_error = "null output tensor view";
        release_bound_values();
        return false;
      }
      const int idx = find_output(view.name);
      if (idx < 0) {
        if (out_error != nullptr) {
          *out_error = std::string("unknown ORT output: ") + view.name;
        }
        release_bound_values();
        return false;
      }
      std::vector<int64_t> concrete = resolve_shape(
          out_shapes_[static_cast<size_t>(idx)], view.num_elements);
      if (concrete.empty()) {
        if (out_error != nullptr) {
          *out_error = std::string("ORT output element count mismatch for ") + view.name;
        }
        release_bound_values();
        return false;
      }
      OrtValue* val = nullptr;
      OrtStatus* st = api_->CreateTensorWithDataAsOrtValue(
          mem_info_,
          view.data,
          view.num_elements * sizeof(float),
          concrete.data(),
          concrete.size(),
          kOrtTypeFloat,
          &val);
      if (st != nullptr) {
        if (out_error != nullptr) {
          *out_error = std::string("CreateTensorWithDataAsOrtValue(out) failed: ") +
                       api_->GetErrorMessage(st);
        }
        api_->ReleaseStatus(st);
        release_bound_values();
        return false;
      }
      bound_out_names_.push_back(out_names_[static_cast<size_t>(idx)].c_str());
      bound_out_vals_.push_back(val);
    }

    return !bound_in_vals_.empty() && !bound_out_vals_.empty();
  }

  bool run_bound(std::string* out_error) noexcept override {
    if (bound_in_vals_.empty() || bound_out_vals_.empty()) {
      if (out_error != nullptr) *out_error = "ORT buffers are not bound";
      return false;
    }
    OrtStatus* st = api_->Run(
        session_,
        nullptr,
        bound_in_names_.data(),
        bound_in_vals_.data(),
        bound_in_vals_.size(),
        bound_out_names_.data(),
        bound_out_vals_.size(),
        bound_out_vals_.data());
    if (st != nullptr) {
      if (out_error != nullptr) {
        *out_error = std::string("ORT Run failed: ") + api_->GetErrorMessage(st);
      }
      api_->ReleaseStatus(st);
      return false;
    }
    return true;
  }

 private:
  static std::vector<int64_t> resolve_shape(
      const std::vector<int64_t>& declared, size_t num_elements) {
    if (declared.empty()) {
      return {static_cast<int64_t>(num_elements)};
    }
    std::vector<int64_t> concrete = declared;
    size_t known_product = 1;
    int dynamic_idx = -1;
    for (size_t i = 0; i < concrete.size(); ++i) {
      if (concrete[i] <= 0) {
        if (dynamic_idx < 0) {
          dynamic_idx = static_cast<int>(i);
          concrete[i] = 1;
        } else {
          concrete[i] = 1;
        }
      } else {
        known_product *= static_cast<size_t>(concrete[i]);
      }
    }
    if (dynamic_idx >= 0 && known_product > 0 && (num_elements % known_product == 0)) {
      concrete[static_cast<size_t>(dynamic_idx)] =
          static_cast<int64_t>(num_elements / known_product);
      known_product = num_elements;
    }
    if (known_product != num_elements) {
      return {};
    }
    return concrete;
  }

  void release_bound_values() noexcept {
    if (api_ != nullptr) {
      for (OrtValue* v : bound_in_vals_) {
        if (v != nullptr) api_->ReleaseValue(v);
      }
      for (OrtValue* v : bound_out_vals_) {
        if (v != nullptr) api_->ReleaseValue(v);
      }
    }
    bound_in_vals_.clear();
    bound_out_vals_.clear();
    bound_in_names_.clear();
    bound_out_names_.clear();
  }

  const BxiOrtApiPrefix* api_ = nullptr;
  OrtMemoryInfo* mem_info_ = nullptr;
  OrtSession* session_ = nullptr;
  std::vector<std::string> in_names_;
  std::vector<std::vector<int64_t>> in_shapes_;
  std::vector<std::string> out_names_;
  std::vector<std::vector<int64_t>> out_shapes_;

  std::vector<const char*> bound_in_names_;
  std::vector<OrtValue*> bound_in_vals_;
  std::vector<const char*> bound_out_names_;
  std::vector<OrtValue*> bound_out_vals_;
};

// -------------------- Minimal RKNN C ABI Dynamic Binding ---------------------

#ifdef __arm__
using RknnCtx = uint32_t;
#else
using RknnCtx = uint64_t;
#endif

struct RknnIoNum {
  uint32_t n_input;
  uint32_t n_output;
};

struct RknnTensorAttr {
  uint32_t index;
  uint32_t n_dims;
  uint32_t dims[16];
  char name[256];
  uint32_t n_elems;
  uint32_t size;
  int fmt;
  int type;
  int qnt_type;
  int8_t fl;
  int32_t zp;
  float scale;
  uint32_t w_stride;
  uint32_t size_with_stride;
  uint8_t pass_through;
  uint32_t h_stride;
};

struct RknnInput {
  uint32_t index;
  void* buf;
  uint32_t size;
  uint8_t pass_through;
  int type;
  int fmt;
};

struct RknnOutput {
  uint8_t want_float;
  uint8_t is_prealloc;
  uint32_t index;
  void* buf;
  uint32_t size;
};

using RknnInitFn = int (*)(RknnCtx*, void*, uint32_t, uint32_t, void*);
using RknnDestroyFn = int (*)(RknnCtx);
using RknnQueryFn = int (*)(RknnCtx, int, void*, uint32_t);
using RknnSetCoreMaskFn = int (*)(RknnCtx, int);
using RknnInputsSetFn = int (*)(RknnCtx, uint32_t, RknnInput*);
using RknnRunFn = int (*)(RknnCtx, void*);
using RknnOutputsGetFn = int (*)(RknnCtx, uint32_t, RknnOutput*, void*);
using RknnOutputsReleaseFn = int (*)(RknnCtx, uint32_t, RknnOutput*);

struct RknnSymbolTable {
  std::mutex mtx;
  void* lib_handle = nullptr;
  RknnInitFn init = nullptr;
  RknnDestroyFn destroy = nullptr;
  RknnQueryFn query = nullptr;
  RknnSetCoreMaskFn set_core_mask = nullptr;
  RknnInputsSetFn inputs_set = nullptr;
  RknnRunFn run = nullptr;
  RknnOutputsGetFn outputs_get = nullptr;
  RknnOutputsReleaseFn outputs_release = nullptr;
};

RknnSymbolTable& GetRknnGlobal() {
  static RknnSymbolTable table;
  return table;
}

bool EnsureRknnLoaded(
    const std::string& explicit_lib,
    RknnSymbolTable** out_syms,
    std::string* out_error) {
  auto& t = GetRknnGlobal();
  std::lock_guard<std::mutex> lock(t.mtx);
  if (t.init != nullptr) {
    *out_syms = &t;
    return true;
  }

  std::vector<std::string> candidates;
  if (!explicit_lib.empty()) {
    candidates.push_back(explicit_lib);
  }
  if (const char* env_lib = std::getenv("BXI_RKNN_LIB")) {
    if (env_lib[0] != '\0') {
      candidates.emplace_back(env_lib);
    }
  }
  candidates.emplace_back("librknnrt.so");
  candidates.emplace_back("/usr/lib/librknnrt.so");
  candidates.emplace_back("/usr/lib/aarch64-linux-gnu/librknnrt.so");

  std::string last_err;
  for (const auto& candidate : candidates) {
    t.lib_handle = DynOpen(candidate.c_str());
    if (t.lib_handle != nullptr) {
      break;
    }
    last_err = DynError();
  }
  if (t.lib_handle == nullptr) {
    if (out_error != nullptr) {
      *out_error = "failed to dlopen librknnrt.so: " + last_err;
    }
    return false;
  }

  t.init = reinterpret_cast<RknnInitFn>(DynSym(t.lib_handle, "rknn_init"));
  t.destroy = reinterpret_cast<RknnDestroyFn>(DynSym(t.lib_handle, "rknn_destroy"));
  t.query = reinterpret_cast<RknnQueryFn>(DynSym(t.lib_handle, "rknn_query"));
  t.set_core_mask = reinterpret_cast<RknnSetCoreMaskFn>(
      DynSym(t.lib_handle, "rknn_set_core_mask"));
  t.inputs_set = reinterpret_cast<RknnInputsSetFn>(
      DynSym(t.lib_handle, "rknn_inputs_set"));
  t.run = reinterpret_cast<RknnRunFn>(DynSym(t.lib_handle, "rknn_run"));
  t.outputs_get = reinterpret_cast<RknnOutputsGetFn>(
      DynSym(t.lib_handle, "rknn_outputs_get"));
  t.outputs_release = reinterpret_cast<RknnOutputsReleaseFn>(
      DynSym(t.lib_handle, "rknn_outputs_release"));

  if (!t.init || !t.destroy || !t.query || !t.inputs_set ||
      !t.run || !t.outputs_get || !t.outputs_release) {
    if (out_error != nullptr) {
      *out_error = "librknnrt.so is missing required RKNN C API symbols";
    }
    t.init = nullptr;
    return false;
  }

  *out_syms = &t;
  return true;
}

class RknnNativeSession final : public RtInferenceSession {
 public:
  RknnNativeSession(
      RknnSymbolTable* syms,
      RknnCtx ctx,
      std::vector<std::string> in_names,
      std::vector<std::vector<int64_t>> in_shapes,
      std::vector<int> in_fmts,
      std::vector<std::string> out_names,
      std::vector<std::vector<int64_t>> out_shapes)
      : syms_(syms),
        ctx_(ctx),
        has_ctx_(true),
        in_names_(std::move(in_names)),
        in_shapes_(std::move(in_shapes)),
        in_fmts_(std::move(in_fmts)),
        out_names_(std::move(out_names)),
        out_shapes_(std::move(out_shapes)) {}

  ~RknnNativeSession() override {
    if (has_ctx_ && syms_ != nullptr && syms_->destroy != nullptr) {
      (void)syms_->destroy(ctx_);
      has_ctx_ = false;
    }
  }

  const char* backend_name() const noexcept override { return "rknn_c"; }

  size_t input_count() const noexcept override { return in_names_.size(); }
  size_t output_count() const noexcept override { return out_names_.size(); }

  const std::string& input_name(size_t idx) const override {
    return in_names_.at(idx);
  }
  const std::string& output_name(size_t idx) const override {
    return out_names_.at(idx);
  }
  const std::vector<int64_t>& input_shape(size_t idx) const override {
    return in_shapes_.at(idx);
  }
  const std::vector<int64_t>& output_shape(size_t idx) const override {
    return out_shapes_.at(idx);
  }

  int find_input(const std::string& name) const noexcept override {
    for (size_t i = 0; i < in_names_.size(); ++i) {
      if (in_names_[i] == name) return static_cast<int>(i);
    }
    return -1;
  }

  int find_output(const std::string& name) const noexcept override {
    for (size_t i = 0; i < out_names_.size(); ++i) {
      if (out_names_[i] == name) return static_cast<int>(i);
    }
    return -1;
  }

  bool bind_buffers(
      const std::vector<RtConstTensorView>& inputs,
      const std::vector<RtTensorView>& outputs,
      std::string* out_error) override {
    rknn_inputs_.clear();
    rknn_outputs_.clear();

    // RKNN inputs_set / prealloc outputs_get write directly into caller-owned
    // float32 buffers (`is_prealloc = 1, want_float = 1`) with zero heap allocs!
    for (const auto& view : inputs) {
      if (view.name == nullptr || view.data == nullptr) {
        if (out_error != nullptr) *out_error = "null RKNN input view";
        return false;
      }
      int idx = find_input(view.name);
      if (idx < 0 && inputs.size() == 1 && in_names_.size() == 1) {
        idx = 0;
      }
      if (idx < 0) {
        if (out_error != nullptr) {
          *out_error = std::string("unknown RKNN input: ") + view.name;
        }
        return false;
      }
      RknnInput in{};
      in.index = static_cast<uint32_t>(idx);
      in.buf = const_cast<float*>(view.data);
      in.size = static_cast<uint32_t>(view.num_elements * sizeof(float));
      in.pass_through = 0;
      in.type = 0;  // RKNN_TENSOR_FLOAT32
      in.fmt = in_fmts_[static_cast<size_t>(idx)];
      rknn_inputs_.push_back(in);
    }

    for (const auto& view : outputs) {
      if (view.name == nullptr || view.data == nullptr) {
        if (out_error != nullptr) *out_error = "null RKNN output view";
        return false;
      }
      int idx = find_output(view.name);
      if (idx < 0 && outputs.size() == 1 && out_names_.size() == 1) {
        idx = 0;
      }
      if (idx < 0) {
        if (out_error != nullptr) {
          *out_error = std::string("unknown RKNN output: ") + view.name;
        }
        return false;
      }
      RknnOutput out{};
      out.want_float = 1;
      out.is_prealloc = 1;  // Direct write into caller buffer, zero malloc/free!
      out.index = static_cast<uint32_t>(idx);
      out.buf = view.data;
      out.size = static_cast<uint32_t>(view.num_elements * sizeof(float));
      rknn_outputs_.push_back(out);
    }

    return !rknn_inputs_.empty() && !rknn_outputs_.empty();
  }

  bool run_bound(std::string* out_error) noexcept override {
    if (rknn_inputs_.empty() || rknn_outputs_.empty()) {
      if (out_error != nullptr) *out_error = "RKNN buffers are not bound";
      return false;
    }
    int rc = syms_->inputs_set(
        ctx_, static_cast<uint32_t>(rknn_inputs_.size()), rknn_inputs_.data());
    if (rc != 0) {
      if (out_error != nullptr) {
        *out_error = "rknn_inputs_set failed code=" + std::to_string(rc);
      }
      return false;
    }
    rc = syms_->run(ctx_, nullptr);
    if (rc != 0) {
      if (out_error != nullptr) {
        *out_error = "rknn_run failed code=" + std::to_string(rc);
      }
      return false;
    }
    rc = syms_->outputs_get(
        ctx_,
        static_cast<uint32_t>(rknn_outputs_.size()),
        rknn_outputs_.data(),
        nullptr);
    if (rc != 0) {
      if (out_error != nullptr) {
        *out_error = "rknn_outputs_get failed code=" + std::to_string(rc);
      }
      return false;
    }
    (void)syms_->outputs_release(
        ctx_, static_cast<uint32_t>(rknn_outputs_.size()), rknn_outputs_.data());
    return true;
  }

 private:
  RknnSymbolTable* syms_ = nullptr;
  RknnCtx ctx_{};
  bool has_ctx_ = false;
  std::vector<std::string> in_names_;
  std::vector<std::vector<int64_t>> in_shapes_;
  std::vector<int> in_fmts_;
  std::vector<std::string> out_names_;
  std::vector<std::vector<int64_t>> out_shapes_;

  std::vector<RknnInput> rknn_inputs_;
  std::vector<RknnOutput> rknn_outputs_;
};

}  // namespace

std::unique_ptr<RtInferenceSession> OpenOnnxSession(
    const OnnxOpenOptions& opts,
    std::string* out_error) {
  const BxiOrtApiPrefix* api = nullptr;
  OrtEnv* env = nullptr;
  OrtMemoryInfo* mem_info = nullptr;
  if (!EnsureOrtLoaded(opts.library_path, &api, &env, &mem_info, out_error)) {
    return nullptr;
  }

  OrtSessionOptions* sess_opts = nullptr;
  OrtStatus* st = api->CreateSessionOptions(&sess_opts);
  if (st != nullptr) {
    if (out_error != nullptr) {
      *out_error = std::string("CreateSessionOptions failed: ") +
                   api->GetErrorMessage(st);
    }
    api->ReleaseStatus(st);
    return nullptr;
  }

  int threads = opts.intra_op_threads;
  if (threads <= 0) {
    if (const char* env_t = std::getenv("BXI_ONNX_INTRA_OP_THREADS")) {
      threads = std::max(1, std::atoi(env_t));
    } else {
      threads = 1;
    }
  }
  auto check_opt = [&](OrtStatus* s) {
    if (s != nullptr) {
      api->ReleaseStatus(s);
    }
  };
  check_opt(api->SetIntraOpNumThreads(sess_opts, threads));
  check_opt(api->SetInterOpNumThreads(sess_opts, 1));
  check_opt(api->SetSessionExecutionMode(sess_opts, kOrtSequential));
  check_opt(api->SetSessionGraphOptimizationLevel(sess_opts, kOrtEnableAll));
  if (api->DisableProfiling != nullptr) {
    check_opt(api->DisableProfiling(sess_opts));
  }
  if (api->EnableCpuMemArena != nullptr) {
    check_opt(api->EnableCpuMemArena(sess_opts));
  }
  if (api->EnableMemPattern != nullptr) {
    check_opt(api->EnableMemPattern(sess_opts));
  }
  if (api->AddSessionConfigEntry != nullptr) {
    check_opt(api->AddSessionConfigEntry(
        sess_opts, "session.intra_op.allow_spinning", "0"));
    check_opt(api->AddSessionConfigEntry(
        sess_opts, "session.inter_op.allow_spinning", "0"));
  }

  OrtSession* session = nullptr;
#ifdef _WIN32
  const int wlen = MultiByteToWideChar(
      CP_UTF8, 0, opts.model_path.c_str(), -1, nullptr, 0);
  std::wstring wpath(static_cast<size_t>(std::max(1, wlen)), L'\0');
  MultiByteToWideChar(
      CP_UTF8, 0, opts.model_path.c_str(), -1, &wpath[0], wlen);
  st = api->CreateSession(env, wpath.c_str(), sess_opts, &session);
#else
  st = api->CreateSession(env, opts.model_path.c_str(), sess_opts, &session);
#endif
  api->ReleaseSessionOptions(sess_opts);
  if (st != nullptr) {
    if (out_error != nullptr) {
      *out_error = std::string("ORT CreateSession failed: ") +
                   api->GetErrorMessage(st);
    }
    api->ReleaseStatus(st);
    return nullptr;
  }

  OrtAllocator* alloc = nullptr;
  st = api->GetAllocatorWithDefaultOptions(&alloc);
  if (st != nullptr) {
    if (out_error != nullptr) {
      *out_error = std::string("GetAllocatorWithDefaultOptions failed: ") +
                   api->GetErrorMessage(st);
    }
    api->ReleaseStatus(st);
    api->ReleaseSession(session);
    return nullptr;
  }

  auto query_tensors = [&](bool is_input,
                           std::vector<std::string>* names,
                           std::vector<std::vector<int64_t>>* shapes) -> bool {
    size_t count = 0;
    OrtStatus* s = is_input ? api->SessionGetInputCount(session, &count)
                            : api->SessionGetOutputCount(session, &count);
    if (s != nullptr) {
      if (out_error != nullptr) *out_error = api->GetErrorMessage(s);
      api->ReleaseStatus(s);
      return false;
    }
    names->resize(count);
    shapes->resize(count);
    for (size_t i = 0; i < count; ++i) {
      char* raw_name = nullptr;
      s = is_input ? api->SessionGetInputName(session, i, alloc, &raw_name)
                   : api->SessionGetOutputName(session, i, alloc, &raw_name);
      if (s != nullptr) {
        if (out_error != nullptr) *out_error = api->GetErrorMessage(s);
        api->ReleaseStatus(s);
        return false;
      }
      (*names)[i] = raw_name ? std::string(raw_name) : std::string();
      if (raw_name != nullptr) {
        OrtStatus* fs = api->AllocatorFree(alloc, raw_name);
        if (fs != nullptr) api->ReleaseStatus(fs);
      }

      OrtTypeInfo* tinfo = nullptr;
      s = is_input ? api->SessionGetInputTypeInfo(session, i, &tinfo)
                   : api->SessionGetOutputTypeInfo(session, i, &tinfo);
      if (s != nullptr) {
        if (out_error != nullptr) *out_error = api->GetErrorMessage(s);
        api->ReleaseStatus(s);
        return false;
      }
      const OrtTensorTypeAndShapeInfo* sinfo = nullptr;
      s = api->CastTypeInfoToTensorInfo(tinfo, &sinfo);
      if (s == nullptr && sinfo != nullptr) {
        size_t ndims = 0;
        OrtStatus* ds = api->GetDimensionsCount(sinfo, &ndims);
        if (ds == nullptr) {
          (*shapes)[i].resize(ndims, 1);
          if (ndims > 0) {
            OrtStatus* gs = api->GetDimensions(sinfo, (*shapes)[i].data(), ndims);
            if (gs != nullptr) api->ReleaseStatus(gs);
          }
        } else {
          api->ReleaseStatus(ds);
        }
      } else if (s != nullptr) {
        api->ReleaseStatus(s);
      }
      api->ReleaseTypeInfo(tinfo);
    }
    return true;
  };

  std::vector<std::string> in_names, out_names;
  std::vector<std::vector<int64_t>> in_shapes, out_shapes;
  if (!query_tensors(true, &in_names, &in_shapes) ||
      !query_tensors(false, &out_names, &out_shapes)) {
    api->ReleaseSession(session);
    return nullptr;
  }

  return std::make_unique<OnnxNativeSession>(
      api,
      mem_info,
      session,
      std::move(in_names),
      std::move(in_shapes),
      std::move(out_names),
      std::move(out_shapes));
}

std::unique_ptr<RtInferenceSession> OpenRknnSession(
    const RknnOpenOptions& opts,
    std::string* out_error) {
  RknnSymbolTable* syms = nullptr;
  if (!EnsureRknnLoaded(opts.library_path, &syms, out_error)) {
    return nullptr;
  }

  std::ifstream ifs(opts.model_path, std::ios::binary | std::ios::ate);
  if (!ifs) {
    if (out_error != nullptr) {
      *out_error = "cannot open RKNN model file: " + opts.model_path;
    }
    return nullptr;
  }
  const auto file_size = ifs.tellg();
  if (file_size <= 0) {
    if (out_error != nullptr) {
      *out_error = "empty RKNN model file: " + opts.model_path;
    }
    return nullptr;
  }
  std::vector<uint8_t> model_bytes(static_cast<size_t>(file_size));
  ifs.seekg(0, std::ios::beg);
  if (!ifs.read(reinterpret_cast<char*>(model_bytes.data()), file_size)) {
    if (out_error != nullptr) {
      *out_error = "failed reading RKNN model file: " + opts.model_path;
    }
    return nullptr;
  }

  RknnCtx ctx = 0;
  // Pass model bytes in memory (`size > 0`) for compatibility across all
  // Rockchip librknnrt versions (some versions reject file-path `size == 0`).
  int rc = syms->init(
      &ctx,
      model_bytes.data(),
      static_cast<uint32_t>(model_bytes.size()),
      0,
      nullptr);
  if (rc != 0) {
    if (out_error != nullptr) {
      *out_error = "rknn_init failed code=" + std::to_string(rc);
    }
    return nullptr;
  }

  if (opts.core_mask > 0 && syms->set_core_mask != nullptr) {
    (void)syms->set_core_mask(ctx, opts.core_mask);
  }

  RknnIoNum io_num{};
  rc = syms->query(ctx, 0 /* RKNN_QUERY_IN_OUT_NUM */, &io_num, sizeof(io_num));
  if (rc != 0) {
    if (out_error != nullptr) {
      *out_error = "rknn_query(IN_OUT_NUM) failed code=" + std::to_string(rc);
    }
    (void)syms->destroy(ctx);
    return nullptr;
  }

  std::vector<std::string> in_names(io_num.n_input);
  std::vector<std::vector<int64_t>> in_shapes(io_num.n_input);
  std::vector<int> in_fmts(io_num.n_input, 0);
  for (uint32_t i = 0; i < io_num.n_input; ++i) {
    RknnTensorAttr attr{};
    attr.index = i;
    rc = syms->query(ctx, 1 /* RKNN_QUERY_INPUT_ATTR */, &attr, sizeof(attr));
    if (rc != 0) {
      if (out_error != nullptr) {
        *out_error = "rknn_query(INPUT_ATTR) failed code=" + std::to_string(rc);
      }
      (void)syms->destroy(ctx);
      return nullptr;
    }
    attr.name[sizeof(attr.name) - 1] = '\0';
    in_names[i] = attr.name;
    in_fmts[i] = attr.fmt;
    in_shapes[i].resize(attr.n_dims);
    for (uint32_t d = 0; d < attr.n_dims; ++d) {
      in_shapes[i][d] = static_cast<int64_t>(attr.dims[d]);
    }
  }

  std::vector<std::string> out_names(io_num.n_output);
  std::vector<std::vector<int64_t>> out_shapes(io_num.n_output);
  for (uint32_t i = 0; i < io_num.n_output; ++i) {
    RknnTensorAttr attr{};
    attr.index = i;
    rc = syms->query(ctx, 2 /* RKNN_QUERY_OUTPUT_ATTR */, &attr, sizeof(attr));
    if (rc != 0) {
      if (out_error != nullptr) {
        *out_error = "rknn_query(OUTPUT_ATTR) failed code=" + std::to_string(rc);
      }
      (void)syms->destroy(ctx);
      return nullptr;
    }
    attr.name[sizeof(attr.name) - 1] = '\0';
    out_names[i] = attr.name;
    out_shapes[i].resize(attr.n_dims);
    for (uint32_t d = 0; d < attr.n_dims; ++d) {
      out_shapes[i][d] = static_cast<int64_t>(attr.dims[d]);
    }
  }

  return std::make_unique<RknnNativeSession>(
      syms,
      ctx,
      std::move(in_names),
      std::move(in_shapes),
      std::move(in_fmts),
      std::move(out_names),
      std::move(out_shapes));
}

}  // namespace bxi_fast_io
