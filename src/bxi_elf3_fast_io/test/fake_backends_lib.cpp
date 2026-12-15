// Test-only shared library exporting both ONNX Runtime C API (`OrtGetApiBase`)
// and Rockchip RKNN C API (`rknn_init`, `rknn_query`, `rknn_inputs_set`,
// `rknn_run`, `rknn_outputs_get`, `rknn_outputs_release`, `rknn_destroy`).
//
// Reads a plain-text spec file with lines:
//   IN <name> <d0> [d1 ...]
//   OUT <name> <d0> [d1 ...]
// and evaluates a position-sensitive deterministic projection on every tensor
// element so any observation layout, ring-history, quaternion math, or cursor
// mismatch is immediately caught.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#ifdef _WIN32
#define FAKE_API_EXPORT __declspec(dllexport)
#define FAKE_ORT_CALL __stdcall
using FakeOrtChar = wchar_t;
#else
#define FAKE_API_EXPORT __attribute__((visibility("default")))
#define FAKE_ORT_CALL
using FakeOrtChar = char;
#endif

namespace {

struct TensorDesc {
  std::string name;
  std::vector<int64_t> dims;
  size_t num_elems = 1;
};

struct FakeModelSpec {
  std::vector<TensorDesc> inputs;
  std::vector<TensorDesc> outputs;
};

bool ParseModelSpecStream(std::istream& is, FakeModelSpec* out) {
  out->inputs.clear();
  out->outputs.clear();
  std::string line;
  while (std::getline(is, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream iss(line);
    std::string tag;
    TensorDesc td;
    if (!(iss >> tag >> td.name)) continue;
    int64_t dim = 0;
    td.num_elems = 1;
    while (iss >> dim) {
      td.dims.push_back(dim);
      if (dim > 0) {
        td.num_elems *= static_cast<size_t>(dim);
      }
    }
    if (td.dims.empty()) {
      td.dims.push_back(1);
    }
    if (tag == "IN") {
      out->inputs.push_back(std::move(td));
    } else if (tag == "OUT") {
      out->outputs.push_back(std::move(td));
    }
  }
  return !out->inputs.empty() && !out->outputs.empty();
}

void EvaluateDeterministicProjection(
    const std::vector<const float*>& in_ptrs,
    const std::vector<size_t>& in_lens,
    const std::vector<float*>& out_ptrs,
    const std::vector<size_t>& out_lens) {
  for (size_t m = 0; m < out_ptrs.size(); ++m) {
    float* dst = out_ptrs[m];
    const size_t out_n = out_lens[m];
    for (size_t j = 0; j < out_n; ++j) {
      double acc = 0.0;
      for (size_t i = 0; i < in_ptrs.size(); ++i) {
        const float* src = in_ptrs[i];
        const size_t in_n = in_lens[i];
        for (size_t k = 0; k < in_n; ++k) {
          const double angle =
              0.13 * static_cast<double>(k + 1) +
              0.07 * static_cast<double>(j + 1) +
              0.31 * static_cast<double>(m + i);
          acc += static_cast<double>(src[k]) * std::sin(angle);
        }
      }
      dst[j] = static_cast<float>(0.02 * acc);
    }
  }
}

// ======================= Fake ONNX Runtime C API v10+ ========================

struct OrtEnv {
  int dummy = 1;
};
struct OrtStatus {
  std::string msg;
};
struct OrtMemoryInfo {
  int dummy = 2;
};
struct OrtSessionOptions {
  int intra_threads = 1;
  int inter_threads = 1;
};
struct OrtSession {
  FakeModelSpec spec;
};
struct OrtValue {
  float* data = nullptr;
  size_t num_elems = 0;
};
struct OrtRunOptions;
struct OrtTensorTypeAndShapeInfo {
  std::vector<int64_t> dims;
};
struct OrtTypeInfo {
  OrtTensorTypeAndShapeInfo tensor_info;
};
struct OrtAllocator {
  uint32_t version = 10;
  void*(FAKE_ORT_CALL* Alloc)(OrtAllocator*, size_t) = nullptr;
  void(FAKE_ORT_CALL* Free)(OrtAllocator*, void*) = nullptr;
  const OrtMemoryInfo*(FAKE_ORT_CALL* Info)(const OrtAllocator*) = nullptr;
};

OrtAllocator g_default_alloc;

const char* FAKE_ORT_CALL FakeGetErrorMessage(const OrtStatus* st) noexcept {
  return st ? st->msg.c_str() : "";
}

OrtStatus* MakeErr(const char* msg) {
  auto* st = new OrtStatus();
  st->msg = msg ? msg : "error";
  return st;
}

OrtStatus* FAKE_ORT_CALL FakeCreateEnv(int, const char*, OrtEnv** out) noexcept {
  *out = new OrtEnv();
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeCreateCpuMemoryInfo(int, int, OrtMemoryInfo** out) noexcept {
  *out = new OrtMemoryInfo();
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeCreateSessionOptions(OrtSessionOptions** out) noexcept {
  *out = new OrtSessionOptions();
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeSetSessionOptInt(OrtSessionOptions*, int) noexcept {
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeAddSessionConfigEntry(
    OrtSessionOptions*, const char*, const char*) noexcept {
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeCreateSession(
    const OrtEnv*,
    const FakeOrtChar* model_path,
    const OrtSessionOptions*,
    OrtSession** out) noexcept {
  if (model_path == nullptr) return MakeErr("null model_path");
#ifdef _WIN32
  std::wstring ws(model_path);
  std::string path(ws.begin(), ws.end());
#else
  std::string path(model_path);
#endif
  std::ifstream ifs(path);
  if (!ifs) return MakeErr("cannot open fake ORT spec file");
  auto* sess = new OrtSession();
  if (!ParseModelSpecStream(ifs, &sess->spec)) {
    delete sess;
    return MakeErr("invalid fake ORT spec");
  }
  *out = sess;
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeGetAllocator(OrtAllocator** out) noexcept {
  *out = &g_default_alloc;
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeAllocatorFree(OrtAllocator*, void* p) noexcept {
  std::free(p);
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeSessionGetInputCount(const OrtSession* s, size_t* out) noexcept {
  *out = s->spec.inputs.size();
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeSessionGetOutputCount(const OrtSession* s, size_t* out) noexcept {
  *out = s->spec.outputs.size();
  return nullptr;
}

char* DupStr(const std::string& str) {
  char* p = static_cast<char*>(std::malloc(str.size() + 1));
  std::memcpy(p, str.c_str(), str.size() + 1);
  return p;
}

OrtStatus* FAKE_ORT_CALL FakeSessionGetInputName(
    const OrtSession* s, size_t idx, OrtAllocator*, char** out) noexcept {
  if (idx >= s->spec.inputs.size()) return MakeErr("input idx OOB");
  *out = DupStr(s->spec.inputs[idx].name);
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeSessionGetOutputName(
    const OrtSession* s, size_t idx, OrtAllocator*, char** out) noexcept {
  if (idx >= s->spec.outputs.size()) return MakeErr("output idx OOB");
  *out = DupStr(s->spec.outputs[idx].name);
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeSessionGetInputTypeInfo(
    const OrtSession* s, size_t idx, OrtTypeInfo** out) noexcept {
  if (idx >= s->spec.inputs.size()) return MakeErr("input idx OOB");
  auto* ti = new OrtTypeInfo();
  ti->tensor_info.dims = s->spec.inputs[idx].dims;
  *out = ti;
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeSessionGetOutputTypeInfo(
    const OrtSession* s, size_t idx, OrtTypeInfo** out) noexcept {
  if (idx >= s->spec.outputs.size()) return MakeErr("output idx OOB");
  auto* ti = new OrtTypeInfo();
  ti->tensor_info.dims = s->spec.outputs[idx].dims;
  *out = ti;
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeCastTypeInfoToTensorInfo(
    const OrtTypeInfo* ti, const OrtTensorTypeAndShapeInfo** out) noexcept {
  *out = &ti->tensor_info;
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeGetTensorElementType(
    const OrtTensorTypeAndShapeInfo*, int* out) noexcept {
  *out = 1;  // FLOAT
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeGetDimensionsCount(
    const OrtTensorTypeAndShapeInfo* info, size_t* out) noexcept {
  *out = info->dims.size();
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeGetDimensions(
    const OrtTensorTypeAndShapeInfo* info, int64_t* vals, size_t len) noexcept {
  for (size_t i = 0; i < len && i < info->dims.size(); ++i) {
    vals[i] = info->dims[i];
  }
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeCreateTensorWithDataAsOrtValue(
    const OrtMemoryInfo*,
    void* p_data,
    size_t p_data_len,
    const int64_t*,
    size_t,
    int,
    OrtValue** out) noexcept {
  auto* v = new OrtValue();
  v->data = static_cast<float*>(p_data);
  v->num_elems = p_data_len / sizeof(float);
  *out = v;
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeGetTensorMutableData(OrtValue* v, void** out) noexcept {
  *out = v->data;
  return nullptr;
}

OrtStatus* FAKE_ORT_CALL FakeRun(
    OrtSession* s,
    const OrtRunOptions*,
    const char* const* in_names,
    const OrtValue* const* in_vals,
    size_t in_len,
    const char* const* out_names,
    size_t out_len,
    OrtValue** out_vals) noexcept {
  std::vector<const float*> ordered_in(s->spec.inputs.size(), nullptr);
  std::vector<size_t> ordered_in_len(s->spec.inputs.size(), 0);
  for (size_t i = 0; i < in_len; ++i) {
    for (size_t idx = 0; idx < s->spec.inputs.size(); ++idx) {
      if (s->spec.inputs[idx].name == in_names[i]) {
        ordered_in[idx] = in_vals[i]->data;
        ordered_in_len[idx] = in_vals[i]->num_elems;
      }
    }
  }
  for (const float* p : ordered_in) {
    if (p == nullptr) return MakeErr("missing required ORT input");
  }

  std::vector<float*> ordered_out(s->spec.outputs.size(), nullptr);
  std::vector<size_t> ordered_out_len(s->spec.outputs.size(), 0);
  for (size_t i = 0; i < out_len; ++i) {
    for (size_t idx = 0; idx < s->spec.outputs.size(); ++idx) {
      if (s->spec.outputs[idx].name == out_names[i]) {
        ordered_out[idx] = out_vals[i]->data;
        ordered_out_len[idx] = out_vals[i]->num_elems;
      }
    }
  }
  for (float* p : ordered_out) {
    if (p == nullptr) return MakeErr("missing required ORT output");
  }

  EvaluateDeterministicProjection(ordered_in, ordered_in_len, ordered_out, ordered_out_len);
  return nullptr;
}

void FAKE_ORT_CALL FakeReleaseEnv(OrtEnv* p) noexcept { delete p; }
void FAKE_ORT_CALL FakeReleaseStatus(OrtStatus* p) noexcept { delete p; }
void FAKE_ORT_CALL FakeReleaseMemoryInfo(OrtMemoryInfo* p) noexcept { delete p; }
void FAKE_ORT_CALL FakeReleaseSession(OrtSession* p) noexcept { delete p; }
void FAKE_ORT_CALL FakeReleaseValue(OrtValue* p) noexcept { delete p; }
void FAKE_ORT_CALL FakeReleaseRunOptions(OrtRunOptions*) noexcept {}
void FAKE_ORT_CALL FakeReleaseTypeInfo(OrtTypeInfo* p) noexcept { delete p; }
void FAKE_ORT_CALL FakeReleaseTensorInfo(OrtTensorTypeAndShapeInfo*) noexcept {}
void FAKE_ORT_CALL FakeReleaseSessionOptions(OrtSessionOptions* p) noexcept { delete p; }

struct FakeOrtApiTable {
  void* slots[131]{};
};

const FakeOrtApiTable& BuildOrtTable() {
  static FakeOrtApiTable t = []() {
    FakeOrtApiTable tbl{};
    tbl.slots[2] = reinterpret_cast<void*>(&FakeGetErrorMessage);
    tbl.slots[3] = reinterpret_cast<void*>(&FakeCreateEnv);
    tbl.slots[7] = reinterpret_cast<void*>(&FakeCreateSession);
    tbl.slots[9] = reinterpret_cast<void*>(&FakeRun);
    tbl.slots[10] = reinterpret_cast<void*>(&FakeCreateSessionOptions);
    tbl.slots[13] = reinterpret_cast<void*>(&FakeSetSessionOptInt);
    tbl.slots[23] = reinterpret_cast<void*>(&FakeSetSessionOptInt);
    tbl.slots[24] = reinterpret_cast<void*>(&FakeSetSessionOptInt);
    tbl.slots[25] = reinterpret_cast<void*>(&FakeSetSessionOptInt);
    tbl.slots[30] = reinterpret_cast<void*>(&FakeSessionGetInputCount);
    tbl.slots[31] = reinterpret_cast<void*>(&FakeSessionGetOutputCount);
    tbl.slots[33] = reinterpret_cast<void*>(&FakeSessionGetInputTypeInfo);
    tbl.slots[34] = reinterpret_cast<void*>(&FakeSessionGetOutputTypeInfo);
    tbl.slots[36] = reinterpret_cast<void*>(&FakeSessionGetInputName);
    tbl.slots[37] = reinterpret_cast<void*>(&FakeSessionGetOutputName);
    tbl.slots[49] = reinterpret_cast<void*>(&FakeCreateTensorWithDataAsOrtValue);
    tbl.slots[51] = reinterpret_cast<void*>(&FakeGetTensorMutableData);
    tbl.slots[55] = reinterpret_cast<void*>(&FakeCastTypeInfoToTensorInfo);
    tbl.slots[60] = reinterpret_cast<void*>(&FakeGetTensorElementType);
    tbl.slots[61] = reinterpret_cast<void*>(&FakeGetDimensionsCount);
    tbl.slots[62] = reinterpret_cast<void*>(&FakeGetDimensions);
    tbl.slots[69] = reinterpret_cast<void*>(&FakeCreateCpuMemoryInfo);
    tbl.slots[76] = reinterpret_cast<void*>(&FakeAllocatorFree);
    tbl.slots[78] = reinterpret_cast<void*>(&FakeGetAllocator);
    tbl.slots[92] = reinterpret_cast<void*>(&FakeReleaseEnv);
    tbl.slots[93] = reinterpret_cast<void*>(&FakeReleaseStatus);
    tbl.slots[94] = reinterpret_cast<void*>(&FakeReleaseMemoryInfo);
    tbl.slots[95] = reinterpret_cast<void*>(&FakeReleaseSession);
    tbl.slots[96] = reinterpret_cast<void*>(&FakeReleaseValue);
    tbl.slots[97] = reinterpret_cast<void*>(&FakeReleaseRunOptions);
    tbl.slots[98] = reinterpret_cast<void*>(&FakeReleaseTypeInfo);
    tbl.slots[99] = reinterpret_cast<void*>(&FakeReleaseTensorInfo);
    tbl.slots[100] = reinterpret_cast<void*>(&FakeReleaseSessionOptions);
    tbl.slots[130] = reinterpret_cast<void*>(&FakeAddSessionConfigEntry);
    return tbl;
  }();
  return t;
}

const void* FAKE_ORT_CALL FakeGetApi(uint32_t) noexcept {
  return &BuildOrtTable();
}

const char* FAKE_ORT_CALL FakeGetVersionString(void) noexcept {
  return "1.17.0-fake-bxi";
}

struct FakeOrtApiBase {
  const void*(FAKE_ORT_CALL* GetApi)(uint32_t) noexcept;
  const char*(FAKE_ORT_CALL* GetVersionString)(void) noexcept;
};

const FakeOrtApiBase g_ort_base{&FakeGetApi, &FakeGetVersionString};

// ============================ Fake RKNN C API ================================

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

struct FakeRknnInstance {
  FakeModelSpec spec;
  std::vector<std::vector<float>> staged_inputs;
  std::vector<std::vector<float>> computed_outputs;
  int core_mask = 0;
};

std::unordered_map<RknnCtx, FakeRknnInstance>& RknnRegistry() {
  static std::unordered_map<RknnCtx, FakeRknnInstance> reg;
  return reg;
}

RknnCtx g_next_rknn_ctx = 1000;

}  // namespace

extern "C" {

FAKE_API_EXPORT const void* FAKE_ORT_CALL OrtGetApiBase(void) noexcept {
  return &g_ort_base;
}

FAKE_API_EXPORT int rknn_init(
    RknnCtx* context, void* model, uint32_t size, uint32_t, void*) {
  if (context == nullptr || model == nullptr || size == 0) return -1;
  std::string text(static_cast<const char*>(model), size);
  std::istringstream iss(text);
  FakeRknnInstance inst;
  if (!ParseModelSpecStream(iss, &inst.spec)) return -2;
  inst.staged_inputs.resize(inst.spec.inputs.size());
  for (size_t i = 0; i < inst.spec.inputs.size(); ++i) {
    inst.staged_inputs[i].assign(inst.spec.inputs[i].num_elems, 0.0f);
  }
  inst.computed_outputs.resize(inst.spec.outputs.size());
  for (size_t i = 0; i < inst.spec.outputs.size(); ++i) {
    inst.computed_outputs[i].assign(inst.spec.outputs[i].num_elems, 0.0f);
  }
  const RknnCtx id = ++g_next_rknn_ctx;
  RknnRegistry()[id] = std::move(inst);
  *context = id;
  return 0;
}

FAKE_API_EXPORT int rknn_destroy(RknnCtx context) {
  RknnRegistry().erase(context);
  return 0;
}

FAKE_API_EXPORT int rknn_set_core_mask(RknnCtx context, int core_mask) {
  auto it = RknnRegistry().find(context);
  if (it == RknnRegistry().end()) return -1;
  it->second.core_mask = core_mask;
  return 0;
}

FAKE_API_EXPORT int rknn_query(RknnCtx context, int cmd, void* info, uint32_t size) {
  auto it = RknnRegistry().find(context);
  if (it == RknnRegistry().end() || info == nullptr) return -1;
  const auto& spec = it->second.spec;
  if (cmd == 0) {  // RKNN_QUERY_IN_OUT_NUM
    if (size < sizeof(RknnIoNum)) return -2;
    auto* io = static_cast<RknnIoNum*>(info);
    io->n_input = static_cast<uint32_t>(spec.inputs.size());
    io->n_output = static_cast<uint32_t>(spec.outputs.size());
    return 0;
  }
  if (cmd == 1 || cmd == 2) {  // INPUT_ATTR / OUTPUT_ATTR
    if (size < sizeof(RknnTensorAttr)) return -2;
    auto* attr = static_cast<RknnTensorAttr*>(info);
    const auto& vec = (cmd == 1) ? spec.inputs : spec.outputs;
    if (attr->index >= vec.size()) return -3;
    const auto& td = vec[attr->index];
    const uint32_t idx = attr->index;
    std::memset(attr, 0, sizeof(RknnTensorAttr));
    attr->index = idx;
    attr->n_dims = static_cast<uint32_t>(td.dims.size());
    for (size_t d = 0; d < td.dims.size() && d < 16; ++d) {
      attr->dims[d] = static_cast<uint32_t>(td.dims[d] > 0 ? td.dims[d] : 1);
    }
    std::snprintf(attr->name, sizeof(attr->name), "%s", td.name.c_str());
    attr->n_elems = static_cast<uint32_t>(td.num_elems);
    attr->size = static_cast<uint32_t>(td.num_elems * sizeof(float));
    attr->fmt = 0;
    attr->type = 0;
    return 0;
  }
  return -4;
}

FAKE_API_EXPORT int rknn_inputs_set(RknnCtx context, uint32_t n_inputs, RknnInput* inputs) {
  auto it = RknnRegistry().find(context);
  if (it == RknnRegistry().end() || inputs == nullptr) return -1;
  auto& inst = it->second;
  for (uint32_t i = 0; i < n_inputs; ++i) {
    const uint32_t idx = inputs[i].index;
    if (idx >= inst.staged_inputs.size()) return -2;
    const size_t expected_bytes = inst.staged_inputs[idx].size() * sizeof(float);
    if (inputs[i].size != expected_bytes || inputs[i].buf == nullptr) return -3;
    std::memcpy(inst.staged_inputs[idx].data(), inputs[i].buf, expected_bytes);
  }
  return 0;
}

FAKE_API_EXPORT int rknn_run(RknnCtx context, void*) {
  auto it = RknnRegistry().find(context);
  if (it == RknnRegistry().end()) return -1;
  auto& inst = it->second;
  std::vector<const float*> in_ptrs;
  std::vector<size_t> in_lens;
  for (const auto& v : inst.staged_inputs) {
    in_ptrs.push_back(v.data());
    in_lens.push_back(v.size());
  }
  std::vector<float*> out_ptrs;
  std::vector<size_t> out_lens;
  for (auto& v : inst.computed_outputs) {
    out_ptrs.push_back(v.data());
    out_lens.push_back(v.size());
  }
  EvaluateDeterministicProjection(in_ptrs, in_lens, out_ptrs, out_lens);
  return 0;
}

FAKE_API_EXPORT int rknn_outputs_get(
    RknnCtx context, uint32_t n_outputs, RknnOutput* outputs, void*) {
  auto it = RknnRegistry().find(context);
  if (it == RknnRegistry().end() || outputs == nullptr) return -1;
  const auto& inst = it->second;
  for (uint32_t i = 0; i < n_outputs; ++i) {
    const uint32_t idx = outputs[i].index;
    if (idx >= inst.computed_outputs.size()) return -2;
    const size_t bytes = inst.computed_outputs[idx].size() * sizeof(float);
    if (!outputs[i].is_prealloc || outputs[i].buf == nullptr || outputs[i].size < bytes) {
      return -3;
    }
    std::memcpy(outputs[i].buf, inst.computed_outputs[idx].data(), bytes);
  }
  return 0;
}

FAKE_API_EXPORT int rknn_outputs_release(RknnCtx, uint32_t, RknnOutput*) {
  return 0;
}

}  // extern "C"
