"""Functional tests for framework/inference core primitives and runtime routing."""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path
import sys
from types import SimpleNamespace
import warnings

import numpy as np
import pytest

from bxi_example_py_elf3.elf3.model import ELF3_BODY_JOINTS, ELF3_RESET_JOINTS
from bxi_example_py_elf3.framework import inference as inference_pkg
from bxi_example_py_elf3.framework.inference.api import InferenceFrame, PolicyOutput
from bxi_example_py_elf3.framework.inference.backends import (
    BackendFactory,
    CompositeBackend,
    InferenceBackend,
    create_onnx_output_sidecar,
)
from bxi_example_py_elf3.framework.inference.backends.base import BackendAvailability
from bxi_example_py_elf3.framework.inference.contract import (
    JointInputBinding,
    PolicyJointContract,
)
from bxi_example_py_elf3.framework.inference.history import HistoryBuffer
from bxi_example_py_elf3.framework.inference.model import (
    ModelArtifact,
    ModelSpec,
    OnnxArtifact,
    OpenVinoArtifact,
    RknnArtifact,
)
from bxi_example_py_elf3.framework.inference.policy import (
    InputBuilder,
    JointPolicy,
    OutputDecoder,
    Policy,
)
from bxi_example_py_elf3.framework.inference.runtime import (
    BackendRegistry,
    BackendUnavailableError,
    InferenceRuntime,
    RuntimeOptions,
    default_runtime,
)
from bxi_example_py_elf3.framework.joints import (
    JointLayout,
    JointStateBuffer,
    JointTargetBuffer,
)
from bxi_example_py_elf3.policies.joints import ELF3_ISAAC_JOINTS


class _DeterministicBackend(InferenceBackend):
    """Minimal computable backend implementing the real InferenceBackend contract."""

    def __init__(
        self,
        *,
        backend_name: str,
        input_shapes: Mapping[str, tuple[object, ...]],
        output_shapes: Mapping[str, tuple[object, ...]],
        compute,
        metadata: Mapping[str, str] | None = None,
        close_error: Exception | None = None,
    ) -> None:
        self.backend_name = backend_name
        self.input_names = tuple(input_shapes.keys())
        self.output_names = tuple(output_shapes.keys())
        self._input_shapes = dict(input_shapes)
        self._output_shapes = dict(output_shapes)
        self._compute = compute
        self._metadata = dict(metadata or {})
        self._close_error = close_error
        self.calls: list[dict[str, np.ndarray]] = []
        self.closed = False

    @property
    def metadata(self) -> Mapping[str, str]:
        return self._metadata

    def input_shape(self, name: str) -> tuple[object, ...]:
        return self._input_shapes[name]

    def output_shape(self, name: str) -> tuple[object, ...]:
        return self._output_shapes[name]

    def run(self, inputs: Mapping[str, np.ndarray]) -> Mapping[str, np.ndarray]:
        snapshot = {k: np.array(v, copy=True) for k, v in inputs.items()}
        self.calls.append(snapshot)
        return self._compute(snapshot)

    def close(self) -> None:
        self.closed = True
        if self._close_error is not None:
            raise self._close_error


class _BareBackend(InferenceBackend):
    """Subclass inheriting default metadata/shape/warmup/close implementations."""

    backend_name = "bare"
    input_names = ("obs",)
    output_names = ("actions",)

    def __init__(self) -> None:
        self.run_count = 0

    def run(self, inputs: Mapping[str, np.ndarray]) -> Mapping[str, np.ndarray]:
        self.run_count += 1
        return {"actions": np.asarray(inputs["obs"], dtype=np.float32) * 2.0}


class _StaticFactory(BackendFactory):
    def __init__(
        self,
        backend_name: str,
        *,
        available: bool = True,
        reason: str = "ready",
        install_hint: str | None = None,
        opener=None,
    ) -> None:
        self.backend_name = backend_name
        self._availability = BackendAvailability(available, reason, install_hint)
        self._opener = opener
        self.open_calls: list[tuple[ModelArtifact, ModelSpec]] = []

    def availability(self, artifact: ModelArtifact) -> BackendAvailability:
        del artifact
        return self._availability

    def open(self, artifact: ModelArtifact, spec: ModelSpec) -> InferenceBackend:
        self.open_calls.append((artifact, spec))
        if self._opener is not None:
            return self._opener(artifact, spec)
        return _DeterministicBackend(
            backend_name=self.backend_name,
            input_shapes={name: (1, 2) for name in spec.input_names},
            output_shapes={name: (1, 2) for name in spec.output_names},
            compute=lambda inp: {
                name: np.asarray(inp[spec.input_names[0]], dtype=np.float32) + 1.0
                for name in spec.output_names
            },
        )


class _RecordingLogger:
    def __init__(self) -> None:
        self.infos: list[str] = []
        self.warnings: list[str] = []

    def info(self, message: str) -> None:
        self.infos.append(message)

    def warning(self, message: str) -> None:
        self.warnings.append(message)


def _make_fake_onnx_model():
    """Construct a structured two-branch ONNX-like graph (obs->actions, time_step->joint_pos)."""

    def _dim(value=0, param=""):
        return SimpleNamespace(dim_value=value, dim_param=param)

    def _vi(name, dims):
        return SimpleNamespace(
            name=name,
            type=SimpleNamespace(
                tensor_type=SimpleNamespace(shape=SimpleNamespace(dim=dims))
            ),
        )

    graph = SimpleNamespace(
        input=[
            _vi("obs", [_dim(param="batch"), _dim(value=4)]),
            _vi("time_step", [_dim(value=1), _dim()]),
        ],
        output=[
            _vi("actions", [_dim(value=1), _dim(value=3)]),
            _vi("joint_pos", [_dim(value=1), _dim(value=3)]),
        ],
        node=[
            SimpleNamespace(input=["obs"], output=["h1"]),
            SimpleNamespace(input=["h1"], output=["actions"]),
            SimpleNamespace(input=["time_step"], output=["joint_pos"]),
        ],
    )
    return SimpleNamespace(
        metadata_props=[
            SimpleNamespace(key="version", value="2"),
            SimpleNamespace(key="model_type", value="test"),
        ],
        graph=graph,
    )


def test_package_exports_and_api_defaults() -> None:
    for symbol in (
        "HistoryBuffer",
        "InferenceFrame",
        "InferenceRuntime",
        "InputBuilder",
        "JointInputBinding",
        "JointPolicy",
        "ModelSpec",
        "Policy",
        "PolicyJointContract",
        "PolicyOutput",
        "RuntimeOptions",
        "default_runtime",
    ):
        assert hasattr(inference_pkg, symbol)

    layout = JointLayout(("j0", "j1"))
    state = JointStateBuffer(layout)
    frame = InferenceFrame(
        joints=state.view,
        quat_wxyz=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32),
        angular_velocity=np.zeros(3, dtype=np.float32),
    )
    assert frame.command is None
    assert frame.linear_acceleration is None
    assert frame.timestamp_ns == 0

    target = JointTargetBuffer(layout)
    out = PolicyOutput(joints=target.view)
    assert out.estimated_velocity is None
    assert out.completed is False


def test_joint_input_binding_identity_reordering_31dof_and_missing_joint() -> None:
    contract = PolicyJointContract(
        observation=ELF3_ISAAC_JOINTS,
        action=ELF3_ISAAC_JOINTS,
    )
    binding = JointInputBinding(contract)
    assert binding.joints.layout is ELF3_ISAAC_JOINTS

    # Same layout instance returns the exact source view without copying.
    same_buf = JointStateBuffer(ELF3_ISAAC_JOINTS)
    same_buf.position[:] = np.arange(29, dtype=np.float32)
    assert binding.bind(same_buf.view) is same_buf.view

    # Distinct JointLayout with identical joint order hits the identity fast-path.
    cloned_layout = JointLayout(ELF3_ISAAC_JOINTS.names, label="cloned-isaac")
    cloned_buf = JointStateBuffer(cloned_layout)
    cloned_buf.position[:] = np.linspace(0.0, 1.0, 29, dtype=np.float32)
    assert binding.bind(cloned_buf.view) is cloned_buf.view

    # 31-DOF robot layout (29 body + 2 head) remaps accurately into Isaac 29-DOF order.
    reset_buf = JointStateBuffer(ELF3_RESET_JOINTS)
    reset_buf.position[:] = np.arange(1, 32, dtype=np.float32)
    reset_buf.velocity[:] = -np.arange(1, 32, dtype=np.float32) * 0.5
    reset_buf.view.timestamp_ns = 987654321

    bound = binding.bind(reset_buf.view)
    assert bound is binding.joints
    assert bound.timestamp_ns == 987654321
    for dst_idx, name in enumerate(ELF3_ISAAC_JOINTS.names):
        src_idx = ELF3_RESET_JOINTS.index(name)
        assert bound.position[dst_idx] == pytest.approx(reset_buf.position[src_idx])
        assert bound.velocity[dst_idx] == pytest.approx(reset_buf.velocity[src_idx])

    # Subsequent bind with the same layout reuses compiled mapping and reflects updated values.
    reset_buf.position[ELF3_RESET_JOINTS.index("l_knee_y_joint")] = 42.5
    bound_again = binding.bind(reset_buf.view)
    assert bound_again.position[ELF3_ISAAC_JOINTS.index("l_knee_y_joint")] == pytest.approx(42.5)

    # Switching to 29-DOF body layout recompiles and remaps accurately.
    body_buf = JointStateBuffer(ELF3_BODY_JOINTS)
    body_buf.position[:] = np.arange(100, 129, dtype=np.float32)
    bound_body = binding.bind(body_buf.view)
    assert bound_body.position[ELF3_ISAAC_JOINTS.index("waist_y_joint")] == pytest.approx(100.0)

    # Source missing required joints raises ValueError.
    incomplete = JointStateBuffer(JointLayout(("waist_y_joint", "waist_x_joint")))
    with pytest.raises(ValueError):
        binding.bind(incomplete.view)


@pytest.mark.parametrize(
    ("length", "item_shape"),
    [
        (0, 3),
        (-2, 3),
        (3, ()),
        (3, (2, 0)),
        (3, (-1, 2)),
    ],
)
def test_history_buffer_rejects_invalid_constructor_args(length, item_shape) -> None:
    with pytest.raises(ValueError):
        HistoryBuffer(length, item_shape)


def test_history_buffer_ring_wraparound_preview_noncontiguous_and_validation() -> None:
    hist = HistoryBuffer(3, 2, dtype=np.float32)
    assert hist.size == 6
    assert hist.storage.shape == (3, 2)
    assert hist.initialized is False

    # Fill initializes all slots chronologically.
    hist.fill(np.array([1.0, 2.0], dtype=np.float32))
    assert hist.initialized is True
    out = np.empty(6, dtype=np.float32)
    hist.write_into(out)
    np.testing.assert_allclose(out, [1.0, 2.0, 1.0, 2.0, 1.0, 2.0])

    # Append past ring capacity (5 appends into length-3 ring) preserves exact oldest->newest order.
    for step in range(1, 6):
        hist.append(np.array([float(step * 10), float(step * 10 + 1)], dtype=np.float32))
    hist.write_into(out)
    np.testing.assert_allclose(out, [30.0, 31.0, 40.0, 41.0, 50.0, 51.0])

    # preview_append_into must not mutate ring storage or subsequent write_into output.
    before_storage = hist.storage.copy()
    preview = np.empty(6, dtype=np.float32)
    hist.preview_append_into(np.array([99.0, 100.0], dtype=np.float32), preview)
    np.testing.assert_allclose(preview, [40.0, 41.0, 50.0, 51.0, 99.0, 100.0])
    np.testing.assert_array_equal(hist.storage, before_storage)

    after = np.empty(6, dtype=np.float32)
    hist.write_into(after)
    np.testing.assert_allclose(after, out)

    # Non-contiguous view (transposed buffer) receives elements in place without silent copy loss.
    backing = np.zeros((2, 3), dtype=np.float32)
    non_contig = backing.T
    assert not non_contig.flags.c_contiguous
    hist.write_into(non_contig)
    np.testing.assert_allclose(non_contig.reshape(-1), [30.0, 31.0, 40.0, 41.0, 50.0, 51.0])

    # Custom __array__ provider exposing writable storage is supported.
    class _ArrayProvider:
        def __init__(self) -> None:
            self.buf = np.zeros(6, dtype=np.float32)

        def __array__(self, dtype=None):
            return self.buf if dtype is None else self.buf.astype(dtype)

    provider = _ArrayProvider()
    hist.write_into(provider)
    np.testing.assert_allclose(provider.buf, [30.0, 31.0, 40.0, 41.0, 50.0, 51.0])

    # Invalid output targets and invalid item shapes/dtypes raise crisp errors.
    with pytest.raises(TypeError, match="writable array storage"):
        hist.write_into([0.0] * 6)
    with pytest.raises(ValueError, match="elements"):
        hist.write_into(np.zeros(4, dtype=np.float32))
    with pytest.raises(TypeError, match="dtype"):
        hist.write_into(np.zeros(6, dtype=np.float64))
    with pytest.raises(ValueError, match="item shape"):
        hist.append(np.zeros(3, dtype=np.float32))
    with pytest.raises(TypeError, match="item dtype"):
        hist.append(np.zeros(2, dtype=np.float64))

    # Multi-dimensional item shape & clear reset behavior.
    hist2d = HistoryBuffer(2, (2, 2), dtype=np.float32)
    hist2d.append(np.array([[1.0, 2.0], [3.0, 4.0]], dtype=np.float32))
    hist2d.clear()
    assert hist2d.initialized is False
    out2d = np.ones((2, 2, 2), dtype=np.float32)
    hist2d.write_into(out2d)
    np.testing.assert_array_equal(out2d, np.zeros((2, 2, 2), dtype=np.float32))


def test_model_spec_validation_onnx_and_portable_onnx_with_graph_inspection(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    onnx_file = tmp_path / "policy.onnx"
    onnx_file.write_bytes(b"placeholder")

    with pytest.raises(ValueError, match="at least one artifact"):
        ModelSpec(artifacts=())
    with pytest.raises(ValueError, match="input names must be unique"):
        ModelSpec.onnx(onnx_file, input_names=("obs", "obs"))
    with pytest.raises(ValueError, match="output names must be unique"):
        ModelSpec.onnx(onnx_file, output_names=("actions", "actions"))

    single = ModelSpec.onnx(onnx_file, providers=("CPUExecutionProvider",))
    assert len(single.artifacts) == 1
    assert isinstance(single.artifacts[0], OnnxArtifact)
    assert single.artifacts[0].resolved_path == onnx_file.resolve()
    assert single.artifacts[0].providers == ("CPUExecutionProvider",)

    # Without onnx package installed, portable_onnx still builds RKNN -> OpenVINO -> ORT order.
    portable_no_onnx = ModelSpec.portable_onnx(
        tmp_path / "policy.bin",
        input_names=("obs", "time_step"),
        output_names=("actions", "joint_pos"),
        rknn_output_names=("actions",),
        rknn_target="rk3588",
        openvino_device="CPU",
    )
    assert tuple(a.backend for a in portable_no_onnx.artifacts) == (
        "rknn",
        "openvino",
        "onnxruntime",
    )
    rknn_art, ov_art, ort_art = portable_no_onnx.artifacts
    assert isinstance(rknn_art, RknnArtifact)
    assert isinstance(ov_art, OpenVinoArtifact)
    assert isinstance(ort_art, OnnxArtifact)
    assert rknn_art.path == tmp_path / "policy.rknn"
    assert rknn_art.conversion_output_names == ("actions",)
    assert rknn_art.runtime_input_names == ("obs", "time_step")
    assert ov_art.device == "CPU"

    with pytest.raises(ValueError, match="must not be empty"):
        ModelSpec.portable_onnx(onnx_file, rknn_output_names=())
    with pytest.raises(ValueError, match="outside the logical model contract"):
        ModelSpec.portable_onnx(
            onnx_file,
            output_names=("actions",),
            rknn_output_names=("actions", "ghost"),
        )

    # With a structured ONNX graph available, portable_onnx inspects shapes, metadata and
    # trims RKNN runtime_input_names to only the ancestor inputs of physical_rknn_outputs.
    fake_model = _make_fake_onnx_model()
    fake_onnx_mod = SimpleNamespace(load_model=lambda path, load_external_data=False: fake_model)
    monkeypatch.setitem(sys.modules, "onnx", fake_onnx_mod)
    monkeypatch.setattr(
        "bxi_example_py_elf3.framework.inference.model.importlib.util.find_spec",
        lambda name: object() if name == "onnx" else None,
    )

    inspected = ModelSpec.portable_onnx(
        onnx_file,
        input_names=(),
        output_names=(),
        rknn_path=tmp_path / "custom.rknn",
        rknn_output_names=("actions",),
    )
    assert inspected.input_names == ("obs", "time_step")
    assert inspected.output_names == ("actions", "joint_pos")
    rknn_inspected = inspected.artifacts[0]
    assert isinstance(rknn_inspected, RknnArtifact)
    assert rknn_inspected.path == tmp_path / "custom.rknn"
    assert rknn_inspected.runtime_input_names == ("obs",)
    assert rknn_inspected.input_shapes == (("obs", ("batch", 4)), ("time_step", (1, "?")))
    assert rknn_inspected.output_shapes == (("actions", (1, 3)),)
    assert dict(rknn_inspected.metadata) == {"version": "2", "model_type": "test"}


def test_base_backend_defaults_and_warmup() -> None:
    backend = _BareBackend()
    assert backend.metadata == {}
    with pytest.raises(NotImplementedError):
        backend.input_shape("obs")
    with pytest.raises(NotImplementedError):
        backend.output_shape("actions")

    inp = {"obs": np.array([[1.5, -2.0]], dtype=np.float32)}
    backend.warmup(inp, runs=0)
    backend.warmup(inp, runs=-3)
    assert backend.run_count == 0
    backend.warmup(inp, runs=3)
    assert backend.run_count == 3
    np.testing.assert_allclose(backend.run(inp)["actions"], [[3.0, -4.0]])
    backend.close()


def test_composite_backend_routing_validation_and_close_semantics(tmp_path: Path) -> None:
    spec = ModelSpec.onnx(
        tmp_path / "m.onnx",
        input_names=("obs", "time_step"),
        output_names=("actions", "joint_pos"),
    )

    primary = _DeterministicBackend(
        backend_name="rknn",
        input_shapes={"obs": (1, 3)},
        output_shapes={"actions": (1, 2)},
        metadata={"joint_names": "j0,j1"},
        compute=lambda inp: {"actions": inp["obs"][:, :2] * 3.0},
    )
    sidecar = _DeterministicBackend(
        backend_name="onnxruntime",
        input_shapes={"time_step": (1, 1)},
        output_shapes={"joint_pos": (1, 2)},
        compute=lambda inp: {"joint_pos": np.full((1, 2), float(inp["time_step"][0, 0]), dtype=np.float32)},
    )

    composite = CompositeBackend(primary, sidecar, spec)
    assert composite.backend_name == "rknn+onnxruntime-sidecar"
    assert composite.output_routes == {
        "actions": "rknn",
        "joint_pos": "onnxruntime-sidecar",
    }
    assert composite.metadata == {"joint_names": "j0,j1"}
    assert composite.input_shape("obs") == (1, 3)
    assert composite.input_shape("time_step") == (1, 1)
    assert composite.output_shape("actions") == (1, 2)
    assert composite.output_shape("joint_pos") == (1, 2)

    out = composite.run(
        {
            "obs": np.array([[1.0, -2.0, 5.0]], dtype=np.float32),
            "time_step": np.array([[7.0]], dtype=np.float32),
        }
    )
    np.testing.assert_allclose(out["actions"], [[3.0, -6.0]])
    np.testing.assert_allclose(out["joint_pos"], [[7.0, 7.0]])
    assert tuple(primary.calls[0].keys()) == ("obs",)
    assert tuple(sidecar.calls[0].keys()) == ("time_step",)

    # Missing primary or sidecar input raises clear ValueError.
    with pytest.raises(ValueError, match="missing rknn input"):
        composite.run({"time_step": np.array([[1.0]], dtype=np.float32)})
    with pytest.raises(ValueError, match="missing onnxruntime input"):
        composite.run({"obs": np.zeros((1, 3), dtype=np.float32)})

    # Contract mismatch checks: duplicate outputs, missing output, unexpected output.
    dup_sidecar = _DeterministicBackend(
        backend_name="onnxruntime",
        input_shapes={"obs": (1, 3)},
        output_shapes={"actions": (1, 2)},
        compute=lambda inp: {"actions": np.zeros((1, 2), dtype=np.float32)},
    )
    with pytest.raises(ValueError, match="duplicate outputs"):
        CompositeBackend(primary, dup_sidecar, spec)

    extra_sidecar = _DeterministicBackend(
        backend_name="onnxruntime",
        input_shapes={"time_step": (1, 1)},
        output_shapes={"other": (1, 2)},
        compute=lambda inp: {"other": np.zeros((1, 2), dtype=np.float32)},
    )
    with pytest.raises(ValueError, match="output contract mismatch"):
        CompositeBackend(primary, extra_sidecar, spec)

    # close() still closes sidecar even if primary.close() raises.
    failing_primary = _DeterministicBackend(
        backend_name="rknn",
        input_shapes={"obs": (1, 3)},
        output_shapes={"actions": (1, 2)},
        compute=lambda inp: {"actions": np.zeros((1, 2), dtype=np.float32)},
        close_error=RuntimeError("primary close failed"),
    )
    failing_composite = CompositeBackend(failing_primary, sidecar, spec)
    with pytest.raises(RuntimeError, match="primary close failed"):
        failing_composite.close()
    assert failing_primary.closed is True
    assert sidecar.closed is True


def test_create_onnx_output_sidecar_validation_missing_onnx_and_extraction(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    onnx_file = tmp_path / "dance.onnx"
    onnx_file.write_bytes(b"placeholder")

    with pytest.raises(ValueError, match="at least one output"):
        create_onnx_output_sidecar(onnx_file, ())

    # Real error path when onnx package is unavailable.
    monkeypatch.setitem(sys.modules, "onnx", None)
    with pytest.raises(RuntimeError, match="require the onnx package"):
        create_onnx_output_sidecar(onnx_file, ("joint_pos",))

    # End-to-end extraction wiring with a structured fake onnx package and fake OnnxBackend.
    fake_model = _make_fake_onnx_model()
    extracted_calls: list[tuple[list[str], list[str]]] = []

    class _FakeExtractor:
        def __init__(self, model) -> None:
            assert model is fake_model

        def extract_model(self, input_names, output_names):
            extracted_calls.append((list(input_names), list(output_names)))
            return SimpleNamespace(SerializeToString=lambda: b"serialized-submodel")

    fake_onnx = SimpleNamespace(
        load_model=lambda path, load_external_data=True: fake_model,
        utils=SimpleNamespace(Extractor=_FakeExtractor),
    )
    monkeypatch.setitem(sys.modules, "onnx", fake_onnx)

    captured_backend_args: dict[str, object] = {}

    def _fake_onnx_backend(artifact, spec, *, model_source=None):
        captured_backend_args["artifact"] = artifact
        captured_backend_args["spec"] = spec
        captured_backend_args["model_source"] = model_source
        return _DeterministicBackend(
            backend_name="onnxruntime",
            input_shapes={"time_step": (1, 1)},
            output_shapes={"joint_pos": (1, 3)},
            compute=lambda inp: {"joint_pos": np.ones((1, 3), dtype=np.float32)},
        )

    monkeypatch.setattr(
        "bxi_example_py_elf3.framework.inference.backends.composite.OnnxBackend",
        _fake_onnx_backend,
    )

    sidecar = create_onnx_output_sidecar(
        onnx_file,
        ("joint_pos",),
        providers=("CPUExecutionProvider",),
    )
    assert sidecar.backend_name == "onnxruntime"
    assert extracted_calls == [(["time_step"], ["joint_pos"])]
    assert captured_backend_args["model_source"] == b"serialized-submodel"
    assert captured_backend_args["spec"].input_names == ("time_step",)
    assert captured_backend_args["spec"].output_names == ("joint_pos",)
    assert captured_backend_args["artifact"].providers == ("CPUExecutionProvider",)


def test_runtime_registry_fallback_logging_warnings_and_errors(tmp_path: Path) -> None:
    f1 = _StaticFactory("onnxruntime")
    registry = BackendRegistry((f1,))
    assert registry.get("onnxruntime") is f1
    assert registry.get("missing") is None
    with pytest.raises(ValueError, match="already registered"):
        registry.register(_StaticFactory("onnxruntime"))

    onnx_file = tmp_path / "walk.onnx"
    rknn_file = tmp_path / "walk.rknn"
    spec = ModelSpec(
        artifacts=(
            RknnArtifact(rknn_file, source_onnx=onnx_file),
            OpenVinoArtifact(onnx_file),
            OnnxArtifact(onnx_file),
        ),
        input_names=("obs",),
        output_names=("actions",),
    )

    # RKNN unavailable (with install hint), OpenVINO fails during open, ORT succeeds.
    def _boom(_artifact, _spec):
        raise RuntimeError("ov compile crashed")

    rt_factories = BackendRegistry(
        (
            _StaticFactory(
                "rknn",
                available=False,
                reason="no NPU",
                install_hint="pip install rknn-toolkit-lite2",
            ),
            _StaticFactory("openvino", available=True, opener=_boom),
            _StaticFactory("onnxruntime", available=True),
        )
    )
    logger = _RecordingLogger()
    runtime = InferenceRuntime(
        registry=rt_factories,
        options=RuntimeOptions(backend="auto", warn_on_fallback=True),
        logger=logger,
    )

    selected = runtime.open_backend(spec)
    assert selected.backend_name == "onnxruntime"
    assert len(logger.warnings) == 1
    assert "no NPU" in logger.warnings[0]
    assert "pip install rknn-toolkit-lite2" in logger.warnings[0]
    assert "ov compile crashed" in logger.warnings[0]

    # Same fallback reason for the same model is deduplicated.
    selected_again = runtime.open_backend(spec)
    assert selected_again.backend_name == "onnxruntime"
    assert len(logger.warnings) == 1

    # Explicit backend request bypasses earlier artifacts and logs info instead of fallback warning.
    explicit = runtime.open_backend(spec, backend="onnxruntime")
    assert explicit.backend_name == "onnxruntime"
    assert len(logger.infos) == 1
    assert "requested=onnxruntime" in logger.infos[0]

    # Without logger, fallback emits Python RuntimeWarning.
    runtime_no_logger = InferenceRuntime(
        registry=rt_factories,
        options=RuntimeOptions(backend="auto", warn_on_fallback=True),
    )
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        runtime_no_logger.open_backend(spec)
    assert len(caught) == 1
    assert issubclass(caught[0].category, RuntimeWarning)

    # set_logger attaches host logger and warn_on_fallback=False emits info instead of warning.
    runtime_quiet = InferenceRuntime(
        registry=rt_factories,
        options=RuntimeOptions(backend="auto", warn_on_fallback=False),
    )
    quiet_logger = _RecordingLogger()
    runtime_quiet.set_logger(quiet_logger)
    runtime_quiet.open_backend(spec)
    assert len(quiet_logger.warnings) == 0
    assert len(quiet_logger.infos) == 1

    # Unregistered backend + explicit unknown backend + all failing raise BackendUnavailableError.
    with pytest.raises(BackendUnavailableError, match="no artifact matches"):
        runtime.open_backend(spec, backend="tensorrt")

    empty_runtime = InferenceRuntime(registry=BackendRegistry())
    with pytest.raises(BackendUnavailableError, match="backend is not registered"):
        empty_runtime.open_backend(ModelSpec.onnx(onnx_file))

    failing_only = InferenceRuntime(
        registry=BackendRegistry((_StaticFactory("onnxruntime", opener=_boom),))
    )
    with pytest.raises(BackendUnavailableError, match="ov compile crashed") as exc_info:
        failing_only.open_backend(ModelSpec.onnx(onnx_file))
    assert isinstance(exc_info.value.__cause__, RuntimeError)

    # Explicit open on .onnx-only spec and .rknn-only spec verifies model path resolution in logs.
    onnx_only_logger = _RecordingLogger()
    onnx_only_rt = InferenceRuntime(
        registry=BackendRegistry((_StaticFactory("onnxruntime"), _StaticFactory("rknn"))),
        logger=onnx_only_logger,
    )
    onnx_only_rt.open_backend(ModelSpec.onnx(onnx_file))
    assert str(onnx_file.resolve()) in onnx_only_logger.infos[-1]

    rknn_only_spec = ModelSpec(artifacts=(RknnArtifact(rknn_file),))
    rknn_selected = onnx_only_rt.open_backend(rknn_only_spec)
    assert rknn_selected.backend_name == "rknn"
    assert str(rknn_file.resolve()) in onnx_only_logger.infos[-1]

    # default_runtime returns a stable singleton.
    assert default_runtime() is default_runtime()


def test_runtime_rknn_partial_output_composite_and_error_cleanup(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    onnx_file = tmp_path / "dance_v2.onnx"
    rknn_file = tmp_path / "dance_v2.rknn"
    onnx_file.write_bytes(b"placeholder")

    created_primaries: list[_DeterministicBackend] = []

    def _open_rknn(_artifact, sub_spec: ModelSpec):
        primary = _DeterministicBackend(
            backend_name="rknn",
            input_shapes={name: (1, 2) for name in sub_spec.input_names},
            output_shapes={name: (1, 2) for name in sub_spec.output_names},
            compute=lambda inp: {"actions": inp["obs"] * 4.0},
        )
        created_primaries.append(primary)
        return primary

    seen_providers: list[object] = []

    def _fake_sidecar(source, missing_outputs, *, providers=None):
        assert source == onnx_file.resolve()
        assert missing_outputs == ("joint_pos",)
        seen_providers.append(providers)
        return _DeterministicBackend(
            backend_name="onnxruntime",
            input_shapes={"time_step": (1, 1)},
            output_shapes={"joint_pos": (1, 2)},
            compute=lambda inp: {
                "joint_pos": np.full((1, 2), float(inp["time_step"][0, 0]), dtype=np.float32)
            },
        )

    monkeypatch.setattr(
        "bxi_example_py_elf3.framework.inference.runtime.create_onnx_output_sidecar",
        _fake_sidecar,
    )

    spec = ModelSpec(
        artifacts=(
            RknnArtifact(
                rknn_file,
                source_onnx=onnx_file,
                conversion_output_names=("actions",),
                runtime_input_names=("obs",),
            ),
            OnnxArtifact(onnx_file, providers=("CPUExecutionProvider",)),
        ),
        input_names=("obs", "time_step"),
        output_names=("actions", "joint_pos"),
    )

    logger = _RecordingLogger()
    runtime = InferenceRuntime(
        registry=BackendRegistry(
            (
                _StaticFactory("rknn", opener=_open_rknn),
                _StaticFactory("onnxruntime"),
            )
        ),
        logger=logger,
    )
    backend = runtime.open_backend(spec)
    assert isinstance(backend, CompositeBackend)
    assert seen_providers == [("CPUExecutionProvider",)]
    assert any("output_routes={actions:rknn, joint_pos:onnxruntime-sidecar}" in m for m in logger.infos)

    result = backend.run(
        {
            "obs": np.array([[0.5, -1.0]], dtype=np.float32),
            "time_step": np.array([[3.0]], dtype=np.float32),
        }
    )
    np.testing.assert_allclose(result["actions"], [[2.0, -4.0]])
    np.testing.assert_allclose(result["joint_pos"], [[3.0, 3.0]])

    # Partial RKNN spec without a matching OnnxArtifact passes providers=None to sidecar.
    spec_without_onnx_art = ModelSpec(
        artifacts=(
            RknnArtifact(
                rknn_file,
                source_onnx=onnx_file,
                conversion_output_names=("actions",),
                runtime_input_names=("obs",),
            ),
        ),
        input_names=("obs", "time_step"),
        output_names=("actions", "joint_pos"),
    )
    seen_providers.clear()
    composite_default_providers = runtime.open_backend(spec_without_onnx_art)
    assert isinstance(composite_default_providers, CompositeBackend)
    assert seen_providers == [None]

    # If sidecar creation fails, primary must be closed cleanly and runtime falls back to ORT.
    def _sidecar_fails(source, missing_outputs, *, providers=None):
        raise RuntimeError("sidecar extract failed")

    monkeypatch.setattr(
        "bxi_example_py_elf3.framework.inference.runtime.create_onnx_output_sidecar",
        _sidecar_fails,
    )
    created_primaries.clear()
    fallback_backend = runtime.open_backend(spec)
    assert fallback_backend.backend_name == "onnxruntime"
    assert len(created_primaries) == 1
    assert created_primaries[0].closed is True

    # Invalid RKNN partial-output configurations raise clear errors when rknn is explicitly requested.
    bad_unexpected = ModelSpec(
        artifacts=(RknnArtifact(rknn_file, conversion_output_names=("unknown",)),),
        input_names=("obs",),
        output_names=("actions",),
    )
    with pytest.raises(BackendUnavailableError, match="outside the logical model contract"):
        runtime.open_backend(bad_unexpected, backend="rknn")

    bad_no_source = ModelSpec(
        artifacts=(RknnArtifact(rknn_file, conversion_output_names=("actions",)),),
        input_names=("obs",),
        output_names=("actions", "joint_pos"),
    )
    with pytest.raises(BackendUnavailableError, match="requires source_onnx"):
        runtime.open_backend(bad_no_source, backend="rknn")

    no_ort_runtime = InferenceRuntime(
        registry=BackendRegistry((_StaticFactory("rknn", opener=_open_rknn),))
    )
    with pytest.raises(BackendUnavailableError, match="requires the onnxruntime backend"):
        no_ort_runtime.open_backend(spec, backend="rknn")


def test_joint_policy_base_and_composed_policy_template(tmp_path: Path) -> None:
    layout_ab = JointLayout(("a", "b"))
    layout_ba = JointLayout(("b", "a"))

    class _MissingContract(JointPolicy):
        pass

    with pytest.raises(TypeError, match="PolicyJointContract"):
        _MissingContract()

    class _SimpleJointPolicy(JointPolicy):
        joint_contract = PolicyJointContract(observation=layout_ab, action=layout_ab)

    jp = _SimpleJointPolicy()
    src = JointStateBuffer(layout_ba)
    src.position[:] = [2.0, 5.0]
    src.velocity[:] = [-1.0, 3.0]
    frame = InferenceFrame(
        joints=src.view,
        quat_wxyz=np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32),
        angular_velocity=np.zeros(3, dtype=np.float32),
    )
    bound = jp.bind_joints(frame)
    np.testing.assert_allclose(bound.position, [5.0, 2.0])

    with pytest.raises(ValueError, match="both be provided or both omitted"):
        jp.publish_output(np.array([1.0, 2.0], dtype=np.float32), kp=np.array([10.0, 20.0], dtype=np.float32))

    est = np.array([0.5, 0.0, 0.0], dtype=np.float32)
    out = jp.publish_output(
        np.array([1.0, 2.0], dtype=np.float32),
        np.array([10.0, 20.0], dtype=np.float32),
        np.array([1.0, 2.0], dtype=np.float32),
        estimated_velocity=est,
        completed=True,
    )
    assert out is jp.output
    assert out.completed is True
    np.testing.assert_allclose(out.estimated_velocity, [0.5, 0.0, 0.0])
    np.testing.assert_allclose(out.joints.kp, [10.0, 20.0])

    # Position-only update retains previous kp/kd.
    jp.publish_output(np.array([3.0, 4.0], dtype=np.float32))
    np.testing.assert_allclose(jp.output.joints.position, [3.0, 4.0])
    np.testing.assert_allclose(jp.output.joints.kp, [10.0, 20.0])
    jp.reset()

    # Composed Policy template: InputBuilder -> Backend -> OutputDecoder.
    class _LinearInputBuilder(InputBuilder):
        def __init__(self, contract: PolicyJointContract) -> None:
            self._contract = contract
            self._obs = np.zeros((1, 2), dtype=np.float32)
            self._inputs = {"obs": self._obs}
            self.resets = 0
            self.step_count = 0

        @property
        def joint_contract(self) -> PolicyJointContract:
            return self._contract

        @property
        def inputs(self) -> Mapping[str, np.ndarray]:
            return self._inputs

        def reset(self, frame: InferenceFrame, joints) -> None:
            del frame, joints
            self.resets += 1
            self.step_count = 0

        def build_into(self, frame: InferenceFrame, joints, dt: float, *, advance: bool) -> None:
            del frame
            if advance:
                self.step_count += 1
            self._obs[0] = joints.position + float(self.step_count) * dt

    class _LinearOutputDecoder(OutputDecoder):
        def __init__(self, layout: JointLayout) -> None:
            self._buffer = JointTargetBuffer(layout)
            self._buffer.update(
                np.zeros(layout.dof_num, dtype=np.float32),
                np.full(layout.dof_num, 50.0, dtype=np.float32),
                np.full(layout.dof_num, 5.0, dtype=np.float32),
            )
            self._output = PolicyOutput(joints=self._buffer.view)
            self.resets = 0

        @property
        def output(self) -> PolicyOutput:
            return self._output

        def reset(self) -> None:
            self.resets += 1
            self._buffer.update_position(np.zeros(2, dtype=np.float32))

        def decode_into(self, outputs: Mapping[str, np.ndarray]) -> None:
            self._buffer.update_position(np.asarray(outputs["actions"]).reshape(-1) * 0.5)

    opened_backends: list[_DeterministicBackend] = []

    def _opener(_art, _spec):
        be = _DeterministicBackend(
            backend_name="onnxruntime",
            input_shapes={"obs": (1, 2)},
            output_shapes={"actions": (1, 2)},
            compute=lambda inp: {"actions": inp["obs"] * 4.0},
        )
        opened_backends.append(be)
        return be

    rt = InferenceRuntime(
        registry=BackendRegistry((_StaticFactory("onnxruntime", opener=_opener),)),
        options=RuntimeOptions(warmup_runs=2),
    )
    spec = ModelSpec.onnx(tmp_path / "p.onnx")
    contract = PolicyJointContract(observation=layout_ab, action=layout_ab)

    # Action layout mismatch between builder and decoder raises ValueError.
    with pytest.raises(ValueError, match="does not match policy action contract"):
        Policy(
            spec,
            _LinearInputBuilder(contract),
            _LinearOutputDecoder(layout_ba),
            name="bad",
            runtime=rt,
        )

    builder = _LinearInputBuilder(contract)
    decoder = _LinearOutputDecoder(layout_ab)
    policy = Policy(spec, builder, decoder, name="linear", runtime=rt)

    # prepare() runs reset, builds with advance=False, runs warmup_runs=2 times, and decodes.
    policy.prepare(frame)
    assert builder.resets == 1
    assert decoder.resets == 1
    assert builder.step_count == 0
    assert len(opened_backends[-1].calls) == 2
    # bound position=[5, 2] -> backend *4 -> [20, 8] -> decoder *0.5 -> [10, 4]
    np.testing.assert_allclose(policy.output.joints.position, [10.0, 4.0])

    # step(advance=False) does not advance builder state.
    preview_out = policy.step(frame, dt=0.5, advance=False)
    assert preview_out is policy.output
    assert builder.step_count == 0
    np.testing.assert_allclose(preview_out.joints.position, [10.0, 4.0])

    # step(advance=True) advances builder state: pos=[5, 2] + 0.5 = [5.5, 2.5] -> *4 *0.5 = [11, 5].
    step_out = policy.step(frame, dt=0.5, advance=True)
    assert builder.step_count == 1
    np.testing.assert_allclose(step_out.joints.position, [11.0, 5.0])

    policy.close()
    assert opened_backends[-1].closed is True
