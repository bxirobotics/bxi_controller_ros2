"""Backend registration, automatic selection and shared performance policy."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
import functools
import os
from pathlib import Path
import platform
import time
from typing import Protocol
import warnings

from .backends import (
    BackendFactory,
    CompositeBackend,
    InferenceBackend,
    OnnxBackendFactory,
    OpenVinoBackendFactory,
    RknnBackendFactory,
    create_onnx_output_sidecar,
)
from .model import ModelSpec, OnnxArtifact, RknnArtifact


class BackendUnavailableError(RuntimeError):
    pass


@functools.lru_cache(maxsize=1)
def _is_rk3588_host() -> bool:
    """Detect Rockchip RK3588 / librknnrt host on aarch64 Linux."""
    if platform.system() != "Linux" or platform.machine().lower() not in {"aarch64", "arm64"}:
        return False
    for dt_path in ("/proc/device-tree/compatible", "/proc/device-tree/model", "/proc/cpuinfo"):
        try:
            raw = Path(dt_path).read_bytes().lower()
            if b"rk3588" in raw:
                return True
        except OSError:
            continue
    env_lib = os.environ.get("BXI_RKNN_LIB", "").strip()
    for lib_path in (env_lib, "/usr/lib/librknnrt.so", "/usr/lib/aarch64-linux-gnu/librknnrt.so"):
        if lib_path and Path(lib_path).is_file():
            return True
    return False


def rknn_enabled_by_env() -> bool:
    """Return True when RKNN is enabled explicitly or auto-detected on RK3588."""
    raw = os.environ.get("BXI_ENABLE_RKNN", "auto").strip().lower()
    if raw in {"1", "true", "yes", "on"}:
        return True
    if raw in {"0", "false", "no", "off"}:
        return False
    return _is_rk3588_host()


class _LoggerLike(Protocol):
    def info(self, message: str) -> None:
        ...

    def warning(self, message: str) -> None:
        ...


class BackendRegistry:
    def __init__(self, factories: Iterable[BackendFactory] = ()) -> None:
        self._factories: dict[str, BackendFactory] = {}
        for factory in factories:
            self.register(factory)

    def register(self, factory: BackendFactory) -> None:
        name = factory.backend_name
        if name in self._factories:
            raise ValueError(f"inference backend already registered: {name}")
        self._factories[name] = factory

    def get(self, name: str) -> BackendFactory | None:
        return self._factories.get(name)


@dataclass(frozen=True, slots=True)
class RuntimeOptions:
    backend: str = "auto"
    warmup_runs: int = 1
    warn_on_fallback: bool = True


class InferenceRuntime:
    """Small facade shared by policies; policy math remains backend-neutral."""

    def __init__(
        self,
        *,
        registry: BackendRegistry | None = None,
        options: RuntimeOptions | None = None,
        logger: _LoggerLike | None = None,
    ) -> None:
        self.registry = registry or BackendRegistry(
            (RknnBackendFactory(), OpenVinoBackendFactory(), OnnxBackendFactory())
        )
        self.options = options or RuntimeOptions()
        self._logger = logger
        self._warned_fallbacks: set[tuple[str, tuple[str, ...], str]] = set()

    def set_logger(self, logger: _LoggerLike | None) -> None:
        """Attach the host logger before model resources begin loading."""

        self._logger = logger

    @staticmethod
    def _model_path(spec: ModelSpec) -> Path:
        for artifact in spec.artifacts:
            source = getattr(artifact, "source_onnx", None)
            if source is not None:
                return Path(source).expanduser().resolve()
        for artifact in spec.artifacts:
            path = artifact.resolved_path
            if path.suffix.lower() == ".onnx":
                return path
        return spec.artifacts[0].resolved_path

    def _log_selection(
        self,
        *,
        spec: ModelSpec,
        requested: str,
        selected: InferenceBackend,
        artifact_path: Path,
        skipped: list[str],
        dur_ms: float = 0.0,
    ) -> None:
        model_path = self._model_path(spec)
        summary = (
            "[RL] 推理模型加载完成 "
            f"model={model_path.name} backend={selected.backend_name} "
            f"dur_ms={dur_ms:.1f}"
        )
        detail = (
            "[RL] 推理模型加载明细 "
            f"model={model_path.name} model_path={model_path} "
            f"requested={requested} selected_backend={selected.backend_name} "
            f"artifact={artifact_path} dur_ms={dur_ms:.1f}"
        )
        routes = getattr(selected, "output_routes", None)
        if routes:
            route_text = ", ".join(
                f"{name}:{routes[name]}" for name in selected.output_names
            )
            detail += f" output_routes={{{route_text}}}"
        logger = self._logger
        if requested == "auto" and skipped and self.options.warn_on_fallback:
            message = (
                detail
                + " fallback_reasons="
                + " | ".join(skipped)
            )
            warning_key = (str(model_path), tuple(skipped), selected.backend_name)
            if warning_key in self._warned_fallbacks:
                return
            self._warned_fallbacks.add(warning_key)
            if logger is not None:
                logger.warning(message)
            else:
                warnings.warn(message, RuntimeWarning, stacklevel=3)
            return
        if logger is not None:
            logger.info(summary)
            if hasattr(logger, "debug"):
                logger.debug(detail)

    @staticmethod
    def _onnx_providers(
        spec: ModelSpec,
        source: Path,
    ) -> tuple[str, ...] | None:
        for artifact in spec.artifacts:
            if (
                isinstance(artifact, OnnxArtifact)
                and artifact.resolved_path == source
            ):
                return artifact.providers
        return None

    def _open_rknn_candidate(
        self,
        factory: BackendFactory,
        artifact: RknnArtifact,
        spec: ModelSpec,
    ) -> InferenceBackend:
        physical_outputs = artifact.conversion_output_names or spec.output_names
        unexpected = set(physical_outputs) - set(spec.output_names)
        if unexpected:
            raise ValueError(
                "RKNN physical outputs are outside the logical model contract: "
                f"{sorted(unexpected)}"
            )
        missing_outputs = tuple(
            name for name in spec.output_names if name not in physical_outputs
        )
        if not missing_outputs:
            return factory.open(artifact, spec)
        if artifact.source_onnx is None:
            raise ValueError(
                "partial RKNN output contract requires source_onnx for the "
                "missing-output sidecar"
            )
        if self.registry.get("onnxruntime") is None:
            raise ValueError(
                "partial RKNN output contract requires the onnxruntime backend"
            )

        physical_inputs = artifact.runtime_input_names or spec.input_names
        primary_spec = ModelSpec(
            artifacts=(artifact,),
            input_names=physical_inputs,
            output_names=physical_outputs,
        )
        primary = factory.open(artifact, primary_spec)
        source = Path(artifact.source_onnx).expanduser().resolve()
        try:
            sidecar = create_onnx_output_sidecar(
                source,
                missing_outputs,
                providers=self._onnx_providers(spec, source),
                logger=self._logger,
            )
            return CompositeBackend(primary, sidecar, spec)
        except Exception:
            primary.close()
            raise

    def open_backend(
        self,
        spec: ModelSpec,
        *,
        backend: str | None = None,
    ) -> InferenceBackend:
        requested = backend or self.options.backend
        errors: list[str] = []
        skipped: list[str] = []
        matched = False
        last_error: Exception | None = None

        has_non_rknn_candidate = any(
            not isinstance(art, RknnArtifact) for art in spec.artifacts
        )
        for artifact in spec.artifacts:
            if requested != "auto" and artifact.backend != requested:
                continue
            factory = self.registry.get(artifact.backend)
            if (
                requested == "auto"
                and isinstance(artifact, RknnArtifact)
                and isinstance(factory, RknnBackendFactory)
                and has_non_rknn_candidate
                and not rknn_enabled_by_env()
            ):
                continue
            matched = True
            if factory is None:
                detail = f"{artifact.backend}: backend is not registered"
                errors.append(detail)
                skipped.append(detail)
                continue
            availability = factory.availability(artifact)
            if not availability.available:
                detail = f"{artifact.backend}: {availability.reason}"
                if availability.install_hint:
                    detail += f". Install: {availability.install_hint}"
                errors.append(detail)
                skipped.append(detail)
                continue
            load_started = time.perf_counter()
            try:
                selected = (
                    self._open_rknn_candidate(factory, artifact, spec)
                    if isinstance(artifact, RknnArtifact)
                    else factory.open(artifact, spec)
                )
            except Exception as exc:
                last_error = exc
                detail = f"{artifact.backend}: initialization failed: {exc}"
                errors.append(detail)
                skipped.append(detail)
                continue

            if self._logger is not None and hasattr(selected, "set_logger"):
                selected.set_logger(self._logger)
            self._log_selection(
                spec=spec,
                requested=requested,
                selected=selected,
                artifact_path=artifact.resolved_path,
                skipped=skipped,
                dur_ms=(time.perf_counter() - load_started) * 1000.0,
            )
            return selected

        if not matched:
            errors.append(f"no artifact matches requested backend '{requested}'")
        detail = "; ".join(errors) if errors else "no compatible artifact"
        raise BackendUnavailableError(
            f"cannot open inference model: {detail}"
        ) from last_error


_DEFAULT_RUNTIME: InferenceRuntime | None = None
_DEFAULT_RUNTIME_LOGGER: _LoggerLike | None = None


def set_default_runtime_logger(logger: _LoggerLike | None) -> None:
    """Configure logger lazily without instantiating InferenceRuntime factories."""
    global _DEFAULT_RUNTIME_LOGGER
    _DEFAULT_RUNTIME_LOGGER = logger
    if _DEFAULT_RUNTIME is not None:
        _DEFAULT_RUNTIME.set_logger(logger)


def get_default_runtime_logger() -> _LoggerLike | None:
    return _DEFAULT_RUNTIME_LOGGER


def default_runtime() -> InferenceRuntime:
    global _DEFAULT_RUNTIME
    if _DEFAULT_RUNTIME is None:
        _DEFAULT_RUNTIME = InferenceRuntime(logger=_DEFAULT_RUNTIME_LOGGER)
    return _DEFAULT_RUNTIME


__all__ = [
    "BackendRegistry",
    "BackendUnavailableError",
    "InferenceRuntime",
    "RuntimeOptions",
    "default_runtime",
    "get_default_runtime_logger",
    "rknn_enabled_by_env",
    "set_default_runtime_logger",
]
