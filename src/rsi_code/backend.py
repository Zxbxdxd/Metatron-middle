"""Backend contracts. A transport response is distinct from verified physical success."""

from typing import Protocol


class BackendError(RuntimeError):
    pass


class UncertainExecution(BackendError):
    pass


class UnsupportedRecovery(BackendError):
    pass


class Backend(Protocol):
    identity: dict
    scenario: dict

    def observe(self) -> dict: ...
    def call(self, name: str, **arguments) -> dict: ...
    def snapshot(self) -> dict: ...
    def restore(self, snapshot: dict) -> dict: ...
    def quiesce(self) -> None: ...
    def task_success(self) -> bool | None: ...
    def close(self) -> None: ...


def watering_observation(envelope):
    return envelope["observation"]


def v2_execution(envelope):
    job = envelope["log"]["result"]
    return {"observation": envelope["state"], "execution": job,
            "physical_result": job.get("result"), "task_success": envelope.get("task_success")}
