"""The conductor's control channel to a node process (sim across processes).

    conductor (larry.runtime.sim)  --pipe-->  node process (larry.runtime.proc --control R,W)
         RemoteRunner                        serve(NodeRunner)

One JSON line per command, one per answer. The channel carries times, causes
and port names only (the Commit report); data goes over iceoryx2, as on the
vehicle. Commands: start, step(t, causes), commit, stop.

`begin_*` writes the command and returns; `end_*` reads the answer. The
conductor begins a phase on every runner of a wave before it ends any, so the
node processes of a wave run in parallel.
"""

import json
import os
import subprocess
import sys
import traceback
from collections.abc import Sequence
from typing import IO, Any, final, override

from larry.runtime.runner import Commit, NodeRunner
from larry.runtime.sim import AbstractNodeRunner
from larry.core.triggers import START, WOKE, Activation, Cause, Missed, Start, Tick, Woke, Wrote


class RemoteError(RuntimeError):
    """A node process failed; the message holds its traceback."""


def _encode_cause(c: Cause) -> list[str]:
    """A cause as a JSON list: ["tick", name], ["wrote", port], ..."""
    match c:
        case Start():
            return ["start"]
        case Tick(name=n):
            return ["tick", n]
        case Wrote(port=p):
            return ["wrote", p]
        case Missed(port=p):
            return ["missed", p]
        case Woke():
            return ["woke"]


def _decode_cause(c: list[str]) -> Cause:
    """The inverse of `_encode_cause`."""
    match c:
        case ["start"]:
            return START
        case ["tick", n]:
            return Tick(n)
        case ["wrote", p]:
            return Wrote(p)
        case ["missed", p]:
            return Missed(p)
        case ["woke"]:
            return WOKE
        case _:
            raise ValueError(f"bad cause {c!r}")


def encode_activation(act: Activation) -> dict[str, Any]:
    """An activation as JSON (causes sorted, so the line is the same in every process)."""
    return {"t": act.t, "causes": sorted(_encode_cause(c) for c in act.causes)}


def decode_activation(d: dict[str, Any]) -> Activation:
    """The inverse of `encode_activation`."""
    causes: list[list[str]] = d["causes"]
    return Activation(int(d["t"]), frozenset(_decode_cause(c) for c in causes))


def encode_commit(c: Commit) -> dict[str, Any]:
    """A commit report as JSON (sets sorted)."""
    return {"written": sorted(c.written), "replied_to": sorted(c.replied_to), "wake_at": c.wake_at}


def decode_commit(d: dict[str, Any]) -> Commit:
    """The inverse of `encode_commit`."""
    written: list[str] = d["written"]
    replied: list[str] = d["replied_to"]
    wake: int | None = d["wake_at"]
    return Commit(frozenset(written), frozenset(replied), wake)


# --- node-process side ------------------------------------------------------------------------


def serve(runner: NodeRunner, commands: IO[str], answers: IO[str]) -> None:
    """The node-process side: answer the conductor's commands until `stop` (or the pipe closes).

    Each command maps to one NodeRunner call. An exception is sent back as `{"error": traceback}`
    and ends the loop; the conductor raises it as RemoteError.
    """

    def answer(d: dict[str, Any]) -> None:
        _ = answers.write(json.dumps(d) + "\n")
        answers.flush()

    for line in commands:
        cmd: dict[str, Any] = json.loads(line)
        try:
            match cmd["op"]:
                case "start":
                    runner.start()
                    answer({"ok": True})
                case "step":
                    runner.step(decode_activation(cmd["act"]))
                    answer({"ok": True})
                case "commit":
                    answer({"commit": encode_commit(runner.commit())})
                case "stop":
                    answer({"ok": True})
                    return
                case op:
                    raise ValueError(f"unknown command {op!r}")
        except Exception:  # noqa: BLE001  # report to the conductor, which stops the run
            answer({"error": f"{runner.name}: {traceback.format_exc()}"})
            return


# --- conductor side ----------------------------------------------------------------------------


@final
class RemoteRunner(AbstractNodeRunner):
    """The conductor side of one node process: it starts the process, then sends it commands.

    The process is `python -m larry.runtime.proc NAME ... --control R,W`; it runs `serve`.
    `begin_*` sends a command; `end_*` reads the answer and raises RemoteError if the node failed.
    """

    __slots__ = ("name", "_proc", "_to", "_from")

    def __init__(self, name: str, argv: Sequence[str], env: dict[str, str] | None = None) -> None:
        """`argv`: the larry.runtime.proc arguments after the module name, without --control."""
        self.name = name
        cmd_r, cmd_w = os.pipe()
        ans_r, ans_w = os.pipe()
        self._proc = subprocess.Popen(
            [sys.executable, "-m", "larry.runtime.proc", *argv, "--control", f"{cmd_r},{ans_w}"],
            pass_fds=(cmd_r, ans_w),
            env=env,
        )
        os.close(cmd_r)
        os.close(ans_w)
        self._to = os.fdopen(cmd_w, "w")
        self._from = os.fdopen(ans_r, "r")

    def _send(self, d: dict[str, Any]) -> None:
        """Write one command line."""
        _ = self._to.write(json.dumps(d) + "\n")
        self._to.flush()

    def _receive(self) -> dict[str, Any]:
        """Read one answer line; raise RemoteError on an error answer or a closed pipe."""
        line = self._from.readline()
        if not line:
            raise RemoteError(f"{self.name}: node process ended (exit code {self._proc.wait()})")
        d: dict[str, Any] = json.loads(line)
        if "error" in d:
            raise RemoteError(str(d["error"]))
        return d

    @override
    def begin_start(self) -> None:
        self._send({"op": "start"})

    @override
    def end_start(self) -> None:
        _ = self._receive()

    @override
    def begin_step(self, act: Activation) -> None:
        self._send({"op": "step", "act": encode_activation(act)})

    @override
    def end_step(self) -> None:
        _ = self._receive()

    @override
    def begin_commit(self) -> None:
        self._send({"op": "commit"})

    @override
    def end_commit(self) -> Commit:
        commit: dict[str, Any] = self._receive()["commit"]
        return decode_commit(commit)

    @override
    def close(self) -> None:
        """Ask the process to stop, close the pipes, and wait for it (kill it after 5 s)."""
        try:
            self._send({"op": "stop"})
            _ = self._receive()
        except (BrokenPipeError, RemoteError):
            pass
        self._to.close()
        self._from.close()
        try:
            _ = self._proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self._proc.kill()
            _ = self._proc.wait()
