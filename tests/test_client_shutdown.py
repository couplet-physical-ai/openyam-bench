"""Shutdown races of the blocking SDK's private event loop (``openyam_bench.client.sync._Loop``)
and of ``Bench.close()``: calls racing ``stop()`` from other threads must always end (a result
or ``ConnectionError``), never hang, never surface ``RuntimeError: Event loop is closed`` and
never leak a coroutine; ``stop()``/``close()`` stay idempotent and bounded for every caller.

Interleavings are forced with threading events and a callback that wedges the loop thread,
not with sleeps. Every wait is bounded, so a regression fails instead of hanging the suite."""

from __future__ import annotations

import asyncio
import gc
import inspect
import logging
import threading
import time
import warnings
from types import SimpleNamespace

import pytest

from openyam_bench.client.sync import Bench, _Loop

BOUND = 20.0  # s: anything slower than this counts as a hang (generous: CI boxes run loaded)
SLACK = 2.0  # s of scheduler slack on top of a documented bound (still far from a hang)
CLOSED = inspect.CORO_CLOSED


class Call:
    """Run ``fn`` on a daemon thread and keep its outcome (so a hang fails the test, not the run)."""

    def __init__(self, fn, *args, **kw):
        self.result = self.error = None
        self.done = threading.Event()

        def body():
            try:
                self.result = fn(*args, **kw)
            except BaseException as e:  # noqa: BLE001
                self.error = e
            finally:
                self.done.set()

        self.thread = threading.Thread(target=body, daemon=True, name="test-call")
        self.thread.start()

    def wait(self, timeout: float = BOUND) -> "Call":
        assert self.done.wait(timeout), "call did not return: hang"
        return self


class Probe:
    """A coroutine body that records whether it started, got cancelled and finished unwinding."""

    def __init__(self, *, forever: bool = True, result=None, unwind_s: float = 0.0):
        self.forever, self.result, self.unwind_s = forever, result, unwind_s
        self.started, self.cancelled, self.unwound = threading.Event(), threading.Event(), threading.Event()

    async def body(self):
        self.started.set()
        try:
            if self.forever:
                await asyncio.sleep(3600)
            return self.result
        except asyncio.CancelledError:
            self.cancelled.set()
            if self.unwind_s:
                await asyncio.sleep(self.unwind_s)  # cleanup that takes a while, then really ends
            self.unwound.set()
            raise


def _wait_until(pred, timeout: float = BOUND) -> None:
    end = time.monotonic() + timeout
    while not pred():
        assert time.monotonic() < end, "condition never became true"
        time.sleep(0.001)


@pytest.fixture
def harness():
    """Loops made by a test, and gates that wedge their threads; all released at teardown."""
    h = SimpleNamespace(loops=[], gates=[])

    def new() -> _Loop:
        lp = _Loop()
        h.loops.append(lp)
        return lp

    def wedge(lp: _Loop, then=None) -> threading.Event:
        """Block the loop thread inside a callback until the returned gate opens; ``then``
        runs on the loop thread right after."""
        inside, gate = threading.Event(), threading.Event()
        h.gates.append(gate)

        def blocker():
            inside.set()
            gate.wait(4 * BOUND)
            if then is not None:
                then()

        lp.loop.call_soon_threadsafe(blocker)
        assert inside.wait(BOUND)
        return gate

    h.new, h.wedge = new, wedge
    yield h
    for g in h.gates:
        g.set()
    for lp in h.loops:
        lp.stop(1.0)


# names of the coroutines and loop internals of this module / of sync.py: a leak report that
# names none of them comes from other tests sharing the process and is not ours to judge
_OURS = ("Probe.body", "holdout", "stubborn", "inner", "quick", "_FakeAio", "_Loop", "_Job", "client/sync.py")


def _ours(text: str) -> bool:
    return any(k in text for k in _OURS)


@pytest.fixture
def no_leaks(caplog):
    """No coroutine of this test reported as never awaited, no asyncio / concurrent.futures
    error log about the loop or this test's tasks."""
    gc.collect()  # leftovers of earlier tests report now, outside the window
    caplog.set_level(logging.ERROR)
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        yield
        gc.collect()
    never = [str(w.message) for w in caught if "never awaited" in str(w.message) and _ours(str(w.message))]
    assert not never, never
    records = caplog.get_records("call") + caplog.records
    errors = []
    for r in records:
        if r.name in ("asyncio", "concurrent.futures") and r.levelno >= logging.ERROR:
            text = r.getMessage() + (logging.Formatter().formatException(r.exc_info) if r.exc_info else "")
            if _ours(text):
                errors.append(text)
    assert not errors, errors


def _assert_shut(lp: _Loop) -> None:
    assert lp.loop.is_closed() and not lp.thread.is_alive()


# --------------------------------------------------------------------------- after stop
def test_calls_after_stop_fail_fast_and_close_their_coroutine(harness, no_leaks):
    lp = harness.new()
    assert lp.run(asyncio.sleep(0, "ok"), timeout=BOUND) == "ok"
    lp.stop()
    _assert_shut(lp)
    for submit in (lp.run, lp.submit):
        probe = Probe()
        c = probe.body()
        out = Call(submit, c).wait()
        assert isinstance(out.error, ConnectionError)  # not RuntimeError("Event loop is closed")
        assert inspect.getcoroutinestate(c) == CLOSED and not probe.started.is_set()
    t0 = time.monotonic()
    lp.stop()  # idempotent and immediate
    lp.stop(0)
    assert time.monotonic() - t0 < 0.5
    with pytest.raises(TypeError):
        lp.submit(object())


# --------------------------------------------------------------- accepted, then stopped
def test_call_accepted_just_before_a_loop_thread_stop_never_starts(harness, no_leaks):
    """The loop stops (from its own thread) while accepted calls still wait in its queue:
    they are refused with ConnectionError, their coroutines closed, never run, and the loop
    still closes."""
    lp = harness.new()
    gate = harness.wedge(lp, then=lp.stop)  # stop() runs on the loop thread, ahead of the queue
    via_submit = Probe()
    c1 = via_submit.body()
    fut = lp.submit(c1)  # accepted: its start is queued behind the wedge
    via_run = Probe()
    c2 = via_run.body()
    caller = Call(lp.run, c2)
    _wait_until(lambda: len(lp._jobs) == 2)  # the run() call is accepted too
    gate.set()
    assert isinstance(caller.wait().error, ConnectionError)
    _wait_until(fut.done)
    assert fut.cancelled()
    lp.thread.join(BOUND)
    _assert_shut(lp)
    for probe, c in ((via_submit, c1), (via_run, c2)):
        assert not probe.started.is_set() and inspect.getcoroutinestate(c) == CLOSED


def test_call_queued_ahead_of_an_external_stop_never_starts(harness, no_leaks):
    """Queued as start, then stop() from another thread: the start sees the stop and refuses,
    so nothing runs after stop() was called."""
    lp = harness.new()
    gate = harness.wedge(lp)
    probe = Probe()
    c = probe.body()
    fut = lp.submit(c)
    stopper = Call(lp.stop, BOUND)
    _wait_until(lambda: lp._stopped)
    gate.set()
    assert stopper.wait().error is None
    _assert_shut(lp)
    assert fut.cancelled() and not probe.started.is_set()
    assert inspect.getcoroutinestate(c) == CLOSED


def test_call_running_when_stop_is_called_is_cancelled_and_unwinds(harness, no_leaks):
    lp = harness.new()
    probe = Probe(unwind_s=0.05)
    c = probe.body()
    caller = Call(lp.run, c)
    assert probe.started.wait(BOUND)
    lp.stop()
    _assert_shut(lp)
    assert isinstance(caller.wait().error, ConnectionError)
    assert probe.unwound.is_set() and inspect.getcoroutinestate(c) == CLOSED


# ------------------------------------------------------------------- during the drain
def test_work_scheduled_during_the_cancel_phase_is_refused_or_cancelled(harness, no_leaks):
    lp = harness.new()
    started, draining, release = threading.Event(), threading.Event(), threading.Event()
    spawned = Probe()
    refused = {}

    async def holdout():
        started.set()
        try:
            await asyncio.sleep(3600)
        except asyncio.CancelledError:
            c = Probe().body()
            try:
                lp.submit(c)  # new work from the loop thread while stop() is cancelling
            except ConnectionError:
                refused["state"] = inspect.getcoroutinestate(c)
            asyncio.get_running_loop().create_task(spawned.body())  # a task born mid-cancel
            draining.set()
            for _ in range(int(BOUND / 0.01)):  # hold the drain open for the other thread
                if release.is_set():
                    break
                await asyncio.sleep(0.01)
            raise

    holder = Call(lp.run, holdout())
    assert started.wait(BOUND)
    stopper = Call(lp.stop, BOUND)
    assert draining.wait(BOUND)
    late = Probe()
    c = late.body()
    out = Call(lp.run, c).wait()  # new work from another thread during the drain
    assert isinstance(out.error, ConnectionError)
    assert inspect.getcoroutinestate(c) == CLOSED and not late.started.is_set()
    release.set()
    assert stopper.wait().error is None
    _assert_shut(lp)
    assert isinstance(holder.wait().error, ConnectionError)
    assert refused == {"state": CLOSED}
    assert spawned.started.is_set() and spawned.cancelled.is_set() and spawned.unwound.is_set()


# --------------------------------------------------------------- concurrent stop calls
def test_concurrent_stop_calls_all_return_once_the_loop_is_closed(harness, no_leaks):
    lp = harness.new()
    slow = Probe(unwind_s=0.3)
    holder = Call(lp.run, slow.body())
    assert slow.started.wait(BOUND)
    n = 8
    barrier = threading.Barrier(n)
    seen = []

    def stopper():
        barrier.wait(BOUND)
        lp.stop(timeout=2.0)
        seen.append((lp.loop.is_closed(), lp.thread.is_alive()))

    t0 = time.monotonic()
    calls = [Call(stopper) for _ in range(n)]
    assert all(c.wait().error is None for c in calls)
    assert time.monotonic() - t0 < 2.0 + _Loop._JOIN_MARGIN + SLACK
    assert seen == [(True, False)] * n  # nobody returned before the loop was really closed
    assert isinstance(holder.wait().error, ConnectionError)
    assert slow.unwound.is_set()


def test_many_callers_racing_stop_always_get_an_answer(harness, no_leaks):
    """Callers and stop() released together, 25 times over: every call ends with its result
    or ConnectionError, every coroutine ends closed, every loop closes."""
    async def quick(i):
        return i

    async def quick_forever():
        await asyncio.sleep(3600)

    n = 6
    for round_ in range(25):
        lp = harness.new()
        barrier = threading.Barrier(n + 1)
        coros = [quick(i) if i % 2 == 0 else quick_forever() for i in range(n)]

        def caller(c, lp=lp, barrier=barrier):
            barrier.wait(BOUND)
            return lp.run(c)

        def stopper(lp=lp, barrier=barrier, delay=round_ * 0.0002):
            barrier.wait(BOUND)
            time.sleep(delay)  # sweep the stop across the callers' submissions
            lp.stop(1.0)

        calls = [Call(caller, c) for c in coros]
        stop = Call(stopper)
        assert stop.wait().error is None
        for i, call in enumerate(calls):
            call.wait()
            if i % 2 == 0:
                assert call.result == i or isinstance(call.error, ConnectionError), call.error
            else:
                assert isinstance(call.error, ConnectionError), call.error
        assert all(inspect.getcoroutinestate(c) == CLOSED for c in coros)
        _assert_shut(lp)


def test_submission_paused_between_check_and_schedule_while_stop_runs_still_ends(harness, no_leaks):
    """Widen the window between a caller's "still open?" check and its hand-off to the loop,
    and run stop() from another thread inside that window. The caller must still end with
    ConnectionError and a closed coroutine. A check-then-schedule without a lock fails here
    with RuntimeError('Event loop is closed') or a hang, and leaks the coroutine."""
    lp = harness.new()
    real = lp.loop.call_soon_threadsafe
    in_window, resume = threading.Event(), threading.Event()
    caller_thread = {}

    def paused_call_soon_threadsafe(cb, *args, **kw):
        if threading.current_thread() is caller_thread.get("t"):
            in_window.set()
            resume.wait(BOUND)
        return real(cb, *args, **kw)

    lp.loop.call_soon_threadsafe = paused_call_soon_threadsafe
    probe = Probe()
    c = probe.body()

    def go():
        caller_thread["t"] = threading.current_thread()
        return lp.run(c)

    caller = Call(go)
    assert in_window.wait(BOUND)
    stopper = Call(lp.stop, 1.0)
    stopper.done.wait(0.3)  # an unlocked stop() would finish (and close the loop) in here
    resume.set()
    assert isinstance(caller.wait().error, ConnectionError), caller.error
    assert stopper.wait().error is None
    _assert_shut(lp)
    assert inspect.getcoroutinestate(c) == CLOSED


# ---------------------------------------------------------------------- bounded close
def test_stop_is_bounded_when_a_task_ignores_cancellation(harness):
    import weakref

    lp = harness.new()
    alive = threading.Event()
    task = {}

    async def stubborn():
        task["ref"] = weakref.ref(asyncio.current_task())
        while True:
            alive.set()
            try:
                await asyncio.sleep(3600)
            except asyncio.CancelledError:
                pass  # refuses to stop

    holder = Call(lp.run, stubborn())
    assert alive.wait(BOUND)
    t0 = time.monotonic()
    lp.stop(timeout=0.2)
    assert time.monotonic() - t0 < 0.2 + _Loop._JOIN_MARGIN + SLACK
    _assert_shut(lp)
    assert isinstance(holder.wait(1.0).error, ConnectionError)
    del holder
    gc.collect()  # the abandoned task is reported (asyncio's own log) now, not in a later test
    assert task["ref"]() is None


def test_stop_is_bounded_and_releases_callers_when_the_loop_thread_is_wedged(harness, no_leaks):
    lp = harness.new()
    gate = harness.wedge(lp)
    probe = Probe()
    c = probe.body()
    caller = Call(lp.run, c)
    _wait_until(lambda: len(lp._jobs) == 1)
    t0 = time.monotonic()
    lp.stop(timeout=0.2)
    assert time.monotonic() - t0 < 0.2 + _Loop._JOIN_MARGIN + SLACK
    assert isinstance(caller.wait(1.0).error, ConnectionError)  # released, not stuck
    assert lp.thread.is_alive() and not lp.loop.is_closed()  # still wedged
    gate.set()  # the callback returns: the loop thread finishes the shutdown on its own
    lp.thread.join(BOUND)
    _assert_shut(lp)
    assert not probe.started.is_set() and inspect.getcoroutinestate(c) == CLOSED


# ---------------------------------------------------------------- loop-thread callers
def test_stop_from_the_loop_thread_closes_the_loop(harness, no_leaks):
    lp = harness.new()
    probe = Probe()
    caller = Call(lp.run, probe.body())
    assert probe.started.wait(BOUND)
    lp.loop.call_soon_threadsafe(lp.stop)
    assert isinstance(caller.wait().error, ConnectionError)
    lp.thread.join(BOUND)
    _assert_shut(lp)
    assert probe.unwound.is_set()


def test_blocking_call_from_the_loop_thread_raises_instead_of_deadlocking(harness, no_leaks):
    lp = harness.new()
    seen = {}

    async def inner():
        c = Probe().body()
        try:
            lp.run(c, timeout=BOUND)
        except RuntimeError as e:
            seen["error"], seen["state"] = str(e), inspect.getcoroutinestate(c)
        return "answered"

    assert lp.run(inner(), timeout=BOUND) == "answered"
    assert "deadlock" in seen["error"] and seen["state"] == CLOSED
    lp.stop()
    _assert_shut(lp)


# ------------------------------------------------------------------- cancel semantics
def test_timeout_and_future_cancel_cancel_the_task_on_the_loop(harness, no_leaks):
    lp = harness.new()
    timed = Probe()
    c = timed.body()
    with pytest.raises(TimeoutError):
        lp.run(c, timeout=0.05)
    _wait_until(lambda: inspect.getcoroutinestate(c) == CLOSED)  # does not keep running on its own
    assert timed.cancelled.is_set() == timed.started.is_set()  # started => cancelled on the loop
    gate = harness.wedge(lp)  # the same, for a call that times out before it could start
    queued = Probe()
    c = queued.body()
    with pytest.raises(TimeoutError):
        lp.run(c, timeout=0.05)
    gate.set()
    _wait_until(lambda: inspect.getcoroutinestate(c) == CLOSED)
    assert not queued.started.is_set()
    assert lp.run(asyncio.sleep(0, "still usable"), timeout=BOUND) == "still usable"
    dropped = Probe()
    fut = lp.submit(dropped.body())
    assert dropped.started.wait(BOUND)
    assert fut.cancel()
    assert dropped.cancelled.wait(BOUND)
    pending = Probe()
    fut2 = lp.submit(pending.body())
    assert pending.started.wait(BOUND)
    lp.stop()
    _assert_shut(lp)
    assert fut2.cancelled() and pending.unwound.is_set()


# ------------------------------------------------------------------------ Bench.close
class _FakeAio:
    """The parts of AsyncBench that ``Bench`` touches; ``close()`` blocks until released."""

    def __init__(self):
        arm = lambda side: SimpleNamespace(side=side, gripper=SimpleNamespace())  # noqa: E731
        self.description, self.left, self.right = None, arm("left"), arm("right")
        self.cameras, self.world, self.sim = [], None, None
        self._t = SimpleNamespace(closed=threading.Event())
        self.closes = 0
        self.closing, self.release = threading.Event(), threading.Event()

    async def close(self):
        self.closes += 1
        self.closing.set()
        while not self.release.is_set():
            await asyncio.sleep(0.005)
        self._t.closed.set()


def test_concurrent_bench_close_is_single_and_waits_for_the_closer(harness, no_leaks):
    lp = harness.new()
    aio = _FakeAio()
    bench = Bench(lp, aio)
    busy = Probe()
    user = Call(lp.run, busy.body())  # another thread mid-call on the same bench
    assert busy.started.wait(BOUND)
    n = 6
    barrier = threading.Barrier(n)
    seen = []

    def closer():
        barrier.wait(BOUND)
        bench.close()
        seen.append(lp.loop.is_closed())

    calls = [Call(closer) for _ in range(n)]
    assert aio.closing.wait(BOUND)
    time.sleep(0.05)  # let the other closers reach close(); none may return while it is in flight
    assert not any(c.done.is_set() for c in calls)
    aio.release.set()
    assert all(c.wait().error is None for c in calls)
    assert aio.closes == 1 and seen == [True] * n and bench.closed
    assert isinstance(user.wait().error, ConnectionError)
    _assert_shut(lp)
    t0 = time.monotonic()
    bench.close()  # idempotent
    assert time.monotonic() - t0 < 0.5 and aio.closes == 1


def test_bench_close_tolerates_the_loop_being_stopped_under_it(harness, no_leaks):
    lp = harness.new()
    aio = _FakeAio()
    bench = Bench(lp, aio)
    closer = Call(bench.close)
    assert aio.closing.wait(BOUND)  # graceful close in flight on the loop ...
    assert Call(lp.stop).wait().error is None  # ... when another thread stops the loop
    assert closer.wait().error is None  # close() does not raise "connection was closed"
    assert bench.closed
    _assert_shut(lp)
