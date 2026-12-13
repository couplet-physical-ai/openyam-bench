"""Credentials belong to the operator service, not to its backend and camera processes."""

import os

from openyam_bench.portal import runtime


def test_spawn_environment_is_opt_in(monkeypatch, tmp_path):
    sensitive = ["LLM_API_KEY", "OPENYAM_JANE_GATEWAY_KEY", "OPENYAM_OPERATOR_KEY", "PYTHON_TEST_SECRET",
                 "MUJOCO_TOKEN", "AUTH_COOKIE", "NOTIFY_SOCKET", "OPENYAM_SOMETHING_NEW", "UNRECOGNIZED",
                 "HTTP_PROXY", "HTTPS_PROXY", "AWS_SESSION_TOKEN"]
    for name in sensitive:
        monkeypatch.setenv(name, "parent-only")
    kept = {"MUJOCO_GL": "egl", "OPENYAM_WORKER_LOG": "WARNING", "LP_NUM_THREADS": "2",
            "PYOPENGL_PLATFORM": "egl", "TMPDIR": str(tmp_path), "OPENYAM_ACCEPTANCE_RUN": "run-id"}
    for name, value in kept.items():
        monkeypatch.setenv(name, value)
    monkeypatch.delenv("OMP_NUM_THREADS", raising=False)
    monkeypatch.setenv("PYTHONPATH", str(tmp_path))
    rt = runtime.Runtime(root=tmp_path, mode="mock", config=tmp_path / "bench.json")
    try:
        env = rt._env()
        assert set(env).isdisjoint(sensitive)
        assert all(os.environ[name] == "parent-only" for name in sensitive)
        assert all(env[name] == value for name, value in kept.items())
        assert env["PYTHONPATH"].split(os.pathsep) == [runtime._PKG_PARENT, str(tmp_path)]
        assert env["OMP_NUM_THREADS"] == "1" and env["PYTHONUNBUFFERED"] == "1"
    finally:
        rt.close()
