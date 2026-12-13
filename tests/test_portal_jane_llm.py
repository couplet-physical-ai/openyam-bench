"""Jane's model call on the portal: configured only from JANE_LLM_* (no default gateway), both APIs, and the offline
mode. Runs without the champion payload: a local fake server stands in for the provider."""

from __future__ import annotations

import http.server
import json
import threading

import pytest

from openyam_bench.jane import harness as H

REPLY = '{"action": "GIVE_UP", "why": "out of reach"}'
IMG = "data:image/jpeg;base64,/9j/AAAA"


class _Fake(http.server.BaseHTTPRequestHandler):
    seen: list = []

    def do_POST(self):  # noqa: N802
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        type(self).seen.append({"path": self.path, "headers": {k.lower(): v for k, v in self.headers.items()},
                                "body": body})
        if self.path.endswith("/v1/messages"):
            out = {"model": body["model"], "content": [{"type": "thinking", "thinking": "..."},
                                                       {"type": "text", "text": REPLY}],
                   "usage": {"input_tokens": 10, "output_tokens": 5}}
        else:
            out = {"model": body["model"], "choices": [{"message": {"content": REPLY}}],
                   "usage": {"prompt_tokens": 10, "completion_tokens": 5, "total_tokens": 15}}
        raw = json.dumps(out).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def log_message(self, *a):
        pass


@pytest.fixture(autouse=True)
def _clean_env(monkeypatch):
    for k in (H.API_ENV, H.KEY_ENV, H.URL_ENV, H.MODEL_ENV, H.EFFORT_ENV):
        monkeypatch.delenv(k, raising=False)


@pytest.fixture
def server():
    _Fake.seen = []
    srv = http.server.ThreadingHTTPServer(("127.0.0.1", 0), _Fake)
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    yield f"http://127.0.0.1:{srv.server_address[1]}"
    srv.shutdown()


def test_off_without_configuration_and_nothing_is_sent(monkeypatch):
    gw = H.Gateway()
    assert not gw.configured() and gw.describe().startswith("off")
    assert gw.ask("system", "text", []) == {"ok": False, "error": "not_configured", "latency_ms": 0.0}
    monkeypatch.setenv(H.KEY_ENV, "sk-test-not-a-real-key")   # a key alone names no API: still off
    assert not H.Gateway().configured()
    monkeypatch.setenv(H.API_ENV, "bedrock")
    assert not H.Gateway().configured() and "not one of" in H.Gateway().describe()


def test_no_internal_default_endpoint(monkeypatch):
    monkeypatch.setenv(H.API_ENV, "openai")
    assert H.Gateway().url == "https://api.openai.com/v1/chat/completions"
    monkeypatch.setenv(H.API_ENV, "anthropic")
    assert H.Gateway().url == "https://api.anthropic.com/v1/messages"
    monkeypatch.setenv(H.URL_ENV, "https://llm.example.com/v1/")
    assert H.Gateway().url == "https://llm.example.com/v1/messages"


def test_openai_chat_completions(monkeypatch, server):
    monkeypatch.setenv(H.API_ENV, "openai")
    monkeypatch.setenv(H.URL_ENV, server + "/v1")
    monkeypatch.setenv(H.KEY_ENV, "sk-test-not-a-real-key")
    monkeypatch.setenv(H.MODEL_ENV, "some-model")
    gw = H.Gateway()
    assert gw.configured() and gw.describe().startswith("on (openai, some-model")
    res = gw.ask("You are Jane.", "the arm stopped short", [("top", IMG)])
    assert res["ok"] and res["text"] == REPLY and res["usage"]["total_tokens"] == 15
    req = _Fake.seen[0]
    assert req["path"] == "/v1/chat/completions" and req["headers"]["authorization"] == "Bearer sk-test-not-a-real-key"
    body = req["body"]
    assert body["model"] == "some-model" and body["reasoning_effort"] == "high"
    assert body["messages"][0] == {"role": "system", "content": "You are Jane."}
    assert body["messages"][1]["content"][1] == {"type": "image_url", "image_url": {"url": IMG}}


def test_anthropic_messages(monkeypatch, server):
    monkeypatch.setenv(H.API_ENV, "anthropic")
    monkeypatch.setenv(H.URL_ENV, server)
    monkeypatch.setenv(H.KEY_ENV, "sk-test-not-a-real-key")
    monkeypatch.setenv(H.EFFORT_ENV, "xhigh")
    res = H.Gateway().ask("You are Jane.", "the arm stopped short", [("top", IMG)], max_tokens=1234)
    assert res["ok"] and res["text"] == REPLY and res["usage"] == {"prompt_tokens": 10, "completion_tokens": 5,
                                                                    "total_tokens": 15}
    req = _Fake.seen[0]
    assert req["path"] == "/v1/messages"
    assert req["headers"]["x-api-key"] == "sk-test-not-a-real-key" and "authorization" not in req["headers"]
    assert req["headers"]["anthropic-version"] == H.ANTHROPIC_VERSION
    body = req["body"]
    assert body["model"] == H.MODEL and body["max_tokens"] == 1234 and body["system"] == "You are Jane."
    assert body["output_config"] == {"effort": "xhigh"} and "reasoning_effort" not in body
    img = body["messages"][0]["content"][1]
    assert img == {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": "/9j/AAAA"}}


def test_local_server_without_a_key(monkeypatch, server):
    monkeypatch.setenv(H.API_ENV, "openai")
    monkeypatch.setenv(H.URL_ENV, server + "/v1")
    res = H.Gateway().ask("s", "t", [])
    assert res["ok"] and "authorization" not in _Fake.seen[0]["headers"]


def test_the_veil_still_fails_closed(monkeypatch, server):
    monkeypatch.setenv(H.API_ENV, "openai")
    monkeypatch.setenv(H.URL_ENV, server + "/v1")
    res = H.Gateway().ask("s", "the arm is in the simulation", [])
    assert res["error"] == "veil" and not _Fake.seen
