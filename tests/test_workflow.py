"""Workflow pieces: static check, AI wrapper (with a fake SDK), writer, review, record."""
import json
import os
import sys
import types

import pytest

from safmc_sim import strategy_api as SA


# ---------------------------------------------------------------- fake Anthropic SDK
class _Block:
    def __init__(self, text):
        self.type, self.text = "text", text


class _Msg:
    def __init__(self, text, stop="end_turn"):
        self.content = [_Block(text)] if text else []
        self.stop_reason = stop
        self.model = "fake-model"
        self.usage = types.SimpleNamespace(input_tokens=10, output_tokens=20)


class _Stream:
    def __init__(self, msg, sink, kw):
        self.msg = msg
        sink.append(kw)

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False

    def get_final_message(self):
        return self.msg


def fake_sdk(replies, calls):
    """A stand-in `anthropic` module whose client returns the given replies in order."""
    mod = types.ModuleType("anthropic")

    class APIStatusError(Exception):
        status_code, message = 500, "x"

    mod.AuthenticationError = type("AuthenticationError", (APIStatusError,), {})
    mod.APIStatusError = APIStatusError
    mod.APIConnectionError = type("APIConnectionError", (Exception,), {})
    it = iter(replies)

    class Messages:
        def stream(self, **kw):
            return _Stream(next(it), calls, kw)

    class Client:
        def __init__(self):
            self.messages = Messages()
            self.beta = types.SimpleNamespace(messages=Messages())

    mod.Anthropic = Client
    return mod


def test_ai_ask_and_refusal(monkeypatch):
    from safmc_sim import ai
    calls = []
    monkeypatch.setitem(sys.modules, "anthropic", fake_sdk([_Msg("hello"), _Msg("", "refusal")], calls))
    text, info = ai.ask("sys", "prompt")
    assert text == "hello" and info["output_tokens"] == 20
    assert calls[0]["model"] == ai.DEFAULT_MODEL and calls[0]["extra_body"] == {"fallbacks": "default"}
    with pytest.raises(ai.AIError):
        ai.ask("sys", "prompt")


def test_ai_missing_sdk(monkeypatch):
    from safmc_sim import ai
    monkeypatch.setitem(sys.modules, "anthropic", None)
    with pytest.raises(ai.AIError, match="pip install anthropic"):
        ai.ask("s", "p")


# ---------------------------------------------------------------- static check
def test_static_check_rejects_truth_and_does_not_import(tmp_path):
    bad = tmp_path / "strategy.py"
    marker = tmp_path / "ran.txt"
    bad.write_text("import os\nopen(%r, 'w').write('x')\n"
                   "from safmc_sim.strategy_api import Strategy\n"
                   "class XStrategy(Strategy):\n    def search(self, drone, t):\n        drone._agent.sim.arena\n" % str(marker))
    probs = SA.static_check(bad)
    assert any("import 'os'" in p for p in probs)
    assert any("open" in p for p in probs)
    assert any("private attribute" in p or "simulator truth" in p for p in probs)
    assert not marker.exists()          # the file was never executed


def test_static_check_accepts_examples():
    for name in ("zone_split", "frontier_shared", "frontier_individual", "explorer_lander"):
        assert SA.static_check(SA.strategy_dir(name) / "strategy.py") == []


# ---------------------------------------------------------------- AI writer
def test_extract_code():
    from safmc_sim.writer import extract_code
    assert extract_code("text\n```python\nx = 1\n```\nmore") == "x = 1\n"
    assert extract_code("no code here") is None


def test_writer_generate_retries_then_passes(tmp_path, monkeypatch):
    from safmc_sim import writer
    monkeypatch.setattr(SA, "STRATEGIES_DIR", tmp_path)
    good = (SA.REPO_ROOT / "strategies" / "frontier_shared" / "strategy.py").read_text().replace(
        'name = "frontier_shared"', 'name = "gen_test"')
    replies = iter(["```python\nimport os\n```", "```python\n" + good + "```"])
    monkeypatch.setattr("safmc_sim.ai.ask", lambda *a, **k: (next(replies), {"model": "fake"}))
    monkeypatch.setattr(writer, "smoke_test", lambda name, **k: (True, "score 1"))
    d, ok, msg = writer.generate("gen_test", "Search with the shared frontier.", retries=2, log=lambda *a: None)
    assert ok
    gen = json.loads((d / "generation.json").read_text())
    assert len(gen["attempts"]) == 2 and not gen["attempts"][0]["ok"] and gen["attempts"][1]["ok"]
    assert (d / "spec.md").exists()
    with pytest.raises(FileExistsError):
        writer.generate("gen_test", "x", log=lambda *a: None)


def test_writer_rejects_bad_names():
    from safmc_sim import writer
    with pytest.raises(ValueError):
        writer.generate("../evil", "x", log=lambda *a: None)


# ---------------------------------------------------------------- record + metrics + review
@pytest.fixture(scope="module")
def recorded(tmp_path_factory):
    from safmc_sim import workflow as W
    root = tmp_path_factory.mktemp("results")
    sw = root / "tiny.yaml"
    sw.write_text("name: tiny\nrun:\n  seeds: 0-1\n  record: light\n  fast: true\nswarm:\n  n_drones: 10\n"
                  "sim:\n  mission_time_s: 60\n")
    a = W.record(strategy="frontier_shared", swarm=str(sw), workers=2, results_dir=str(root), progress=False)
    b = W.record(strategy="zone_split", swarm=str(sw), workers=2, results_dir=str(root), progress=False)
    return root, a, b


def test_record_layout(recorded):
    root, a, b = recorded
    for f in ("manifest.json", "runs.csv", "metrics.json", "swarm.yaml", "strategy/strategy.py"):
        assert os.path.exists(os.path.join(a, f)), f
    assert os.path.exists(os.path.join(a, "seed_000", "packets.csv.gz"))
    from safmc_sim import workflow as W
    assert W.resolve_results("latest", str(root)) == b
    assert W.resolve_results("latest~1", str(root)) == a


def test_review_no_ai_and_fake_ai(recorded, monkeypatch):
    from safmc_sim import metrics as M
    from safmc_sim.review import review
    root, a, b = recorded
    path, out = review(b, baseline=a, use_ai=False, log=lambda *x: None)
    md = open(path).read()
    for m in M.METRICS:                               # every fixed metric, every review
        assert f"| {m.id} |" in md
    assert out["metrics_version"] == M.METRICS_VERSION and out["comparison"]
    monkeypatch.setattr("safmc_sim.ai.ask", lambda *a, **k: ("## What happened\nFine.", {"model": "fake"}))
    path, out = review(b, use_ai=True, log=lambda *x: None)
    assert "## What happened" in open(path).read() and out["ai"]["model"] == "fake"
