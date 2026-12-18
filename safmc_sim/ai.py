"""Small wrapper around the Claude API, used by `review` and `strategy new`.

Credentials are never passed through this code: the Anthropic SDK reads them itself, from
the ANTHROPIC_API_KEY environment variable or from a profile made with `ant auth login`.

  SAFMC_AI_MODEL   model id (default below)
  SAFMC_AI_EFFORT  low | medium | high | xhigh | max (default: the model's own default)

Install the SDK with `pip install anthropic` (optional dependency; everything else in the
simulator works without it).
"""
from __future__ import annotations

import os
import time

DEFAULT_MODEL = "claude-sonnet-5-5"
# models that accept the server-side refusal fallback (routes a refused request to another model)
FALLBACK_OK = ("claude-sonnet-5-5", "claude-opus-5-5", "claude-opus-5", "claude-fable-5-1", "claude-fable-5-2")


class AIError(RuntimeError):
    pass


def model_id():
    return os.environ.get("SAFMC_AI_MODEL", DEFAULT_MODEL)


def _client():
    try:
        import anthropic
    except ImportError as e:
        raise AIError("the anthropic package is not installed: pip install anthropic") from e
    return anthropic, anthropic.Anthropic()


def ask(system, prompt, max_tokens=16000, model=None):
    """One request. Returns (text, info dict). Raises AIError with a plain message on failure."""
    anthropic, client = _client()
    model = model or model_id()
    kw = dict(model=model, max_tokens=max_tokens, system=system,
              messages=[{"role": "user", "content": prompt}])
    eff = os.environ.get("SAFMC_AI_EFFORT")
    if eff:
        kw["output_config"] = {"effort": eff}
    t0 = time.time()
    try:
        if model in FALLBACK_OK:
            with client.beta.messages.stream(betas=["server-side-fallback-2026-07-01"],
                                             extra_body={"fallbacks": "default"}, **kw) as st:
                msg = st.get_final_message()
        else:
            with client.messages.stream(**kw) as st:
                msg = st.get_final_message()
    except anthropic.AuthenticationError as e:
        raise AIError("the Claude API rejected the credentials: set ANTHROPIC_API_KEY or run `ant auth login`") from e
    except anthropic.APIStatusError as e:
        raise AIError(f"Claude API error {e.status_code}: {e.message}") from e
    except anthropic.APIConnectionError as e:
        raise AIError(f"could not reach the Claude API: {e}") from e
    if msg.stop_reason == "refusal":
        raise AIError("the model declined this request (stop_reason=refusal)")
    text = "".join(getattr(b, "text", "") for b in msg.content if getattr(b, "type", "") == "text")
    u = getattr(msg, "usage", None)
    info = dict(model=getattr(msg, "model", model), stop_reason=msg.stop_reason, seconds=round(time.time() - t0, 1),
                input_tokens=getattr(u, "input_tokens", None), output_tokens=getattr(u, "output_tokens", None))
    if msg.stop_reason == "max_tokens":
        info["truncated"] = True
    return text, info
