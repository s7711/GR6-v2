"""Find the thing in a reference photo, in a robot camera frame - one Claude
call with a fixed answer shape (structured output). The planner uses it to
find the plant or bucket it was asked to water; see planner/planner-prd.md
("Claude's part") and FIND.md (the brief).

No tools and no moves: just two pictures in and an answer out. Spend goes
in the same ledger, under the same daily limit, tagged "find".
"""
import base64
import datetime
import io
import json
import logging

import anthropic
from PIL import Image

REF_MAX_PX = 1024          # the phone photo is shrunk to this on its long side (fewer tokens, plenty of detail)
MAX_TOKENS = 4000

SCHEMA = {
    "type": "object",
    "properties": {
        "in_view": {"type": "boolean"},
        "base_x": {"type": "integer"},
        "base_y": {"type": "integer"},
        "box": {"type": "array", "items": {"type": "integer"}},
        "confidence": {"type": "number"},
        "note": {"type": "string"},
    },
    "required": ["in_view", "base_x", "base_y", "box", "confidence", "note"],
    "additionalProperties": False,
}


def _jpeg_b64(data, max_px=None):
    img = Image.open(io.BytesIO(data))
    size = img.size
    if max_px and max(img.size) > max_px:
        img = img.convert("RGB")
        img.thumbnail((max_px, max_px))
        out = io.BytesIO()
        img.save(out, "JPEG", quality=88)
        data = out.getvalue()
    return base64.standard_b64encode(data).decode(), size, img.size


def _clean(ans, frame_size):
    """Clamp to the frame; a box that isn't 4 numbers becomes None."""
    w, h = frame_size
    out = dict(ans)
    out["confidence"] = max(0.0, min(1.0, float(ans.get("confidence", 0))))
    out["base_x"] = max(0, min(w - 1, int(ans.get("base_x", 0))))
    out["base_y"] = max(0, min(h - 1, int(ans.get("base_y", 0))))
    box = ans.get("box") or []
    out["box"] = [max(0, min(w - 1 if i % 2 == 0 else h - 1, int(v))) for i, v in enumerate(box)] if len(box) == 4 else None
    if not out["in_view"]:
        out["base_x"] = out["base_y"] = None
        out["box"] = None
    return out


def find(client, cfg, ledger, brief, reference_jpeg, frame_jpeg, name="", notes=""):
    """{"ok", "in_view", "base_x", "base_y", "box", "confidence", "note",
    "usd", "model", "frame_size"} or {"ok": False, "reason"}."""
    model = cfg.get("find_model", cfg["model"])
    limit = cfg.get("daily_spend_limit_usd", 1.0)
    if ledger.spent_on(datetime.date.today()) >= limit:
        return {"ok": False, "reason": f"daily spend limit (${limit:.2f}) reached"}
    try:
        ref_b64, _, _ = _jpeg_b64(reference_jpeg, REF_MAX_PX)
        frame_b64, frame_size, _ = _jpeg_b64(frame_jpeg)
    except Exception as e:
        return {"ok": False, "reason": f"bad image: {e}"}
    what = f' The person called it "{name}".' if name else ""
    if notes:
        what += f" Their notes on telling it apart: {notes}"
    content = [
        {"type": "text", "text": "Reference photo (the phone):" + what},
        {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": ref_b64}},
        {"type": "text", "text": f"Robot camera frame ({frame_size[0]} x {frame_size[1]} pixels):"},
        {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": frame_b64}},
        {"type": "text", "text": "Is the same thing in the robot's frame, and where?"},
    ]
    try:
        resp = client.messages.create(
            model=model, max_tokens=MAX_TOKENS, system=brief,
            messages=[{"role": "user", "content": content}],
            thinking={"type": "adaptive"},
            output_config={"effort": cfg.get("find_effort", cfg.get("effort", "medium")),
                           "format": {"type": "json_schema", "schema": SCHEMA}})
    except (anthropic.AuthenticationError, anthropic.PermissionDeniedError) as e:
        return {"ok": False, "reason": f"key refused: {e.message}"}
    except anthropic.APIStatusError as e:
        return {"ok": False, "reason": f"Anthropic API error {e.status_code}: {e.message}"}
    except anthropic.APIConnectionError as e:
        return {"ok": False, "reason": f"couldn't reach Anthropic: {e}"}
    usage = resp.usage.model_dump() if hasattr(resp.usage, "model_dump") else dict(resp.usage)
    usd = ledger.record(model, usage, "find")
    if resp.stop_reason == "refusal":
        return {"ok": False, "reason": "Claude declined (refusal)", "usd": round(usd, 5)}
    if resp.stop_reason == "max_tokens":
        return {"ok": False, "reason": "answer cut off (max_tokens)", "usd": round(usd, 5)}
    text = next((b.text for b in resp.content if b.type == "text"), "")
    try:
        ans = json.loads(text)
    except ValueError:
        logging.warning("[find] not JSON: %r", text[:200])
        return {"ok": False, "reason": "answer wasn't JSON", "usd": round(usd, 5)}
    return {"ok": True, **_clean(ans, frame_size), "usd": round(usd, 5), "model": model,
            "frame_size": list(frame_size)}
