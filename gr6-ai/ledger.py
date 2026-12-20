"""What GR6-AI spends. An ordinary API key can't read the account's
balance, spend or its own expiry (that needs an Admin key, which can
manage the whole account - not on the robot), so:

- spend: every reply's usage (tokens in/out, cache writes/reads) times
  the model's price from config - exact for this key;
- credits remaining: top-ups Ben types in, minus the spend since the
  first one (only right if nothing else uses the account - the Console
  is the real figure);
- expiry: the date from config (key_expires), with warnings.

Files (data dir): spend.jsonl (one line per API call), credits.json.
"""
import datetime
import json
import threading
from pathlib import Path

CACHE_WRITE_X = 1.25   # cache writes cost 1.25x input, reads 0.1x (5-minute cache)
CACHE_READ_X = 0.10
WARN_DAYS, ALERT_DAYS = 30, 7


def call_cost_usd(usage: dict, price_in: float, price_out: float) -> float:
    """price_* in USD per million tokens."""
    tin = (usage.get("input_tokens") or 0) * price_in
    tin += (usage.get("cache_creation_input_tokens") or 0) * price_in * CACHE_WRITE_X
    tin += (usage.get("cache_read_input_tokens") or 0) * price_in * CACHE_READ_X
    return (tin + (usage.get("output_tokens") or 0) * price_out) / 1e6


def expiry_status(expires: str, today: datetime.date = None) -> dict:
    """{"expires", "days_left", "level": ok | warn | alert | expired | unknown}"""
    today = today or datetime.date.today()
    try:
        d = datetime.date.fromisoformat(str(expires))
    except ValueError:
        return {"expires": expires, "days_left": None, "level": "unknown"}
    days = (d - today).days
    level = "expired" if days < 0 else "alert" if days <= ALERT_DAYS else "warn" if days <= WARN_DAYS else "ok"
    return {"expires": d.isoformat(), "days_left": days, "level": level}


class Ledger:
    def __init__(self, data_dir: Path, prices: dict):
        self.dir = Path(data_dir)
        self.dir.mkdir(parents=True, exist_ok=True)
        self.prices = prices              # model -> [in, out] USD per MTok
        self._lock = threading.Lock()

    def price(self, model):
        p = self.prices.get(model)
        if p is None:
            raise KeyError(f"no price for {model} in config prices_usd_per_mtok")
        return p

    def record(self, model: str, usage: dict, incident: str = None) -> float:
        cost = call_cost_usd(usage, *self.price(model))
        line = {"t": datetime.datetime.now().isoformat(timespec="seconds"), "model": model,
                "incident": incident, "usd": round(cost, 6), **{k: usage.get(k) for k in (
                    "input_tokens", "output_tokens", "cache_creation_input_tokens", "cache_read_input_tokens")}}
        with self._lock, open(self.dir / "spend.jsonl", "a") as f:
            f.write(json.dumps(line) + "\n")
        return cost

    def _lines(self):
        p = self.dir / "spend.jsonl"
        if not p.exists():
            return []
        return [json.loads(x) for x in p.read_text().splitlines() if x.strip()]

    def spent_on(self, day: datetime.date) -> float:
        d = day.isoformat()
        return sum(x["usd"] for x in self._lines() if x["t"].startswith(d))

    def credits(self):
        p = self.dir / "credits.json"
        return json.loads(p.read_text()) if p.exists() else []

    def add_credit(self, usd: float, note: str = ""):
        with self._lock:
            c = self.credits()
            c.append({"date": datetime.date.today().isoformat(), "usd": round(float(usd), 2), "note": note})
            (self.dir / "credits.json").write_text(json.dumps(c, indent=1))

    def summary(self, today: datetime.date = None) -> dict:
        today = today or datetime.date.today()
        lines = self._lines()
        by_model, total = {}, 0.0
        for x in lines:
            total += x["usd"]
            m = by_model.setdefault(x["model"], {"calls": 0, "usd": 0.0})
            m["calls"] += 1
            m["usd"] += x["usd"]
        month_ago = (today - datetime.timedelta(days=30)).isoformat()
        credits = self.credits()
        remaining = None
        if credits:
            first = min(c["date"] for c in credits)
            since = sum(x["usd"] for x in lines if x["t"][:10] >= first)
            remaining = round(sum(c["usd"] for c in credits) - since, 4)
        return {"today_usd": round(self.spent_on(today), 4),
                "last30_usd": round(sum(x["usd"] for x in lines if x["t"][:10] >= month_ago), 4),
                "total_usd": round(total, 4), "calls": len(lines),
                "by_model": {k: {"calls": v["calls"], "usd": round(v["usd"], 4)} for k, v in by_model.items()},
                "credits": credits, "remaining_usd": remaining}
