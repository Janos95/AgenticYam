"""Measure the fastest an LLM can answer one tracking step through the OpenAI Responses API.

Each rung adds one piece: a bare text reply, then a 640 x 360 wrist frame, then the
stream prompt with a one-command answer. Requests stream over one kept-alive
connection, and the script records time to the first event, the first output token
and completion.

The key comes from OPENAI_API_KEY or the file given with --key-file. It is never printed.

  uv run python tools/latency_ladder.py --key-file ~/.config/openai/key
"""

import argparse
import base64
import json
import os
import statistics
import time
from pathlib import Path

import httpx

ROOT = Path(__file__).resolve().parents[1]
URL = "https://api.openai.com/v1/responses"


def rungs(frame):
    image = {
        "type": "input_image",
        "image_url": "data:image/jpeg;base64," + frame,
        "detail": "auto",
    }
    prompt = (ROOT / "plans/stream.txt").read_text()
    task = (
        "Follow the red ball held in front of the arm, keeping it centered in the wrist image. "
        "Reply with exactly one command, move Y Z or delta DY DZ in millimeters, and nothing else."
    )
    return {
        "1 text only": [
            {"role": "user", "content": [{"type": "input_text", "text": "Reply with: ok"}]}
        ],
        "2 + image": [
            {"role": "user", "content": [{"type": "input_text", "text": "Reply with: ok"}, image]}
        ],
        "3 + tracking prompt": [
            {"role": "system", "content": prompt},
            {
                "role": "user",
                "content": [
                    {
                        "type": "input_text",
                        "text": task + ' Latest reply: {"n": 7, "tip_mm": [-345, 74, 247]}',
                    },
                    image,
                ],
            },
        ],
    }


def once(client, key, model, tier, effort, messages, max_tokens):
    body = {
        "model": model,
        "input": messages,
        "stream": True,
        "store": False,
        "max_output_tokens": max_tokens,
        "reasoning": {"effort": effort},
    }
    if tier != "default":
        body["service_tier"] = tier
    t0 = time.perf_counter()
    first_event = first_token = None
    text, usage, served = "", None, None
    with client.stream("POST", URL, json=body, headers={"Authorization": f"Bearer {key}"}) as r:
        if r.status_code != 200:
            raise RuntimeError(f"HTTP {r.status_code}: {r.read().decode()[:300]}")
        processing = r.headers.get("openai-processing-ms")
        for line in r.iter_lines():
            if not line.startswith("data: "):
                continue
            now = time.perf_counter() - t0
            first_event = first_event if first_event is not None else now
            event = json.loads(line[6:])
            kind = event.get("type", "")
            if kind == "response.output_text.delta":
                first_token = first_token if first_token is not None else now
                text += event["delta"]
            elif kind in ("response.completed", "response.incomplete"):
                usage = event["response"].get("usage")
                served = event["response"].get("service_tier")
            elif kind in ("error", "response.failed"):
                raise RuntimeError(json.dumps(event)[:300])
    return dict(
        first_event=first_event,
        first_token=first_token,
        total=time.perf_counter() - t0,
        processing_ms=processing,
        text=text.strip(),
        usage=usage,
        served=served,
    )


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--key-file")
    ap.add_argument("--models", default="gpt-6.2-sol,gpt-6.3-astra")
    ap.add_argument("--tiers", default="default,priority,ultrafast")
    ap.add_argument("--efforts", default="none,minimal,low")
    ap.add_argument("--n", type=int, default=20)
    ap.add_argument("--frame", default=str(ROOT / "captures/agent-20261218-184947/action-005.jpg"))
    ap.add_argument("--out", default=str(ROOT / "captures/latency-ladder.jsonl"))
    args = ap.parse_args()
    key = os.environ.get("OPENAI_API_KEY") or (
        Path(args.key_file).expanduser().read_text().strip() if args.key_file else ""
    )
    if not key:
        raise SystemExit("Set OPENAI_API_KEY or pass --key-file.")
    import io

    from PIL import Image

    img = Image.open(args.frame).convert("RGB").resize((640, 360), Image.BILINEAR)
    buf = io.BytesIO()
    img.save(buf, "JPEG", quality=85)
    frame = base64.b64encode(buf.getvalue()).decode()
    out = open(args.out, "a")
    with httpx.Client(timeout=60) as client:
        for model in args.models.split(","):
            for tier in args.tiers.split(","):
                # Use the lowest reasoning effort the model accepts.
                effort = None
                for e in args.efforts.split(","):
                    try:
                        once(client, key, model, tier, e, rungs(frame)["1 text only"], 16)
                        effort = e
                        break
                    except RuntimeError as exc:
                        last = str(exc)
                if effort is None:
                    print(f"{model} {tier}: unavailable ({last[:160]})", flush=True)
                    continue
                for name, messages in rungs(frame).items():
                    rows = []
                    for _ in range(args.n):
                        try:
                            rows.append(once(client, key, model, tier, effort, messages, 40))
                        except RuntimeError as exc:
                            print(f"  {name}: error {str(exc)[:160]}", flush=True)
                            break
                        time.sleep(0.2)
                    for r in rows:
                        print(
                            json.dumps(dict(model=model, tier=tier, effort=effort, rung=name, **r)),
                            file=out,
                        )
                    if not rows:
                        continue
                    med = lambda k: statistics.median(r[k] for r in rows if r[k] is not None)  # noqa: E731
                    p10 = lambda k: sorted(r[k] for r in rows)[len(rows) // 10]  # noqa: E731
                    print(
                        f"{model:14} {tier:9} {effort:7} {name:20} first token {med('first_token') if any(r['first_token'] for r in rows) else float('nan'):.3f} s"
                        f"  total {med('total'):.3f} s (best 10% {p10('total'):.3f})  served {rows[-1]['served']}  e.g. {rows[-1]['text'][:24]!r}",
                        flush=True,
                    )


if __name__ == "__main__":
    main()
