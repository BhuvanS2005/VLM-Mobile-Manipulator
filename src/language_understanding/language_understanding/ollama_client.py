"""Minimal Ollama REST client (no extra dependency): structured JSON output constrained by schema."""
import json

import requests

from language_understanding.schema import TASK_SCHEMA, parse_llm_json

SYSTEM_PROMPT = """You convert a user's command for a mobile manipulator robot into JSON.
The robot can pick up one object and place it on a destination. Known object types: bottle, box,
cylinder. Known colours include red, blue, green. Known destinations: placement area, table, shelf.
Rules:
- Copy ONLY what the user said. Never invent a colour, object or destination the user did not say.
- If the user did not say a colour, set "color" to null. If no destination was said, "destination" is null.
- Unknown objects or destinations: copy the user's words (e.g. "cup", "kitchen"); do not replace them.
- action: "pick_and_place" if both object and destination are given, "pick" if only an object,
  "unknown" otherwise.
- status: "ok" if the command is complete and clear, "ambiguous" if something needed is missing,
  "invalid" if it is not a pick/place request. Put a short question for the user in "clarification"
  when status is not "ok", else null.
Respond with JSON only."""


class OllamaError(RuntimeError):
    pass


class OllamaClient:
    def __init__(self, url='http://localhost:11434', model='qwen2.5vl:3b', timeout_s=90.0,
                 keep_alive='30m', num_ctx=2048):
        self.url, self.model, self.timeout = url.rstrip('/'), model, timeout_s
        self.keep_alive, self.num_ctx = keep_alive, num_ctx

    def available(self):
        try:
            tags = requests.get(f'{self.url}/api/tags', timeout=3).json()
            return any(m.get('name') == self.model for m in tags.get('models', []))
        except (requests.RequestException, ValueError):
            return False

    def parse(self, text):
        body = {
            'model': self.model, 'stream': False, 'format': TASK_SCHEMA,
            'keep_alive': self.keep_alive,
            'options': {'temperature': 0, 'num_ctx': self.num_ctx, 'seed': 1},
            'messages': [{'role': 'system', 'content': SYSTEM_PROMPT},
                         {'role': 'user', 'content': text}],
        }
        try:
            r = requests.post(f'{self.url}/api/chat', json=body, timeout=self.timeout)
            r.raise_for_status()
            content = r.json()['message']['content']
        except (requests.RequestException, KeyError, ValueError) as e:
            raise OllamaError(f'Ollama request failed: {e}') from e
        try:
            return parse_llm_json(content), content
        except json.JSONDecodeError as e:
            raise OllamaError(f'model output is not JSON: {content[:200]!r}') from e
