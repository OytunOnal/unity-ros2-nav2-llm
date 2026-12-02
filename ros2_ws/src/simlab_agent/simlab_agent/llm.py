"""
Turn a spoken-style command into one of the robot's named places, with a small LLM.

The model never produces coordinates. It must answer with JSON whose "place" is one of the known
place ids or "unknown", so a wrong answer is a wrong place, never a made-up pose. Two backends,
both plain HTTP:

- OllamaClient: a local model (default qwen3.5:4b) through Ollama's /api/chat, with the answer
  constrained by a JSON schema.
- OpenAICompatibleClient: any OpenAI-compatible endpoint (for example a free cloud tier), with
  the same schema as OpenAI's json_schema response format. Not yet run against a real endpoint.
"""
from dataclasses import dataclass
import json
import socket
import struct
import time

import requests

SYSTEM_PROMPT = """You are the command interpreter of a small home robot.
The user tells the robot where to go. Pick the ONE place from the list that best matches the
user's goal. Use the place where the robot should end up: "bring me a drink from the fridge" ->
fridge; "go to the room where I sleep" -> bedroom.
When the user asks for a room, answer with the room, even when they name it by something in it:
"the room with the wardrobe" -> bedroom, not wardrobe.
To go next to, near or by something ("stand next to the sofa"), the place is that thing itself.
A description may also say what stands next to a place: use it only when the user describes a place
by its neighbor ("the chair beside the window"). Things named only as neighbors are not places.
If no place fits (the place does not exist in this home, or the command is not about going
somewhere), answer "unknown". Never invent a place.

Places (id: description, room):
{places}

Answer with JSON only: {{"place": "<id or unknown>", "reason": "<a few words>"}}"""


@dataclass
class Choice:
    place: str              # a place id or "unknown"
    reason: str
    model: str
    latency_s: float
    raw: str


def windows_host() -> str:
    """Return the IP of the Windows host as seen from WSL2 (the default gateway)."""
    with open('/proc/net/route') as f:
        for line in f.readlines()[1:]:
            fields = line.split()
            if fields[1] == '00000000':                     # default route
                return socket.inet_ntoa(struct.pack('<L', int(fields[2], 16)))
    return '127.0.0.1'


def build_system_prompt(places: list) -> str:
    lines = '\n'.join(f'- {p.id}: {p.description} ({p.room})' for p in places)
    return SYSTEM_PROMPT.format(places=lines)


def answer_schema(place_ids: list) -> dict:
    return {
        'type': 'object',
        'properties': {
            'place': {'type': 'string', 'enum': list(place_ids) + ['unknown']},
            'reason': {'type': 'string'},
        },
        'required': ['place', 'reason'],
        'additionalProperties': False,          # required by OpenAI's strict schema mode
    }


def chat_messages(command: str, places: list) -> list:
    return [{'role': 'system', 'content': build_system_prompt(places)},
            {'role': 'user', 'content': command}]


def parse_answer(text: str, place_ids: list):
    """Read the model's JSON; anything malformed or outside the list counts as unknown."""
    try:
        data = json.loads(text)
        place = str(data.get('place', 'unknown')).strip()
        reason = str(data.get('reason', ''))
    except (json.JSONDecodeError, AttributeError):
        return 'unknown', f'unparseable answer: {text[:80]}'
    if place not in place_ids:
        return 'unknown', f'not a known place: {place}' if place != 'unknown' else reason
    return place, reason


class OllamaClient:

    def __init__(self, model: str = 'qwen3.5:4b', url: str = '', timeout_s: float = 120.0):
        self.model = model
        self.url = url or f'http://{windows_host()}:11434'
        self.timeout_s = timeout_s

    def body(self, command: str, places: list) -> dict:
        return {
            'model': self.model,
            'messages': chat_messages(command, places),
            'format': answer_schema([p.id for p in places]),   # Ollama structured outputs
            'stream': False,
            'think': False,                      # a short classification; no reasoning trace
            'options': {'temperature': 0},
        }

    def choose(self, command: str, places: list) -> Choice:
        ids = [p.id for p in places]
        body = self.body(command, places)
        t0 = time.monotonic()
        # The first request after Ollama starts also loads the model (~20 s on this laptop) and
        # can fail while it does; try once more before giving up.
        for attempt in (1, 2):
            try:
                r = requests.post(f'{self.url}/api/chat', json=body, timeout=self.timeout_s)
                r.raise_for_status()
                break
            except requests.RequestException:
                if attempt == 2:
                    raise
                time.sleep(2.0)
        text = r.json()['message']['content']
        place, reason = parse_answer(text, ids)
        return Choice(place, reason, self.model, time.monotonic() - t0, text)


class OpenAICompatibleClient:

    TIMEOUT_S = 60.0                # a hosted model answers in seconds; no model load to wait for

    def __init__(self, model: str, base_url: str, api_key: str):
        self.model = model
        self.base_url = base_url.rstrip('/')
        self.api_key = api_key

    def body(self, command: str, places: list) -> dict:
        return {
            'model': self.model,
            'messages': chat_messages(command, places),
            # The same schema as Ollama's: `place` limited to the known ids or "unknown". An
            # endpoint that ignores it still cannot send the robot to an invented place:
            # parse_answer turns anything outside the list into "unknown".
            'response_format': {'type': 'json_schema',
                                'json_schema': {'name': 'place_choice', 'strict': True,
                                                'schema': answer_schema([p.id for p in places])}},
            'temperature': 0,
        }

    def choose(self, command: str, places: list) -> Choice:
        ids = [p.id for p in places]
        t0 = time.monotonic()
        r = requests.post(f'{self.base_url}/chat/completions', json=self.body(command, places),
                          timeout=self.TIMEOUT_S,
                          headers={'Authorization': f'Bearer {self.api_key}'})
        r.raise_for_status()
        text = r.json()['choices'][0]['message']['content']
        place, reason = parse_answer(text, ids)
        return Choice(place, reason, self.model, time.monotonic() - t0, text)
