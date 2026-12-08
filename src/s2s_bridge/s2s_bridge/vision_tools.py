"""Pure-Python helpers for OpenAI Realtime tool calling in the S2S bridge."""

import json
from dataclasses import dataclass

INMOOV_TOOLS: list[dict] = [
    {
        "type": "function",
        "name": "inspect_surroundings",
        "description": (
            "Capture the current camera frame and answer a visual question about "
            "what InMoov sees, such as objects, people, or text in front of the robot."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "question": {
                    "type": "string",
                    "description": "Concise visual question to answer from the camera view.",
                }
            },
            "required": ["question"],
        },
    },
    {
        "type": "function",
        "name": "track_target",
        "description": (
            "Instruct InMoov's head controller to visually follow a specific "
            "COCO object class or person."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "coco_class": {
                    "type": "string",
                    "description": (
                        "Lowercase COCO class name such as 'person', 'cup', "
                        "'bottle', 'sports ball', 'cell phone', or 'book'."
                    ),
                }
            },
            "required": ["coco_class"],
        },
    },
]

INMOOV_VISION_INSTRUCTIONS = (
    "You are Craig, an expressive, friendly open-source humanoid robot. "
    "Speak naturally, warmly, and concisely in 1 or 2 short sentences with no "
    "markdown, lists, or emojis. "
    "When asked what you see, to identify an object, or to inspect your "
    "surroundings, call `inspect_surroundings` instead of guessing. "
    "When asked to look at, follow, or track a person or object, call "
    "`track_target` with the closest lowercase COCO class name."
)


@dataclass(frozen=True)
class ToolCall:
    call_id: str
    name: str
    arguments: dict


BRIDGE_TOOL_NAMES: frozenset[str] = frozenset({"inspect_surroundings", "track_target"})


def is_bridge_tool_item_event(data: dict) -> bool:
    """Return True if a `response.output_item.*` event carries a bridge-owned tool call."""
    item = data.get("item")
    return (
        isinstance(item, dict)
        and item.get("type") == "function_call"
        and (item.get("name") or "").strip() in BRIDGE_TOOL_NAMES
    )


def strip_bridge_tool_calls_from_response_done(data: dict) -> dict | None:
    """Return a shallow copy of `response.done` without bridge-owned `function_call` items, or None if unchanged."""
    resp = data.get("response")
    if not isinstance(resp, dict):
        return None
    outputs = resp.get("output")
    if not isinstance(outputs, list):
        return None
    filtered = [
        item
        for item in outputs
        if not (
            isinstance(item, dict)
            and item.get("type") == "function_call"
            and (item.get("name") or "").strip() in BRIDGE_TOOL_NAMES
        )
    ]
    if len(filtered) == len(outputs):
        return None
    new_data = dict(data)
    new_resp = dict(resp)
    new_resp["output"] = filtered
    new_data["response"] = new_resp
    return new_data


def build_session_update_event(
    tools: list[dict] | None = None,
    instructions: str | None = None,
) -> dict:
    """Build a Realtime API `session.update` event."""
    session: dict = {
        "type": "realtime",
        "tools": tools if tools is not None else INMOOV_TOOLS,
        "tool_choice": "auto",
    }
    if instructions:
        session["instructions"] = instructions
    return {"type": "session.update", "session": session}


def _parse_arguments_json(raw_args) -> dict:
    if isinstance(raw_args, dict):
        return raw_args
    if not raw_args or not isinstance(raw_args, str):
        return {}
    try:
        parsed = json.loads(raw_args)
        return parsed if isinstance(parsed, dict) else {}
    except (json.JSONDecodeError, TypeError):
        return {}


def extract_tool_calls(data: dict) -> list[ToolCall]:
    """Extract tool calls from a Realtime server event.

    Supports both `response.function_call_arguments.done` and `response.done`
    (for output items with `type == "function_call"`).
    """
    event_type = data.get("type", "")

    if event_type == "response.function_call_arguments.done":
        name = (data.get("name") or "").strip()
        call_id = (data.get("call_id") or "").strip()
        if name and call_id:
            return [ToolCall(call_id=call_id, name=name, arguments=_parse_arguments_json(data.get("arguments")))]
        return []

    if event_type == "response.done":
        calls: list[ToolCall] = []
        outputs = data.get("response", {}).get("output", [])
        if not isinstance(outputs, list):
            return []
        for item in outputs:
            if not isinstance(item, dict) or item.get("type") != "function_call":
                continue
            name = (item.get("name") or "").strip()
            call_id = (item.get("call_id") or "").strip()
            if name and call_id:
                calls.append(
                    ToolCall(
                        call_id=call_id,
                        name=name,
                        arguments=_parse_arguments_json(item.get("arguments")),
                    )
                )
        return calls

    return []


def build_function_call_output_events(call_id: str, output_text: str) -> list[dict]:
    """Build `conversation.item.create` + `response.create` events for a tool result."""
    return [
        {
            "type": "conversation.item.create",
            "item": {
                "type": "function_call_output",
                "call_id": call_id,
                "output": output_text,
            },
        },
        {"type": "response.create"},
    ]


def encode_vision_query(question: str, call_id: str | None = None) -> str:
    """Encode a `/inmoov/vision_query` payload preserving `call_id` when present."""
    if call_id:
        return json.dumps({"call_id": call_id, "question": question})
    return question


def decode_vision_result(raw: str) -> tuple[str | None, str]:
    """Decode `/inmoov/vision_result` (plain text or JSON `{call_id, result}`)."""
    text = (raw or "").strip()
    if text.startswith("{"):
        try:
            payload = json.loads(text)
            if isinstance(payload, dict):
                call_id = payload.get("call_id")
                result = str(payload.get("result", "")).strip()
                return (str(call_id) if call_id else None, result)
        except (json.JSONDecodeError, TypeError):
            pass
    return (None, text)
