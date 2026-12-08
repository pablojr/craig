"""Unit tests for vision tool-calling helpers — no ROS required."""

import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from s2s_bridge.vision_tools import (
    INMOOV_TOOLS,
    INMOOV_VISION_INSTRUCTIONS,
    build_function_call_output_events,
    build_session_update_event,
    decode_vision_result,
    encode_vision_query,
    extract_tool_calls,
    is_bridge_tool_item_event,
    strip_bridge_tool_calls_from_response_done,
)


class TestSessionUpdate:
    def test_default_tools_injected(self):
        ev = build_session_update_event()
        assert ev["type"] == "session.update"
        assert ev["session"]["type"] == "realtime"
        assert ev["session"]["tool_choice"] == "auto"
        names = [t["name"] for t in ev["session"]["tools"]]
        assert names == ["inspect_surroundings", "track_target"]
        assert "instructions" not in ev["session"]

    def test_optional_instructions(self):
        ev = build_session_update_event(instructions=INMOOV_VISION_INSTRUCTIONS)
        assert ev["session"]["instructions"] == INMOOV_VISION_INSTRUCTIONS
        assert ev["session"]["tools"] == INMOOV_TOOLS


class TestExtractToolCalls:
    def test_function_call_arguments_done(self):
        event = {
            "type": "response.function_call_arguments.done",
            "call_id": "call_123",
            "name": "inspect_surroundings",
            "arguments": '{"question": "What is on the desk?"}',
        }
        calls = extract_tool_calls(event)
        assert len(calls) == 1
        assert calls[0].call_id == "call_123"
        assert calls[0].name == "inspect_surroundings"
        assert calls[0].arguments == {"question": "What is on the desk?"}

    def test_response_done_with_function_call_output(self):
        event = {
            "type": "response.done",
            "response": {
                "id": "resp_1",
                "output": [
                    {
                        "type": "function_call",
                        "call_id": "call_456",
                        "name": "track_target",
                        "arguments": '{"coco_class": "cup"}',
                    }
                ],
            },
        }
        calls = extract_tool_calls(event)
        assert len(calls) == 1
        assert calls[0].call_id == "call_456"
        assert calls[0].name == "track_target"
        assert calls[0].arguments == {"coco_class": "cup"}

    def test_ignores_malformed_arguments_gracefully(self):
        event = {
            "type": "response.function_call_arguments.done",
            "call_id": "call_bad",
            "name": "inspect_surroundings",
            "arguments": "{not-json",
        }
        calls = extract_tool_calls(event)
        assert len(calls) == 1
        assert calls[0].arguments == {}

    def test_ignores_non_tool_events(self):
        assert extract_tool_calls({"type": "response.audio_transcript.delta", "delta": "hi"}) == []


class TestRoundTripPayloads:
    def test_function_call_output_events(self):
        events = build_function_call_output_events("call_789", "I see a red mug.")
        assert len(events) == 2
        assert events[0]["type"] == "conversation.item.create"
        assert events[0]["item"] == {
            "type": "function_call_output",
            "call_id": "call_789",
            "output": "I see a red mug.",
        }
        assert events[1] == {"type": "response.create"}

    def test_encode_decode_with_call_id(self):
        encoded = encode_vision_query("Who is there?", call_id="call_abc")
        parsed = json.loads(encoded)
        assert parsed == {"call_id": "call_abc", "question": "Who is there?"}


class TestBridgeToolFiltering:
    def test_is_bridge_tool_item_event(self):
        assert is_bridge_tool_item_event(
            {"type": "response.output_item.done", "item": {"type": "function_call", "name": "inspect_surroundings"}}
        )
        assert not is_bridge_tool_item_event(
            {"type": "response.output_item.done", "item": {"type": "function_call", "name": "other_tool"}}
        )
        assert not is_bridge_tool_item_event(
            {"type": "response.output_item.done", "item": {"type": "message", "role": "assistant"}}
        )

    def test_strip_bridge_tool_calls_from_response_done(self):
        event = {
            "type": "response.done",
            "response": {
                "id": "resp_1",
                "output": [
                    {"type": "message", "content": []},
                    {"type": "function_call", "name": "inspect_surroundings", "call_id": "c1"},
                ],
            },
        }
        stripped = strip_bridge_tool_calls_from_response_done(event)
        assert stripped is not None
        assert len(stripped["response"]["output"]) == 1
        assert stripped["response"]["output"][0]["type"] == "message"
        assert strip_bridge_tool_calls_from_response_done(stripped) is None

        cid, res = decode_vision_result(json.dumps({"call_id": "call_abc", "result": "Pablo."}))
        assert cid == "call_abc"
        assert res == "Pablo."

    def test_plain_text_fallback(self):
        assert encode_vision_query("What do you see?") == "What do you see?"
        cid, res = decode_vision_result("A coffee mug.")
        assert cid is None
        assert res == "A coffee mug."
