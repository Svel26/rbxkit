"""Unit tests for RbxClient mouse_down/mouse_up tracking in python/rbxkit.py."""

from __future__ import annotations

import unittest
from unittest.mock import MagicMock

from rbxkit import RbxClient


class MouseHoldTests(unittest.TestCase):
    def _make_client(self) -> tuple[RbxClient, list[tuple[str, dict[str, object]]]]:
        client = RbxClient()
        proc = MagicMock()
        proc.poll.return_value = None
        client._proc = proc
        calls: list[tuple[str, dict[str, object]]] = []

        def fake_call(cmd: str, **kwargs: object) -> dict[str, object]:
            calls.append((cmd, kwargs))
            out: dict[str, object] = {"ok": True, "button": kwargs.get("button", "left")}
            if cmd == "mouse_down":
                out["down"] = True
                if kwargs.get("project") == "Workspace.Btn":
                    out["x"] = 320
                    out["y"] = 240
                elif kwargs.get("x") is not None and kwargs.get("y") is not None:
                    out["x"] = kwargs["x"]
                    out["y"] = kwargs["y"]
            elif cmd == "mouse_up":
                out["down"] = False
            return out

        client.call = fake_call  # type: ignore[method-assign]
        return client, calls

    def test_mouse_down_up_tracks_and_normalizes_aliases(self) -> None:
        client, calls = self._make_client()
        client.mouse_down("lmb")
        self.assertIn("left", client._held_mouse)
        client.mouse_up("LEFT")
        self.assertEqual(client._held_mouse, {})
        self.assertEqual(calls[0][0], "mouse_down")
        self.assertEqual(calls[1][0], "mouse_up")

    def test_release_all_mouse_fg_drops_coords_bg_keeps_resolved_coords(self) -> None:
        client, calls = self._make_client()
        client.mouse_down("left", 100.4, 200.6, bg=False)
        client.mouse_down("right", project="Workspace.Btn", bg=True)
        calls.clear()

        client.release_all_mouse()

        self.assertEqual(client._held_mouse, {})
        by_button = {str(kw["button"]): kw for cmd, kw in calls if cmd == "mouse_up"}
        self.assertEqual(by_button["left"], {"button": "left", "x": None, "y": None, "bg": False})
        self.assertEqual(by_button["right"], {"button": "right", "x": 320, "y": 240, "bg": True})

    def test_close_releases_held_mouse_buttons(self) -> None:
        client, calls = self._make_client()
        client.mouse_down("right")
        calls.clear()
        client.close()
        self.assertEqual(calls, [("mouse_up", {"button": "right", "x": None, "y": None, "bg": False})])


if __name__ == "__main__":
    unittest.main()
