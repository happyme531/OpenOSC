#!/usr/bin/env python3
"""Board manifests: the single source of parameters shared by C++, PlatformIO and tools."""
from dataclasses import dataclass
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFESTS = ROOT / "config/boards"
VECTOR_BASE = 0x08040400
FACTORY_APPLICATION_BASE = 0x08020000
SECTOR_BYTES = 8192


@dataclass(frozen=True)
class Board:
    id: str
    name: str
    model: int
    image_board_id: int
    flash_end: int
    factory_application: bool = False
    default_language: str = "en"

    @property
    def vector_base(self):
        return FACTORY_APPLICATION_BASE if self.factory_application else VECTOR_BASE

    @property
    def max_payload(self):
        return self.flash_end - self.vector_base


def available():
    return tuple(sorted(path.stem for path in MANIFESTS.glob("*.json")))


def load(board_id):
    if board_id not in available():
        raise ValueError(f"unknown board {board_id!r}; expected one of {', '.join(available())}")
    data = json.loads((MANIFESTS / f"{board_id}.json").read_text())
    board = Board(data["id"], data["name"], int(data["model"]), int(data["image_board_id"], 16),
                  int(data["flash_end"], 16), data.get("factory_application", False),
                  data.get("default_language", "en"))
    if board.id != board_id:
        raise ValueError(f"inconsistent manifest for {board_id}")
    if board.flash_end % SECTOR_BYTES or board.flash_end <= board.vector_base:
        raise ValueError(f"invalid Flash limit for {board_id}")
    return board


def recovery_boards():
    return tuple(board for board in map(load, available()) if not board.factory_application)
