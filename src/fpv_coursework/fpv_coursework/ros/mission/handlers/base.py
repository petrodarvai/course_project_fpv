"""Base class of state handlers (same pattern as in lab 2)."""
from __future__ import annotations

from abc import ABC, abstractmethod
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..mission_node import MissionNode


class StateHandler(ABC):
    def on_enter(self, node: "MissionNode") -> None:
        """Called once when the state machine enters the state."""

    @abstractmethod
    def handle(self, node: "MissionNode") -> None:
        """Called on every control loop iteration while in the state."""
