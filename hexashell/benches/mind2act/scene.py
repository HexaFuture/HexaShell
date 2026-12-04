"""Mind2Act's perception: HexaShell's scene, with the episode's table area (not RoboDojo's) in the
warnings of the spots it gives."""

from __future__ import annotations

from ...vision.scene import Scene
from .rig import table_area


class Mind2ActScene(Scene):
    def _area(self) -> tuple:
        return table_area(self.rig)
