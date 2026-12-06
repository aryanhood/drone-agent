"""Compatibility facade exporting `evaluate_perception_quality` and `inspect_aerial_frame`."""

from drone_ops.perception.quality_gate import evaluate_perception_quality
from drone_ops.perception.vlm_engine import inspect_aerial_frame

__all__ = ["evaluate_perception_quality", "inspect_aerial_frame"]
