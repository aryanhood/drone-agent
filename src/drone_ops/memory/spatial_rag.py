"""SQLite-persisted Geo-Tagged Vector RAG Memory (zero external dependencies)."""

from __future__ import annotations

import math
import re

from drone_ops.config import Settings
from drone_ops.models import MemoryEntry, MemoryMatch, MissionRecord
from drone_ops.simulator.dock_sim import haversine_m
from drone_ops.storage import OpsStore

_TOKEN_RE = re.compile(r"[a-z0-9]+")


def _embed_text(text: str) -> dict[str, float]:
    """Build an L2-normalized token + char-3gram sparse vector for air-gapped cosine RAG."""
    tokens = _TOKEN_RE.findall(text.lower().replace("_", " "))
    counts: dict[str, float] = {}
    for tok in tokens:
        counts[f"t:{tok}"] = counts.get(f"t:{tok}", 0.0) + 1.5
        if len(tok) >= 3:
            for i in range(len(tok) - 2):
                gram = f"g:{tok[i : i + 3]}"
                counts[gram] = counts.get(gram, 0.0) + 0.5
    norm = math.sqrt(sum(v * v for v in counts.values()))
    if norm <= 0.0:
        return {}
    return {k: round(v / norm, 6) for k, v in counts.items()}


def _cosine(v1: dict[str, float], v2: dict[str, float]) -> float:
    if not v1 or not v2:
        return 0.0
    if len(v1) > len(v2):
        v1, v2 = v2, v1
    return sum(val * v2.get(k, 0.0) for k, val in v1.items())


class SpatialRAGMemory:
    """Pins operator false-positive corrections to GPS coordinates and retrieves them on future runs."""

    def __init__(self, store: OpsStore, settings: Settings) -> None:
        self.store = store
        self.settings = settings

    def remember_false_positive(
        self,
        mission: MissionRecord,
        operator_note: str,
        object_label: str | None = None,
    ) -> MemoryEntry:
        """Persist a verified operator correction pinned to the mission's target GPS."""
        label = (
            object_label
            or (mission.vision.label if mission.vision else None)
            or "site_artifact"
        )
        vision_text = mission.vision.summary if mission.vision else mission.alarm.rule
        combined = f"{mission.alarm.zone_id} {label} {vision_text} {operator_note}"
        vector = _embed_text(combined)

        entry = MemoryEntry(
            zone_id=mission.alarm.zone_id,
            lat=mission.alarm.lat,
            lon=mission.alarm.lon,
            object_label=label,
            operator_note=operator_note,
        )
        self.store.add_memory(entry, vector)
        return entry

    def query(
        self,
        lat: float,
        lon: float,
        zone_id: str,
        label: str,
        description: str,
    ) -> MemoryMatch | None:
        """Retrieve closest matching false-positive memory within GPS radius or matching zone."""
        candidates = self.store.list_memories()
        if not candidates:
            return None

        query_vec = _embed_text(f"{zone_id} {label} {description}")
        best_match: MemoryMatch | None = None
        best_score = -1.0

        for entry, stored_vec in candidates:
            dist_m = haversine_m(lat, lon, entry.lat, entry.lon)
            if dist_m > self.settings.memory_radius_m and entry.zone_id != zone_id:
                continue

            cos_sim = _cosine(query_vec, stored_vec)
            label_bonus = 0.25 if entry.object_label == label else 0.0
            proximity_bonus = 0.15 * max(0.0, 1.0 - dist_m / max(self.settings.memory_radius_m, 1.0))
            score = round(min(1.0, cos_sim + label_bonus + proximity_bonus), 3)

            if score >= self.settings.memory_similarity_threshold and score > best_score:
                best_score = score
                best_match = MemoryMatch(
                    memory_id=entry.memory_id,
                    zone_id=entry.zone_id,
                    lat=entry.lat,
                    lon=entry.lon,
                    object_label=entry.object_label,
                    operator_note=entry.operator_note,
                    distance_m=dist_m,
                    similarity=score,
                )

        return best_match
