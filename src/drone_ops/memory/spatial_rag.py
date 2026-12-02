"""SQLite-persisted Geo-Tagged Spatial-Temporal Vector RAG Memory (zero external dependencies)."""

from __future__ import annotations

import math
import re
from datetime import UTC, datetime, timedelta

from drone_ops.config import Settings
from drone_ops.flight.airspace import haversine_m
from drone_ops.models import MemoryEntry, MemoryMatch, MissionRecord
from drone_ops.storage import OpsStore

_TOKEN_RE = re.compile(r"[a-z0-9]+")


def _extract_features(text: str) -> dict[str, float]:
    """Extract sublinear TF (1 + log(tf)) weights over unigrams and char-3grams."""
    tokens = _TOKEN_RE.findall(text.lower().replace("_", " "))
    raw_counts: dict[str, int] = {}
    for tok in tokens:
        tkey = f"t:{tok}"
        raw_counts[tkey] = raw_counts.get(tkey, 0) + 1
        if len(tok) >= 3:
            for i in range(len(tok) - 2):
                gkey = f"g:{tok[i : i + 3]}"
                raw_counts[gkey] = raw_counts.get(gkey, 0) + 1

    weights: dict[str, float] = {}
    for key, cnt in raw_counts.items():
        tf = 1.0 + math.log(cnt)
        base_weight = 1.5 if key.startswith("t:") else 0.5
        weights[key] = tf * base_weight
    return weights


def _normalize_vector(weights: dict[str, float]) -> dict[str, float]:
    norm = math.sqrt(sum(v * v for v in weights.values()))
    if norm <= 0.0:
        return {}
    return {k: round(v / norm, 6) for k, v in weights.items()}


def _embed_text(text: str) -> dict[str, float]:
    """Build an L2-normalized sublinear-TF token + char-3gram sparse vector for air-gapped RAG."""
    return _normalize_vector(_extract_features(text))


def _apply_idf(
    raw_weights: dict[str, float],
    doc_freq: dict[str, int],
    total_docs: int,
) -> dict[str, float]:
    if total_docs <= 1:
        return _normalize_vector(raw_weights)
    weighted: dict[str, float] = {}
    for key, tf_w in raw_weights.items():
        df = doc_freq.get(key, 0)
        idf = math.log((1.0 + total_docs) / (1.0 + df)) + 1.0
        weighted[key] = tf_w * idf
    return _normalize_vector(weighted)


def _cosine(v1: dict[str, float], v2: dict[str, float]) -> float:
    if not v1 or not v2:
        return 0.0
    if len(v1) > len(v2):
        v1, v2 = v2, v1
    return sum(val * v2.get(k, 0.0) for k, val in v1.items())


def _is_expired(expires_at: str | None) -> bool:
    if not expires_at:
        return False
    try:
        dt = datetime.fromisoformat(expires_at)
        if dt.tzinfo is None:
            dt = dt.replace(tzinfo=UTC)
        return datetime.now(UTC) >= dt
    except ValueError:
        return False


class SpatialRAGMemory:
    """Pins operator false-positive corrections to GPS coordinates & site with TTL and safety guards."""

    def __init__(self, store: OpsStore, settings: Settings) -> None:
        self.store = store
        self.settings = settings

    def remember_false_positive(
        self,
        mission: MissionRecord,
        operator_note: str,
        object_label: str | None = None,
        ttl_hours: float | None = None,
        allow_suppress_critical: bool = False,
    ) -> MemoryEntry:
        """Persist a verified operator correction pinned to the mission's target GPS & site."""
        label = (
            object_label
            or (mission.vision.label if mission.vision else None)
            or "site_artifact"
        )
        vision_text = mission.vision.summary if mission.vision else mission.alarm.rule
        combined = f"{mission.site_id} {mission.alarm.zone_id} {label} {vision_text} {operator_note}"
        vector = _embed_text(combined)

        expires_at = None
        if ttl_hours is not None and ttl_hours > 0:
            expires_at = (datetime.now(UTC) + timedelta(hours=ttl_hours)).isoformat(
                timespec="milliseconds"
            )

        entry = MemoryEntry(
            site_id=mission.site_id,
            zone_id=mission.alarm.zone_id,
            lat=mission.alarm.lat,
            lon=mission.alarm.lon,
            object_label=label,
            operator_note=operator_note,
            ttl_hours=ttl_hours,
            expires_at=expires_at,
            hit_count=0,
            allow_suppress_critical=allow_suppress_critical,
        )
        self.store.add_memory(entry, vector)
        return entry

    def query(
        self,
        site_id: str,
        lat: float,
        lon: float,
        zone_id: str,
        label: str,
        description: str,
        severity: str = "high",
    ) -> MemoryMatch | None:
        """Retrieve closest active non-expired false-positive memory obeying critical safety guards."""
        candidates = self.store.list_memories(site_id=site_id)
        if not candidates:
            return None

        doc_freq: dict[str, int] = {}
        for _, vec in candidates:
            for k in vec:
                doc_freq[k] = doc_freq.get(k, 0) + 1

        query_raw = _extract_features(f"{site_id} {zone_id} {label} {description}")
        query_vec = _apply_idf(query_raw, doc_freq, len(candidates))
        best_match: MemoryMatch | None = None
        best_score = -1.0

        for entry, stored_vec in candidates:
            if _is_expired(entry.expires_at):
                continue
            if severity == "critical" and not entry.allow_suppress_critical:
                continue

            dist_m = haversine_m(lat, lon, entry.lat, entry.lon)
            if dist_m > self.settings.memory_radius_m and entry.zone_id != zone_id:
                continue

            doc_vec = _apply_idf(stored_vec, doc_freq, len(candidates))
            cos_sim = _cosine(query_vec, doc_vec)
            label_bonus = 0.25 if entry.object_label == label else 0.0
            proximity_bonus = 0.15 * max(
                0.0, 1.0 - dist_m / max(self.settings.memory_radius_m, 1.0)
            )
            score = round(min(1.0, cos_sim + label_bonus + proximity_bonus), 3)

            if score >= self.settings.memory_similarity_threshold and score > best_score:
                best_score = score
                best_match = MemoryMatch(
                    memory_id=entry.memory_id,
                    site_id=entry.site_id,
                    zone_id=entry.zone_id,
                    lat=entry.lat,
                    lon=entry.lon,
                    object_label=entry.object_label,
                    operator_note=entry.operator_note,
                    distance_m=dist_m,
                    similarity=score,
                )

        if best_match is not None:
            self.store.increment_memory_hit(best_match.memory_id)

        return best_match
