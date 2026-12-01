"""SQLite persistence layer for missions, spatial RAG memory, and outbound Flink VMS events."""

from __future__ import annotations

import json
import sqlite3
import threading
from pathlib import Path
from typing import Any

from drone_ops.models import FlinkDelivery, MemoryEntry, MissionRecord


class OpsStore:
    """Thread-safe local SQLite store designed for On-Prem X2 air-gapped operation."""

    def __init__(self, db_path: Path) -> None:
        self.db_path = db_path
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        self._init_schema()

    def _connect(self) -> sqlite3.Connection:
        conn = sqlite3.connect(self.db_path, check_same_thread=False)
        conn.row_factory = sqlite3.Row
        conn.execute("PRAGMA journal_mode=WAL;")
        conn.execute("PRAGMA synchronous=NORMAL;")
        return conn

    def _init_schema(self) -> None:
        with self._lock, self._connect() as conn:
            conn.executescript(
                """
                CREATE TABLE IF NOT EXISTS missions (
                    mission_id TEXT PRIMARY KEY,
                    created_at TEXT NOT NULL,
                    final_verdict TEXT NOT NULL,
                    zone_id TEXT NOT NULL,
                    payload_json TEXT NOT NULL
                );
                CREATE INDEX IF NOT EXISTS idx_missions_created
                    ON missions(created_at DESC);

                CREATE TABLE IF NOT EXISTS spatial_memory (
                    memory_id TEXT PRIMARY KEY,
                    zone_id TEXT NOT NULL,
                    lat REAL NOT NULL,
                    lon REAL NOT NULL,
                    object_label TEXT NOT NULL,
                    operator_note TEXT NOT NULL,
                    vector_json TEXT NOT NULL,
                    created_at TEXT NOT NULL
                );

                CREATE TABLE IF NOT EXISTS mock_vms_events (
                    delivery_id TEXT PRIMARY KEY,
                    mission_id TEXT NOT NULL,
                    event_type TEXT NOT NULL,
                    status_code INTEGER NOT NULL,
                    signature_sha256 TEXT NOT NULL,
                    payload_json TEXT NOT NULL,
                    created_at TEXT NOT NULL
                );
                CREATE INDEX IF NOT EXISTS idx_vms_created
                    ON mock_vms_events(created_at DESC);
                """
            )

    def save_mission(self, mission: MissionRecord) -> None:
        with self._lock, self._connect() as conn:
            conn.execute(
                """
                INSERT OR REPLACE INTO missions
                    (mission_id, created_at, final_verdict, zone_id, payload_json)
                VALUES (?, ?, ?, ?, ?)
                """,
                (
                    mission.mission_id,
                    mission.created_at,
                    mission.final_verdict,
                    mission.alarm.zone_id,
                    mission.model_dump_json(),
                ),
            )

    def get_mission(self, mission_id: str) -> MissionRecord | None:
        with self._lock, self._connect() as conn:
            row = conn.execute(
                "SELECT payload_json FROM missions WHERE mission_id = ?",
                (mission_id,),
            ).fetchone()
        if not row:
            return None
        return MissionRecord.model_validate_json(row["payload_json"])

    def list_missions(self, limit: int = 50) -> list[MissionRecord]:
        with self._lock, self._connect() as conn:
            rows = conn.execute(
                "SELECT payload_json FROM missions ORDER BY created_at DESC LIMIT ?",
                (limit,),
            ).fetchall()
        return [MissionRecord.model_validate_json(r["payload_json"]) for r in rows]

    def get_stats(self) -> dict[str, int]:
        with self._lock, self._connect() as conn:
            rows = conn.execute(
                "SELECT final_verdict, COUNT(*) AS cnt FROM missions GROUP BY final_verdict"
            ).fetchall()
            mem_cnt = conn.execute("SELECT COUNT(*) AS cnt FROM spatial_memory").fetchone()["cnt"]
            vms_cnt = conn.execute("SELECT COUNT(*) AS cnt FROM mock_vms_events").fetchone()["cnt"]

        counts = {r["final_verdict"]: int(r["cnt"]) for r in rows}
        total = sum(counts.values())
        return {
            "total_missions": total,
            "verified_incidents": counts.get("VERIFIED_INCIDENT", 0),
            "suppressed_false_positives": counts.get("SUPPRESSED_FALSE_POSITIVE", 0),
            "perception_holds": counts.get("PERCEPTION_HOLD", 0),
            "aborted_preflight": counts.get("ABORTED_PREFLIGHT", 0),
            "all_clear": counts.get("ALL_CLEAR", 0),
            "spatial_memories": int(mem_cnt),
            "vms_deliveries": int(vms_cnt),
        }

    def add_memory(self, entry: MemoryEntry, vector: dict[str, float]) -> None:
        with self._lock, self._connect() as conn:
            conn.execute(
                """
                INSERT OR REPLACE INTO spatial_memory
                    (memory_id, zone_id, lat, lon, object_label, operator_note, vector_json, created_at)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    entry.memory_id,
                    entry.zone_id,
                    entry.lat,
                    entry.lon,
                    entry.object_label,
                    entry.operator_note,
                    json.dumps(vector),
                    entry.created_at,
                ),
            )

    def list_memories(self) -> list[tuple[MemoryEntry, dict[str, float]]]:
        with self._lock, self._connect() as conn:
            rows = conn.execute(
                "SELECT * FROM spatial_memory ORDER BY created_at DESC"
            ).fetchall()
        results: list[tuple[MemoryEntry, dict[str, float]]] = []
        for row in rows:
            entry = MemoryEntry(
                memory_id=row["memory_id"],
                zone_id=row["zone_id"],
                lat=row["lat"],
                lon=row["lon"],
                object_label=row["object_label"],
                operator_note=row["operator_note"],
                created_at=row["created_at"],
            )
            vector = json.loads(row["vector_json"])
            results.append((entry, vector))
        return results

    def delete_memory(self, memory_id: str) -> bool:
        with self._lock, self._connect() as conn:
            cur = conn.execute(
                "DELETE FROM spatial_memory WHERE memory_id = ?",
                (memory_id,),
            )
            return cur.rowcount > 0

    def save_vms_event(self, delivery: FlinkDelivery) -> None:
        with self._lock, self._connect() as conn:
            conn.execute(
                """
                INSERT OR REPLACE INTO mock_vms_events
                    (delivery_id, mission_id, event_type, status_code, signature_sha256, payload_json, created_at)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    delivery.delivery_id,
                    delivery.mission_id,
                    delivery.event_type,
                    delivery.status_code,
                    delivery.signature_sha256,
                    json.dumps(delivery.payload),
                    delivery.timestamp,
                ),
            )

    def list_vms_events(self, limit: int = 50) -> list[dict[str, Any]]:
        with self._lock, self._connect() as conn:
            rows = conn.execute(
                "SELECT * FROM mock_vms_events ORDER BY created_at DESC LIMIT ?",
                (limit,),
            ).fetchall()
        return [
            {
                "delivery_id": row["delivery_id"],
                "mission_id": row["mission_id"],
                "event_type": row["event_type"],
                "status_code": row["status_code"],
                "signature_sha256": row["signature_sha256"],
                "payload": json.loads(row["payload_json"]),
                "created_at": row["created_at"],
            }
            for row in rows
        ]

    def clear_all(self) -> None:
        with self._lock, self._connect() as conn:
            conn.executescript(
                """
                DELETE FROM missions;
                DELETE FROM spatial_memory;
                DELETE FROM mock_vms_events;
                """
            )
