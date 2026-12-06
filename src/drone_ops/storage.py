"""SQLite persistence layer for Sites, Missions (Hash-Chained), Spatial RAG, Fleet Config, and Flinks."""

from __future__ import annotations

import json
import sqlite3
import threading
from contextlib import closing
from pathlib import Path
from typing import Any

from drone_ops.models import (
    AuditEvent,
    FleetConfig,
    FlinkDelivery,
    LedgerEntry,
    MemoryEntry,
    MissionRecord,
    SiteProfile,
)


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
        with self._lock, closing(self._connect()) as conn:
            conn.executescript(
                """
                CREATE TABLE IF NOT EXISTS sites (
                    site_id TEXT PRIMARY KEY,
                    name TEXT NOT NULL,
                    payload_json TEXT NOT NULL,
                    created_at TEXT NOT NULL DEFAULT (datetime('now'))
                );

                CREATE TABLE IF NOT EXISTS missions (
                    seq INTEGER PRIMARY KEY AUTOINCREMENT,
                    mission_id TEXT UNIQUE NOT NULL,
                    site_id TEXT NOT NULL,
                    created_at TEXT NOT NULL,
                    final_verdict TEXT NOT NULL,
                    zone_id TEXT NOT NULL,
                    prev_audit_sha256 TEXT NOT NULL,
                    audit_sha256 TEXT NOT NULL,
                    payload_json TEXT NOT NULL
                );
                CREATE INDEX IF NOT EXISTS idx_missions_created
                    ON missions(created_at DESC, seq DESC);

                CREATE TABLE IF NOT EXISTS spatial_memory (
                    memory_id TEXT PRIMARY KEY,
                    site_id TEXT NOT NULL,
                    zone_id TEXT NOT NULL,
                    lat REAL NOT NULL,
                    lon REAL NOT NULL,
                    object_label TEXT NOT NULL,
                    operator_note TEXT NOT NULL,
                    vector_json TEXT NOT NULL,
                    ttl_hours REAL,
                    expires_at TEXT,
                    hit_count INTEGER NOT NULL DEFAULT 0,
                    allow_suppress_critical INTEGER NOT NULL DEFAULT 0,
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

                CREATE TABLE IF NOT EXISTS fleet_config (
                    id INTEGER PRIMARY KEY CHECK (id = 1),
                    payload_json TEXT NOT NULL
                );

                CREATE TABLE IF NOT EXISTS audit_events (
                    event_id TEXT PRIMARY KEY,
                    event_type TEXT NOT NULL,
                    actor TEXT NOT NULL,
                    details_json TEXT NOT NULL,
                    created_at TEXT NOT NULL
                );

                CREATE TABLE IF NOT EXISTS audit_ledger (
                    seq INTEGER PRIMARY KEY AUTOINCREMENT,
                    entry_id TEXT UNIQUE NOT NULL,
                    entry_type TEXT NOT NULL,
                    mission_id TEXT,
                    site_id TEXT,
                    actor TEXT NOT NULL,
                    prev_hash TEXT NOT NULL,
                    entry_hash TEXT NOT NULL,
                    payload_json TEXT NOT NULL,
                    created_at TEXT NOT NULL
                );
                """
            )
            self._migrate_legacy_tables(conn)
            conn.commit()

    def _migrate_legacy_tables(self, conn: sqlite3.Connection) -> None:
        """Upgrade v1 SQLite tables in-place if an older `ops.db` exists on disk."""
        m_cols = {r["name"] for r in conn.execute("PRAGMA table_info(missions)").fetchall()}
        if not {"seq", "site_id", "prev_audit_sha256", "audit_sha256"}.issubset(m_cols):
            legacy_rows = conn.execute(
                "SELECT mission_id, created_at, final_verdict, zone_id, payload_json FROM missions ORDER BY created_at ASC"
            ).fetchall()
            conn.execute("DROP TABLE missions;")
            conn.execute(
                """
                CREATE TABLE missions (
                    seq INTEGER PRIMARY KEY AUTOINCREMENT,
                    mission_id TEXT UNIQUE NOT NULL,
                    site_id TEXT NOT NULL,
                    created_at TEXT NOT NULL,
                    final_verdict TEXT NOT NULL,
                    zone_id TEXT NOT NULL,
                    prev_audit_sha256 TEXT NOT NULL,
                    audit_sha256 TEXT NOT NULL,
                    payload_json TEXT NOT NULL
                );
                """
            )
            conn.execute(
                "CREATE INDEX IF NOT EXISTS idx_missions_created ON missions(created_at DESC, seq DESC);"
            )
            for row in legacy_rows:
                payload = json.loads(row["payload_json"])
                conn.execute(
                    """
                    INSERT INTO missions
                        (mission_id, site_id, created_at, final_verdict, zone_id, prev_audit_sha256, audit_sha256, payload_json)
                    VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                    """,
                    (
                        row["mission_id"],
                        payload.get("site_id", "rotterdam_refinery"),
                        row["created_at"],
                        row["final_verdict"],
                        row["zone_id"],
                        payload.get("prev_audit_sha256", "GENESIS"),
                        payload.get("audit_sha256", ""),
                        row["payload_json"],
                    ),
                )

        s_cols = {r["name"] for r in conn.execute("PRAGMA table_info(spatial_memory)").fetchall()}
        if "site_id" not in s_cols:
            conn.execute(
                "ALTER TABLE spatial_memory ADD COLUMN site_id TEXT NOT NULL DEFAULT 'rotterdam_refinery';"
            )
        if "ttl_hours" not in s_cols:
            conn.execute("ALTER TABLE spatial_memory ADD COLUMN ttl_hours REAL;")
        if "expires_at" not in s_cols:
            conn.execute("ALTER TABLE spatial_memory ADD COLUMN expires_at TEXT;")
        if "hit_count" not in s_cols:
            conn.execute(
                "ALTER TABLE spatial_memory ADD COLUMN hit_count INTEGER NOT NULL DEFAULT 0;"
            )
        if "allow_suppress_critical" not in s_cols:
            conn.execute(
                "ALTER TABLE spatial_memory ADD COLUMN allow_suppress_critical INTEGER NOT NULL DEFAULT 0;"
            )

    # ── Sites ────────────────────────────────────────────────────────────────

    def save_site(self, site: SiteProfile) -> None:
        with self._lock, closing(self._connect()) as conn:
            conn.execute(
                """
                INSERT OR REPLACE INTO sites (site_id, name, payload_json)
                VALUES (?, ?, ?)
                """,
                (site.site_id, site.name, site.model_dump_json()),
            )
            conn.commit()

    def get_site(self, site_id: str) -> SiteProfile | None:
        with self._lock, closing(self._connect()) as conn:
            row = conn.execute(
                "SELECT payload_json FROM sites WHERE site_id = ?",
                (site_id,),
            ).fetchone()
        if not row:
            return None
        return SiteProfile.model_validate_json(row["payload_json"])

    def list_sites(self) -> list[SiteProfile]:
        with self._lock, closing(self._connect()) as conn:
            rows = conn.execute("SELECT payload_json FROM sites ORDER BY rowid ASC").fetchall()
        return [SiteProfile.model_validate_json(r["payload_json"]) for r in rows]

    def delete_site(self, site_id: str) -> bool:
        with self._lock, closing(self._connect()) as conn:
            cur = conn.execute("DELETE FROM sites WHERE site_id = ?", (site_id,))
            conn.commit()
            return cur.rowcount > 0

    # ── Fleet Config ─────────────────────────────────────────────────────────

    def get_fleet_config(self) -> FleetConfig | None:
        with self._lock, closing(self._connect()) as conn:
            row = conn.execute("SELECT payload_json FROM fleet_config WHERE id = 1").fetchone()
        if not row:
            return None
        return FleetConfig.model_validate_json(row["payload_json"])

    def save_fleet_config(self, cfg: FleetConfig) -> None:
        with self._lock, closing(self._connect()) as conn:
            conn.execute(
                "INSERT OR REPLACE INTO fleet_config (id, payload_json) VALUES (1, ?)",
                (cfg.model_dump_json(),),
            )
            conn.commit()

    # ── Missions & Hash Chain ────────────────────────────────────────────────

    def get_latest_audit_hash(self) -> str:
        with self._lock, closing(self._connect()) as conn:
            row = conn.execute(
                """
                SELECT audit_sha256 FROM missions
                WHERE prev_audit_sha256 != 'PENDING' AND final_verdict != 'AWAITING_APPROVAL'
                ORDER BY seq DESC LIMIT 1
                """
            ).fetchone()
        return str(row["audit_sha256"]) if row else "GENESIS"

    def save_mission(self, mission: MissionRecord) -> None:
        with self._lock, closing(self._connect()) as conn:
            existing = conn.execute(
                "SELECT seq, prev_audit_sha256, final_verdict FROM missions WHERE mission_id = ?",
                (mission.mission_id,),
            ).fetchone()
            if existing:
                was_pending = (
                    existing["prev_audit_sha256"] == "PENDING"
                    or existing["final_verdict"] == "AWAITING_APPROVAL"
                )
                now_finalized = (
                    mission.prev_audit_sha256 != "PENDING"
                    and mission.final_verdict != "AWAITING_APPROVAL"
                )
                if was_pending and now_finalized:
                    # Promote from pending slot to the tip of the finalized chronological chain
                    conn.execute("DELETE FROM missions WHERE mission_id = ?", (mission.mission_id,))
                    conn.execute(
                        """
                        INSERT INTO missions
                            (mission_id, site_id, created_at, final_verdict, zone_id,
                             prev_audit_sha256, audit_sha256, payload_json)
                        VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                        """,
                        (
                            mission.mission_id,
                            mission.site_id,
                            mission.created_at,
                            mission.final_verdict,
                            mission.alarm.zone_id,
                            mission.prev_audit_sha256,
                            mission.audit_sha256,
                            mission.model_dump_json(),
                        ),
                    )
                else:
                    conn.execute(
                        """
                        UPDATE missions
                        SET site_id = ?, created_at = ?, final_verdict = ?, zone_id = ?,
                            prev_audit_sha256 = ?, audit_sha256 = ?, payload_json = ?
                        WHERE mission_id = ?
                        """,
                        (
                            mission.site_id,
                            mission.created_at,
                            mission.final_verdict,
                            mission.alarm.zone_id,
                            mission.prev_audit_sha256,
                            mission.audit_sha256,
                            mission.model_dump_json(),
                            mission.mission_id,
                        ),
                    )
            else:
                conn.execute(
                    """
                    INSERT INTO missions
                        (mission_id, site_id, created_at, final_verdict, zone_id,
                         prev_audit_sha256, audit_sha256, payload_json)
                    VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                    """,
                    (
                        mission.mission_id,
                        mission.site_id,
                        mission.created_at,
                        mission.final_verdict,
                        mission.alarm.zone_id,
                        mission.prev_audit_sha256,
                        mission.audit_sha256,
                        mission.model_dump_json(),
                    ),
                )
            conn.commit()

    def get_mission_by_idempotency_key(self, idempotency_key: str) -> MissionRecord | None:
        with self._lock, closing(self._connect()) as conn:
            rows = conn.execute(
                "SELECT payload_json FROM missions WHERE payload_json LIKE ? ORDER BY seq DESC LIMIT 10",
                (f"%{idempotency_key}%",),
            ).fetchall()
        for r in rows:
            m = MissionRecord.model_validate_json(r["payload_json"])
            if m.alarm.idempotency_key == idempotency_key:
                return m
        return None

    def get_mission(self, mission_id: str) -> MissionRecord | None:
        with self._lock, closing(self._connect()) as conn:
            row = conn.execute(
                "SELECT payload_json FROM missions WHERE mission_id = ?",
                (mission_id,),
            ).fetchone()
        if not row:
            return None
        return MissionRecord.model_validate_json(row["payload_json"])

    def list_missions(self, limit: int = 50, site_id: str | None = None) -> list[MissionRecord]:
        with self._lock, closing(self._connect()) as conn:
            if site_id:
                rows = conn.execute(
                    "SELECT payload_json FROM missions WHERE site_id = ? ORDER BY seq DESC LIMIT ?",
                    (site_id, limit),
                ).fetchall()
            else:
                rows = conn.execute(
                    "SELECT payload_json FROM missions ORDER BY seq DESC LIMIT ?",
                    (limit,),
                ).fetchall()
        return [MissionRecord.model_validate_json(r["payload_json"]) for r in rows]

    def list_missions_chronological(self) -> list[MissionRecord]:
        with self._lock, closing(self._connect()) as conn:
            rows = conn.execute(
                "SELECT payload_json FROM missions ORDER BY seq ASC"
            ).fetchall()
        return [MissionRecord.model_validate_json(r["payload_json"]) for r in rows]

    def list_mission_payloads_chronological(self) -> list[dict[str, Any]]:
        """Return SQL column metadata paired with the exact raw JSON dict sealed at mission write time."""
        with self._lock, closing(self._connect()) as conn:
            rows = conn.execute(
                """
                SELECT mission_id, site_id, final_verdict, prev_audit_sha256, audit_sha256, payload_json
                FROM missions ORDER BY seq ASC
                """
            ).fetchall()
        return [
            {
                "mission_id": str(r["mission_id"]),
                "site_id": str(r["site_id"]),
                "final_verdict": str(r["final_verdict"]),
                "prev_audit_sha256": str(r["prev_audit_sha256"]),
                "audit_sha256": str(r["audit_sha256"]),
                "payload": json.loads(r["payload_json"]),
            }
            for r in rows
        ]

    def get_stats(self) -> dict[str, int]:
        with self._lock, closing(self._connect()) as conn:
            rows = conn.execute(
                "SELECT final_verdict, COUNT(*) AS cnt FROM missions GROUP BY final_verdict"
            ).fetchall()
            all_rows = conn.execute("SELECT payload_json FROM missions").fetchall()
            mem_cnt = conn.execute("SELECT COUNT(*) AS cnt FROM spatial_memory").fetchone()["cnt"]
            vms_cnt = conn.execute("SELECT COUNT(*) AS cnt FROM mock_vms_events").fetchone()["cnt"]

        counts = {r["final_verdict"]: int(r["cnt"]) for r in rows}
        detours = 0
        recoveries = 0
        for r in all_rows:
            payload = json.loads(r["payload_json"])
            fp = payload.get("flight_plan")
            if fp and fp.get("detour_applied"):
                detours += 1
            if payload.get("recovery_attempts"):
                recoveries += 1

        total = sum(counts.values())
        return {
            "total_missions": total,
            "verified_incidents": counts.get("VERIFIED_INCIDENT", 0),
            "suppressed_false_positives": counts.get("SUPPRESSED_FALSE_POSITIVE", 0),
            "perception_holds": counts.get("PERCEPTION_HOLD", 0),
            "aborted_preflight": counts.get("ABORTED_PREFLIGHT", 0),
            "awaiting_approval": counts.get("AWAITING_APPROVAL", 0),
            "rejected_by_operator": counts.get("REJECTED_BY_OPERATOR", 0),
            "estop_aborted": counts.get("ESTOP_ABORTED", 0),
            "all_clear": counts.get("ALL_CLEAR", 0),
            "nfz_detours": detours,
            "auto_recoveries": recoveries,
            "spatial_memories": int(mem_cnt),
            "vms_deliveries": int(vms_cnt),
        }

    # ── Spatial-Temporal Memory ──────────────────────────────────────────────

    def add_memory(self, entry: MemoryEntry, vector: dict[str, float]) -> None:
        with self._lock, closing(self._connect()) as conn:
            conn.execute(
                """
                INSERT OR REPLACE INTO spatial_memory
                    (memory_id, site_id, zone_id, lat, lon, object_label, operator_note,
                     vector_json, ttl_hours, expires_at, hit_count, allow_suppress_critical, created_at)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    entry.memory_id,
                    entry.site_id,
                    entry.zone_id,
                    entry.lat,
                    entry.lon,
                    entry.object_label,
                    entry.operator_note,
                    json.dumps(vector),
                    entry.ttl_hours,
                    entry.expires_at,
                    entry.hit_count,
                    1 if entry.allow_suppress_critical else 0,
                    entry.created_at,
                ),
            )
            conn.commit()

    def increment_memory_hit(self, memory_id: str) -> None:
        with self._lock, closing(self._connect()) as conn:
            conn.execute(
                "UPDATE spatial_memory SET hit_count = hit_count + 1 WHERE memory_id = ?",
                (memory_id,),
            )
            conn.commit()

    def list_memories(
        self, site_id: str | None = None
    ) -> list[tuple[MemoryEntry, dict[str, float]]]:
        with self._lock, closing(self._connect()) as conn:
            if site_id:
                rows = conn.execute(
                    "SELECT * FROM spatial_memory WHERE site_id = ? ORDER BY created_at DESC",
                    (site_id,),
                ).fetchall()
            else:
                rows = conn.execute(
                    "SELECT * FROM spatial_memory ORDER BY created_at DESC"
                ).fetchall()
        results: list[tuple[MemoryEntry, dict[str, float]]] = []
        for row in rows:
            entry = MemoryEntry(
                memory_id=row["memory_id"],
                site_id=row["site_id"],
                zone_id=row["zone_id"],
                lat=row["lat"],
                lon=row["lon"],
                object_label=row["object_label"],
                operator_note=row["operator_note"],
                ttl_hours=row["ttl_hours"],
                expires_at=row["expires_at"],
                hit_count=row["hit_count"],
                allow_suppress_critical=bool(row["allow_suppress_critical"]),
                created_at=row["created_at"],
            )
            vector = json.loads(row["vector_json"])
            results.append((entry, vector))
        return results

    def delete_memory(self, memory_id: str) -> bool:
        with self._lock, closing(self._connect()) as conn:
            cur = conn.execute(
                "DELETE FROM spatial_memory WHERE memory_id = ?",
                (memory_id,),
            )
            conn.commit()
            return cur.rowcount > 0

    # ── Outbound Flinks & Audit Events ───────────────────────────────────────

    def save_vms_event(self, delivery: FlinkDelivery) -> None:
        with self._lock, closing(self._connect()) as conn:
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
            conn.commit()

    def list_vms_events(self, limit: int = 50) -> list[dict[str, Any]]:
        with self._lock, closing(self._connect()) as conn:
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

    def log_audit_event(self, event: AuditEvent) -> None:
        with self._lock, closing(self._connect()) as conn:
            conn.execute(
                """
                INSERT INTO audit_events (event_id, event_type, actor, details_json, created_at)
                VALUES (?, ?, ?, ?, ?)
                """,
                (
                    event.event_id,
                    event.event_type,
                    event.actor,
                    json.dumps(event.details),
                    event.created_at,
                ),
            )
            conn.commit()

    def list_audit_events(self, limit: int = 50) -> list[AuditEvent]:
        with self._lock, closing(self._connect()) as conn:
            rows = conn.execute(
                "SELECT * FROM audit_events ORDER BY created_at DESC LIMIT ?",
                (limit,),
            ).fetchall()
        return [
            AuditEvent(
                event_id=r["event_id"],
                event_type=r["event_type"],
                actor=r["actor"],
                details=json.loads(r["details_json"]),
                created_at=r["created_at"],
            )
            for r in rows
        ]

    # ── Append-Only Cryptographic Audit Ledger ───────────────────────────────

    def get_latest_ledger_hash(self) -> str:
        with self._lock, closing(self._connect()) as conn:
            row = conn.execute(
                "SELECT entry_hash FROM audit_ledger ORDER BY seq DESC LIMIT 1"
            ).fetchone()
        return str(row["entry_hash"]) if row else "GENESIS"

    def append_ledger_entry(self, entry: LedgerEntry) -> LedgerEntry:
        with self._lock, closing(self._connect()) as conn:
            cur = conn.execute(
                """
                INSERT INTO audit_ledger
                    (entry_id, entry_type, mission_id, site_id, actor, prev_hash, entry_hash, payload_json, created_at)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    entry.entry_id,
                    entry.entry_type,
                    entry.mission_id,
                    entry.site_id,
                    entry.actor,
                    entry.prev_hash,
                    entry.entry_hash,
                    json.dumps(entry.payload, sort_keys=True, separators=(",", ":")),
                    entry.created_at,
                ),
            )
            conn.commit()
            return entry.model_copy(update={"seq": int(cur.lastrowid or 0)})

    def list_ledger_entries(self, limit: int = 100) -> list[LedgerEntry]:
        with self._lock, closing(self._connect()) as conn:
            rows = conn.execute(
                "SELECT * FROM audit_ledger ORDER BY seq DESC LIMIT ?",
                (limit,),
            ).fetchall()
        return [
            LedgerEntry(
                seq=int(r["seq"]),
                entry_id=r["entry_id"],
                entry_type=r["entry_type"],
                mission_id=r["mission_id"],
                site_id=r["site_id"],
                actor=r["actor"],
                prev_hash=r["prev_hash"],
                entry_hash=r["entry_hash"],
                payload=json.loads(r["payload_json"]),
                created_at=r["created_at"],
            )
            for r in rows
        ]

    def list_ledger_chronological(self) -> list[LedgerEntry]:
        with self._lock, closing(self._connect()) as conn:
            rows = conn.execute("SELECT * FROM audit_ledger ORDER BY seq ASC").fetchall()
        return [
            LedgerEntry(
                seq=int(r["seq"]),
                entry_id=r["entry_id"],
                entry_type=r["entry_type"],
                mission_id=r["mission_id"],
                site_id=r["site_id"],
                actor=r["actor"],
                prev_hash=r["prev_hash"],
                entry_hash=r["entry_hash"],
                payload=json.loads(r["payload_json"]),
                created_at=r["created_at"],
            )
            for r in rows
        ]

    def clear_all(self, keep_sites: bool = True) -> None:
        with self._lock, closing(self._connect()) as conn:
            conn.executescript(
                """
                DELETE FROM missions;
                DELETE FROM spatial_memory;
                DELETE FROM mock_vms_events;
                DELETE FROM audit_events;
                DELETE FROM audit_ledger;
                """
            )
            if not keep_sites:
                conn.execute("DELETE FROM sites;")
                conn.execute("DELETE FROM fleet_config;")
            conn.commit()
