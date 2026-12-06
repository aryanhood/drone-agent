import { useState } from "react";
import { CheckCircle2, Download, ShieldAlert, ShieldCheck } from "lucide-react";
import { humanVerdict } from "../humanize";
import type { AuditVerification, LedgerEntry, MissionRecord } from "../types";
import { badgeClass } from "./MissionInspector";

interface AuditViewProps {
  verification: AuditVerification | null;
  missions: MissionRecord[];
  ledgerEntries: LedgerEntry[];
  stats: Record<string, number>;
  onVerifyNow: () => Promise<void>;
}

export function AuditView({
  verification,
  missions,
  ledgerEntries,
  stats,
  onVerifyNow,
}: AuditViewProps) {
  const [checking, setChecking] = useState(false);

  const exportReport = () => {
    const blob = new Blob(
      [JSON.stringify({ verification, stats, ledgerEntries, missions }, null, 2)],
      { type: "application/json" }
    );
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `droneops_flight_records_${new Date().toISOString().slice(0, 10)}.json`;
    a.click();
    URL.revokeObjectURL(url);
  };

  return (
    <div className="stack">
      <div className="panel">
        <div className="panel-head">
          <span className="panel-title">
            <ShieldCheck size={17} color="var(--accent)" /> Safety &amp; Flight Records
          </span>
          <div style={{ display: "flex", gap: 10 }}>
            <button
              type="button"
              className="btn btn-primary btn-sm"
              disabled={checking}
              onClick={async () => {
                setChecking(true);
                try {
                  await onVerifyNow();
                } finally {
                  setChecking(false);
                }
              }}
            >
              {checking ? "Checking..." : "Check All Records"}
            </button>
            <button type="button" className="btn btn-sm" onClick={exportReport}>
              <Download size={14} /> Download Report
            </button>
          </div>
        </div>
        <div className="panel-body">
          {verification ? (
            <div
              className="card"
              style={{
                borderColor: verification.valid ? "var(--success)" : "var(--danger)",
                background: verification.valid ? "var(--success-soft)" : "var(--danger-soft)",
                display: "flex",
                alignItems: "center",
                gap: 14,
              }}
            >
              {verification.valid ? (
                <CheckCircle2 size={28} color="var(--success)" />
              ) : (
                <ShieldAlert size={28} color="var(--danger)" />
              )}
              <div>
                <div style={{ fontWeight: 700, fontSize: 15 }}>
                  {verification.valid
                    ? "All records verified — nothing has been altered"
                    : "Record mismatch found"}
                </div>
                <div style={{ fontSize: 13, color: "var(--subtext)", marginTop: 2 }}>
                  {verification.checked_missions} past flight(s) checked safely.
                </div>
              </div>
            </div>
          ) : (
            <div className="empty-state">
              Click Check All Records to confirm every flight log is intact.
            </div>
          )}
        </div>
      </div>

      <div className="panel">
        <div className="panel-head">
          <span className="panel-title">Past Flights ({missions.length})</span>
        </div>
        <div className="panel-body stack">
          {missions.length === 0 ? (
            <div className="empty-state">No flights recorded yet.</div>
          ) : (
            missions.map((m) => {
              const v = humanVerdict(m.final_verdict);
              return (
                <div key={m.mission_id} className="card">
                  <div
                    style={{
                      display: "flex",
                      justifyContent: "space-between",
                      alignItems: "center",
                      flexWrap: "wrap",
                      gap: 10,
                    }}
                  >
                    <div style={{ display: "flex", alignItems: "center", gap: 10, flexWrap: "wrap" }}>
                      <span className={badgeClass(m.final_verdict)}>{v.label}</span>
                      <strong style={{ fontSize: 14 }}>
                        {m.alarm.zone_id.replace(/_/g, " ")}
                      </strong>
                    </div>
                    <span style={{ fontSize: 12.5, color: "var(--subtext)" }}>
                      {new Date(m.created_at).toLocaleString()}
                    </span>
                  </div>
                  <div style={{ fontSize: 13, color: "var(--subtext)", marginTop: 6 }}>
                    Battery left: {m.telemetry.battery_pct}% · Wind: {m.telemetry.wind_kmh} km/h
                  </div>
                </div>
              );
            })
          )}
        </div>
      </div>

      <details className="card">
        <summary style={{ cursor: "pointer", fontWeight: 700, fontSize: 13.5, color: "var(--subtext)" }}>
          Technical integrity details (for auditors)
        </summary>
        <div className="stack" style={{ marginTop: 12 }}>
          {verification && (
            <div className="mono" style={{ fontSize: 12, color: "var(--subtext)" }}>
              {verification.details}
            </div>
          )}
          {ledgerEntries.slice(0, 20).map((blk) => (
            <div key={blk.entry_id} className="card">
              <div className="mono" style={{ fontSize: 12 }}>
                #{blk.seq} {blk.entry_type} · {blk.actor}
              </div>
              <div className="mono" style={{ fontSize: 11.5, color: "var(--subtext)", marginTop: 4 }}>
                prev={blk.prev_hash.slice(0, 14)} → hash={blk.entry_hash.slice(0, 24)}...
              </div>
            </div>
          ))}
        </div>
      </details>
    </div>
  );
}
