import { useState } from "react";
import { CheckCircle2, Download, ShieldAlert, ShieldCheck } from "lucide-react";
import type { AuditVerification, LedgerEntry, MissionRecord } from "../types";
import { badgeClass, humanVerdictLabel } from "./MissionInspector";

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
    a.download = `droneops_audit_report_${new Date().toISOString().slice(0, 10)}.json`;
    a.click();
    URL.revokeObjectURL(url);
  };

  return (
    <div className="stack">
      <div className="panel">
        <div className="panel-head">
          <span className="panel-title">
            <ShieldCheck size={17} color="var(--accent)" /> Tamper-Evident Append-Only Audit Ledger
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
              {checking ? "Verifying..." : "Verify Entire Hash Chain"}
            </button>
            <button type="button" className="btn btn-sm" onClick={exportReport}>
              <Download size={14} /> Export JSON Report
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
                  {verification.valid ? "Cryptographic Chain Intact" : "Tampering Detected"} ·{" "}
                  {verification.checked_missions} mission(s) · {verification.checked_ledger_entries ?? ledgerEntries.length} ledger block(s)
                </div>
                <div className="mono" style={{ fontSize: 12.5, color: "var(--subtext)", marginTop: 2 }}>
                  {verification.details}
                </div>
              </div>
            </div>
          ) : (
            <div className="empty-state">
              Click Verify Entire Hash Chain to confirm every flight record and ledger block from GENESIS.
            </div>
          )}
        </div>
      </div>

      <div className="two-col">
        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">Append-Only Ledger Blocks ({ledgerEntries.length})</span>
          </div>
          <div className="panel-body stack">
            {ledgerEntries.length === 0 ? (
              <div className="empty-state">No ledger blocks recorded yet.</div>
            ) : (
              ledgerEntries.slice(0, 25).map((blk) => (
                <div key={blk.entry_id} className="card">
                  <div
                    style={{
                      display: "flex",
                      justifyContent: "space-between",
                      alignItems: "center",
                      flexWrap: "wrap",
                      gap: 8,
                    }}
                  >
                    <div style={{ display: "flex", alignItems: "center", gap: 8 }}>
                      <span className="badge badge-info mono">#{blk.seq} {blk.entry_type}</span>
                      {blk.mission_id && (
                        <span className="mono" style={{ fontSize: 12, color: "var(--subtext)" }}>
                          {blk.mission_id}
                        </span>
                      )}
                    </div>
                    <span className="mono" style={{ fontSize: 11.5, color: "var(--subtext)" }}>
                      {blk.actor}
                    </span>
                  </div>
                  <div className="mono" style={{ fontSize: 11.5, color: "var(--subtext)", marginTop: 6 }}>
                    prev={blk.prev_hash.slice(0, 14)} → hash={blk.entry_hash.slice(0, 24)}...
                  </div>
                </div>
              ))
            )}
          </div>
        </div>

        <div className="panel">
          <div className="panel-head">
            <span className="panel-title">Recorded Missions ({missions.length})</span>
          </div>
          <div className="panel-body stack">
            {missions.length === 0 ? (
              <div className="empty-state">No flights recorded yet.</div>
            ) : (
              missions.map((m) => (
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
                      <span className={badgeClass(m.final_verdict)}>
                        {humanVerdictLabel(m.final_verdict)}
                      </span>
                      <strong style={{ fontSize: 14 }}>{m.alarm.zone_id}</strong>
                      <span className="mono" style={{ fontSize: 12, color: "var(--subtext)" }}>
                        {m.mission_id}
                      </span>
                    </div>
                    <span className="mono" style={{ fontSize: 11.5, color: "var(--subtext)" }}>
                      {m.created_at}
                    </span>
                  </div>
                  <div className="mono" style={{ fontSize: 11.5, color: "var(--subtext)", marginTop: 6 }}>
                    prev={m.prev_audit_sha256.slice(0, 16)} → seal={m.audit_sha256.slice(0, 24)}...
                  </div>
                </div>
              ))
            )}
          </div>
        </div>
      </div>
    </div>
  );
}
