"""Real 100-query Pinecone + Gemini + LangSmith RAG ingestion & untuned evaluation."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Any

from skycrew.config import load_config
from skycrew.rag.pinecone_store import PineconeStore
from skycrew.rag.qa import RagAnswer, SopRagAssistant


def _fact_matches(answer: str, expected_facts: list[str]) -> bool:
    if not expected_facts:
        return True
    lower = answer.lower()
    for fact_expr in expected_facts:
        alternatives = [alt.strip().lower() for alt in fact_expr.split("|") if alt.strip()]
        if not any(alt in lower for alt in alternatives):
            return False
    return True


def score_query_result(item: dict[str, Any], rag_answer: RagAnswer) -> dict[str, Any]:
    """Deterministically score retrieval hit, answer accuracy, and source groundedness."""
    answerable = bool(item["answerable"])
    expected_sources: list[str] = list(item.get("expected_sources", []))
    expected_facts: list[str] = list(item.get("expected_facts", []))

    retrieved_set = set(rag_answer.retrieved_sources)
    cited_set = set(rag_answer.citations)
    fabricated_citations = sorted(cited_set - retrieved_set)

    if answerable:
        retrieval_hit = any(src in retrieved_set for src in expected_sources)
        fact_match = _fact_matches(rag_answer.answer, expected_facts)
        accurate = fact_match and not rag_answer.abstained
        valid_expected_citation = any(
            (src in cited_set and src in retrieved_set) for src in expected_sources
        )
        grounded = accurate and valid_expected_citation and len(fabricated_citations) == 0
    else:
        retrieval_hit = False
        fact_match = rag_answer.abstained
        accurate = rag_answer.abstained
        grounded = rag_answer.abstained and len(fabricated_citations) == 0

    return {
        "id": item["id"],
        "query": item["query"],
        "answerable": answerable,
        "expected_sources": expected_sources,
        "expected_facts": expected_facts,
        "retrieved_sources": rag_answer.retrieved_sources,
        "citations": rag_answer.citations,
        "fabricated_citations": fabricated_citations,
        "abstained": rag_answer.abstained,
        "retrieval_hit": retrieval_hit,
        "accurate": accurate,
        "grounded": grounded,
        "latency_ms": rag_answer.latency_ms,
        "answer": rag_answer.answer,
    }


def compute_summary(scored: list[dict[str, Any]]) -> dict[str, Any]:
    """Aggregate untuned metrics across all evaluated queries."""
    total = len(scored)
    ans = [r for r in scored if r["answerable"]]
    unans = [r for r in scored if not r["answerable"]]

    recall_hits = sum(1 for r in ans if r["retrieval_hit"])
    ans_acc = sum(1 for r in ans if r["accurate"])
    ans_grounded = sum(1 for r in ans if r["grounded"])
    unans_acc = sum(1 for r in unans if r["accurate"])
    total_acc = sum(1 for r in scored if r["accurate"])
    total_grounded = sum(1 for r in scored if r["grounded"])
    fab_count = sum(1 for r in scored if r["fabricated_citations"])
    latencies = sorted(float(r["latency_ms"]) for r in scored)
    p50 = latencies[len(latencies) // 2] if latencies else 0.0

    def _pct(n: int, d: int) -> float:
        return round((n / d) * 100.0, 2) if d else 0.0

    return {
        "total_queries": total,
        "answerable_count": len(ans),
        "unanswerable_count": len(unans),
        "retrieval_recall_at_5_pct": _pct(recall_hits, len(ans)),
        "answerable_accuracy_pct": _pct(ans_acc, len(ans)),
        "answerable_grounded_pct": _pct(ans_grounded, len(ans)),
        "unanswerable_abstention_pct": _pct(unans_acc, len(unans)),
        "overall_accuracy_pct": _pct(total_acc, total),
        "overall_grounded_pct": _pct(total_grounded, total),
        "fabricated_citation_queries": fab_count,
        "median_latency_ms": round(p50, 2),
    }


def _load_checkpoint(path: Path) -> dict[str, dict[str, Any]]:
    done: dict[str, dict[str, Any]] = {}
    if not path.exists():
        return done
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        row = json.loads(line)
        done[row["id"]] = row
    return done


def main() -> int:
    parser = argparse.ArgumentParser(description="SkyCrew Phase 3 Pinecone RAG ingestion & 100-query eval.")
    parser.add_argument("--ingest", action="store_true", help="Create/verify index and upsert 65 SOPs + memory smoke test.")
    parser.add_argument("--run-eval", action="store_true", help="Run frozen 100-query evaluation.")
    parser.add_argument("--sops-dir", type=Path, default=Path("knowledge/sops"))
    parser.add_argument("--queries-file", type=Path, default=Path("eval/test_queries_100.json"))
    parser.add_argument("--checkpoint", type=Path, default=Path("data/rag_eval_checkpoint.jsonl"))
    parser.add_argument("--output", type=Path, default=Path("data/rag_eval_results.json"))
    parser.add_argument("--delay-s", type=float, default=2.5)
    parser.add_argument("--top-k", type=int, default=5)
    args = parser.parse_args()

    if not args.ingest and not args.run_eval:
        parser.error("Specify at least one of --ingest or --run-eval.")

    # Fail-fast validation of Gemini + Pinecone + LangSmith (never prints secrets)
    cfg = load_config(required=("llm", "pinecone", "langsmith"))
    print(
        f"[SkyCrew RAG] Config validated | model={cfg.gemini_model} "
        f"| index={cfg.pinecone_index} | langsmith_endpoint={cfg.langsmith_endpoint}"
    )

    store = PineconeStore()

    if args.ingest:
        print(f"[SkyCrew RAG] Ensuring Pinecone Serverless index '{store.index_name}' (aws/us-east-1, dim=768)...")
        store.ensure_index()
        count = store.ingest_sops(args.sops_dir, batch_size=10, pause_s=1.5)
        print(f"[SkyCrew RAG] Upserted {count} SOP documents into namespace 'sops_airspace'.")

        # Smoke test persistent mission_memory namespace
        mem_id = store.save_mission_memory(
            "phase2-px4-smoke",
            "Completed 2-waypoint PX4 SITL perimeter check at Zurich yard (max_alt=30.15m, battery 100%->65%, RTH landed & disarmed cleanly).",
            {"site_id": "zurich_px4_sitl", "status": "COMPLETED"},
        )
        time.sleep(3.0)
        mem_hits = store.search_mission_memory("Zurich perimeter check battery RTH", top_k=2)
        stats = store.index_stats()
        print(f"[SkyCrew RAG] Mission memory round-trip: saved={mem_id}, hits={[h.source_id for h in mem_hits]}")
        print(f"[SkyCrew RAG] Pinecone index stats: {json.dumps(stats)}")

    if args.run_eval:
        payload = json.loads(args.queries_file.read_text(encoding="utf-8"))
        queries: list[dict[str, Any]] = payload["queries"]
        assistant = SopRagAssistant(store=store, verify_tracing=True)

        args.checkpoint.parent.mkdir(parents=True, exist_ok=True)
        done = _load_checkpoint(args.checkpoint)
        print(f"[SkyCrew RAG Eval] Loaded {len(queries)} frozen queries ({len(done)} already in checkpoint).")

        for idx, item in enumerate(queries, start=1):
            qid = item["id"]
            if qid in done:
                continue
            ans = assistant.ask(item["query"], top_k=args.top_k)
            scored_row = score_query_result(item, ans)
            done[qid] = scored_row
            with args.checkpoint.open("a", encoding="utf-8") as fh:
                fh.write(json.dumps(scored_row) + "\n")
            status_tag = "OK" if scored_row["grounded"] else "MISS"
            print(
                f"  [{idx:03d}/{len(queries)}] {qid} ({'ANS' if item['answerable'] else 'UNANS'}) "
                f"-> {status_tag} | cited={scored_row['citations']} | retrieved={scored_row['retrieved_sources'][:3]}"
            )
            if args.delay_s > 0 and idx < len(queries):
                time.sleep(args.delay_s)

        ordered = [done[item["id"]] for item in queries]
        summary = compute_summary(ordered)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(
            json.dumps({"summary": summary, "results": ordered}, indent=2),
            encoding="utf-8",
        )
        print("\n=== UNTUNED 100-QUERY RAG EVAL SCORECARD ===")
        for k, v in summary.items():
            print(f"  {k}: {v}")
        print(f"Saved detailed results to {args.output}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
