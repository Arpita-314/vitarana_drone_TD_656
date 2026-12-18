# Release decision — HOLD public distribution

Reviewed source: `40a8896370837758f4fc749675a00b231b204d00` | [draft PR #1](https://github.com/Arpita-314/vitarana_drone_TD_656/pull/1).

| Gate | State | Evidence / action |
|---|---|---|
| Exact revision regression | PASS | 47 unit and local HTTP integration tests (Python 3.12 development executor). |
| GitHub Actions | PASS | Evidence CI [PR run 49809931159](https://github.com/Arpita-314/vitarana_drone_TD_656/actions/runs/49809931159) and push run 49809916700 both completed successfully at pinned SHA. |
| Synthetic CLI example | PASS | Advanced CSV returns 1 pass, 1 fail, 1 inconclusive; report records input hash and policy. |
| Synthetic baseline | PASS (simulation only) | 2,000 observations: 0 invalid accepted vs 580 for point-estimate baseline; 1,656 inconclusive (82.8%). This is a conservative toy scenario, not an accuracy or deployment claim. |
| CPU-only method | IMPLEMENTED | Prior synthetic development result documented in CPU_ONLY.md: 11,648 KiB RSS for 10k and 1M normalized rows. Not independently remeasured here; not user hardware or raw imagery. |
| Offline desktop/mobile browser workflow | BLOCKED | HTTP assets/API passed; interactive Chromium binary unavailable in executor. Provided repeatable script. |
| Public demo | REPLACED by local browser gate | Run locally; do not make dev server public. The adapted generator uses local_browser_tested instead of requiring a public deployment. |
| License / distribution | OPEN | Root LICENSE fetch returned 404 at pinned SHA; historical code and third-party rights require owner review. No new license assigned. |
| Privacy | DRAFT ASSETS ONLY | Allowlisted examples generated from synthetic inputs; no field imagery or personal records copied. Review source history before distribution. |
| Security | OPEN | Local API only; complete dependency/secret and threat-model review, malformed/oversize checks, export state tests. |
| Rollback | PLAN ONLY | Record last approved commit and keep PR draft; if already published revert only release-specific commits, stop promotion, confirm links and rerun tests. Do not move branch forcibly. |
| Scientific field validation | OPEN | Registry contains candidates from 10 countries; no independently verified field performance. Acquire licensed, paired measurements locally, lock modality-specific policies, evaluate held-out sites, disclose coverage/abstention and uncertainty. |
| Adoption | OPEN | Recruit consenting civilian inspection teams; test whether they can independently run one assessment and correctly interpret inconclusive. No current customer or revenue claim. |

## Next acceptance steps
1. Run browser_check.py on a CPU-only PC; validate export after modifying input and settings (source inspection suggests stale export state until rerun; fix and regression test before showing to testers). Run physical phone viewport check.
2. Review repository and source/dataset terms; choose distribution license only with owner authorization; verify third-party licenses. No redistribution of source data without rights.
3. Run paired independent reference data locally; preserve source hashes and metadata, evaluate held-out sites; report false acceptance, rejection, inconclusive, missing data and confidence intervals. Ship no raw imagery adapter claim.
4. Review local HTTP origin/host handling, input limits and error paths; record rollback rehearsal and approved commit. Retest exact release head after all changes.
5. Rebuild public-only artifacts with true gate evidence, review distribution and confirm publication authorization. Do not merge solely because synthetic tests pass.
