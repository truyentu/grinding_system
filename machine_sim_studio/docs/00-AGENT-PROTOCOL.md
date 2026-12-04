# 00 — Agent Collaboration & Governance Protocol

- **Project:** `Universal Machine Simulation Platform` (`MachineSim Studio`)
- **Workspace Location:** `Grinding_control/machine_sim_studio/`
- **Contract Baseline:** `v1.1.0-frozen` (`docs/contracts/`)
- **Status:** Active Governance Protocol (M0+)

---

## 1. User-Mandated Role Split

| Role | Assigned Model Tier | Responsibilities | Strict Prohibitions |
| :--- | :--- | :--- | :--- |
| **Coordinator / Planner / Gatekeeper** | **Carbon (High)** | • Rolling milestone planning (`M0` -> `M6`)<br>• Managing & governing frozen interface contracts (`docs/contracts/` v1.1)<br>• Auditing scope boundaries & filesystem/git cleanliness<br>• Executing independent Gatekeeper verification via `scripts/verify_gate.ps1` | • **NEVER** writes M1–M6 application code directly<br>• **NEVER** bypasses failing exit gates or edits contracts silently after freeze |
| **Implementer Worker** | **Neon (XHigh)** | • Executing approved milestone implementation task-by-task<br>• Following strict TDD (`Red -> Green -> Refactor`) for all M1–M6 code<br>• Writing unit/integration tests and reporting verification evidence | • **NEVER** modifies files outside `machine_sim_studio/`<br>• **NEVER** introduces unapproved scope across future milestones<br>• **NEVER** hardcodes test outputs or creates facade/dummy logic |

---

## 2. Rolling Milestone Planning & Gate Lifecycle

1. **One Active Milestone at a Time:** Milestones `M0 -> M6` proceed strictly sequentially (`01-ROADMAP-AND-MILESTONES.md`). No M1–M6 application code may be created until M0 is approved by the user and missing environment tools are confirmed/installed.
2. **Rolling Plan:** Before launching a milestone worker, the Coordinator updates `02-STATUS.md` and issues a scoped milestone plan referencing exact frozen contracts in `docs/contracts/`.
3. **Gatekeeper Verification:** Every milestone transitions `IN_PROGRESS -> PASSED` **only** when the Coordinator independently runs:
   ```powershell
   powershell -NoProfile -ExecutionPolicy Bypass -File ".\machine_sim_studio\scripts\verify_gate.ps1" -Milestone M<N>
   ```
   and observes exit code `0` alongside zero scope violations.

---

## 3. TDD Mandate (Milestones M1–M6)

All production code in `machine_sim_studio/backend/` and `machine_sim_studio/frontend/` must follow **Red -> Green -> Refactor**:
1. **Red:** Write failing tests first against the frozen contract behavior (FK math, `manifold3d` intersection, `< 0.1 um` probe bisection, `TelemetryFrame` ingestion, `E22` bending geometry, etc.).
2. **Green:** Implement the minimal genuine logic needed to satisfy the tests without shortcuts or hardcoded outputs.
3. **Refactor:** Clean up duplication while keeping all tests green and preserving strict module boundaries (e.g., `backend/src/machine_sim/core/` must NEVER import UI/window libraries).

---

## 4. Frozen Contract Governance (`docs/contracts/` v1.1)

- `docs/contracts/` is **FROZEN at `v1.1.0-frozen`** upon M0 completion.
- All Implementer Workers for M1–M6 treat `docs/contracts/` as **read-only ground truth**.
- Any breaking schema or wire-protocol change requires:
  1. A formal Architecture Decision Record (ADR) in `docs/03-DECISIONS.md`.
  2. Explicit user/Coordinator sign-off.
  3. Version bump (`v1.1` -> `v1.2` or `v2.0`) and synchronized update of `scripts/verify_gate.ps1`.

---

## 5. Strict Scope Boundaries, Tool Installs & Deletion Safety

1. **Workspace Boundary:** All project files live strictly inside `Grinding_control/machine_sim_studio/`. Zero files outside `machine_sim_studio/` in `Grinding_control/` may be created, modified, or deleted.
2. **Tool Installation Rule:** Missing host tools (`uv`, `Node.js`, `Git`, `Python`) must **never** be auto-installed without explicit user confirmation.
3. **Deletion Approval Rule:** Before deleting any existing file (other than ephemeral test copies in user-approved temp directories), agents must state the exact target path and command and obtain explicit user approval.
4. **Integrity Mandate:** All implementations must maintain real state and real geometric/kinematic/process computation. Hardcoded test results, dummy solvers, or suppressed failures invalidate milestone acceptance.
