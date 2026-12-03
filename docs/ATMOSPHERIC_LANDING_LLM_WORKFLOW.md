# Atmospheric Landing Development — End-to-End LLM Workflow

**Applies to:** `design/integrated-landing-m0`  
**Status:** Proposed operating procedure. This document defines the human/model workflow; it does not enable automation, change CI, or authorize a deployment.

## 1. Objective and boundaries

Use an advanced cloud model for analysis, experiment design, and review; use the local LM Studio coding model, aided by Desktop Commander, for bounded repository work; use GitHub Actions for repeatable automated checks and experimental build artifacts; and use the user’s KSP installation for actual gameplay validation. Return measured test evidence to the cloud model for the next decision.

The user remains the decision-maker and approval gate. Models may recommend and implement, but must not independently merge, release, overwrite the baseline, or claim in-game success. CI success is not proof of correct flight behavior. KSP testing is not replaced by an offline simulation.

## 2. Sources of truth

For every iteration, record:

- Repository and branch: `maddavo/MechJeb2`, `design/integrated-landing-m0`.
- Exact starting commit SHA and working-tree state.
- The current experiment/task record and its acceptance criteria.
- KSP version, reference-library bundle/version used to build, and relevant mod dependencies.
- CI run URL/status and artifact identity, if produced.

Never assume `dev` or another branch contains the selected branch’s latest work. Do not mix unrelated experiments. Keep a known-good baseline commit identifiable and recoverable.

## 3. Roles and handoffs

### User (owner / approver)

Chooses the objective and risk tolerance; approves each task and any scope change; reviews diffs and CI evidence; installs and tests experimental DLLs in KSP; decides whether to continue, revert, merge, or promote. No model or workflow may silently perform these approval actions.

### Cloud model (technical lead / analyst)

Reads the task record, source context, previous outcomes, CI results, and selected log/trace evidence. It proposes one next, discriminating experiment at a time, with a falsifiable hypothesis, bounded files/behavior, acceptance and failure criteria, test plan, and rollback considerations. It reviews implementation and evidence, distinguishes observations from inference, and recommends—not silently authorizes—the next step.

### Local LM Studio model + Desktop Commander (implementation agent)

Works only on the approved task and branch/worktree. Inspects before editing, makes the smallest scoped change, adds or updates tests where appropriate, runs available local checks when requested, and returns a diff plus exact command output. It must not fabricate test results, broaden scope, change workflow permissions/secrets, push, merge, release, or deploy without explicit user authorization. Local execution is a convenience; CI remains the shared repeatable gate.

### GitHub Actions (automated gate and artifact producer)

Runs deterministic headless checks and build/package steps on relevant pushes and pull requests. Publishes clearly identified experimental artifacts only according to configured gate policy. Reports logs and statuses; does not certify KSP behavior.

### KSP (integration test environment)

The user tests the exact downloaded artifact in a controlled, documented scenario, captures outcome and relevant diagnostics, and sends a sanitized evidence bundle back for analysis.

## 4. Iteration protocol

### A. Establish the task

Cloud model and user agree on a task record before implementation. Required template:

```text
Iteration ID:
Starting branch and commit SHA:
Observed problem / prior evidence:
Hypothesis (what should change and why):
Allowed scope (files/behavior):
Explicit non-goals / must-not-change:
Acceptance criteria (measurable):
Offline tests and expected results:
KSP scenario, if applicable:
Risks and rollback point:
User approval:
```

Prefer a single hypothesis and a test that distinguishes it from plausible alternatives. Avoid open-ended requests such as “improve the landing planner.”

### B. Implement locally

1. Confirm branch, starting SHA, and clean/known working-tree state.
2. Give the local model the approved task, relevant source files, and explicit constraints.
3. Have it inspect the code and propose a brief plan before edits for nontrivial changes.
4. Implement only approved scope; add focused regression tests or evidence instrumentation when appropriate.
5. Review the complete diff for accidental edits, generated files, secrets, unrelated formatting, and scope creep.
6. Capture changed-file list, commands actually run, full pass/fail summaries, and known limitations. Do not treat a model’s narrative as proof.

### C. Submit to CI

After user review/authorization, push the change or open/update a PR on the selected branch. CI should run applicable offline evidence tests, restore, Release build against the identified KSP reference libraries, and the verified unit-test suite. Checks that are currently unverified (including `net48` test execution and runner compatibility) must be reported as blocked/not run until validated, never silently counted as passing. Any check that can run reliably in CI should be automated there.

CI should use relevant push and PR triggers without path filters that omit source, scripts, fixtures, project files, or workflow changes. Failures must be visible. Experimental artifacts must be tied to exact commit SHA and run, include build/reference-library provenance and test status, and be kept distinct from releases. If diagnostic artifacts are retained after failed gates, label them **UNVALIDATED** and prevent them from being confused with passing builds.

### D. User validates in KSP

Only download an artifact whose commit and status are clear. Install it into a test copy/profile of KSP where practical; preserve a known-good install for rollback. Use the planned scenario and record:

- Artifact name, commit SHA, CI run, checksum if supplied.
- KSP version, relevant mods, vessel/configuration, body, target, initial orbit/state, and guidance settings.
- Steps to reproduce and whether the run was controlled/ comparable to prior runs.
- Outcome: success, failure, abort, or inconclusive; touchdown error/speed and other agreed metrics.
- Relevant `KSP.log` excerpts, controller trace, and screenshots/video if useful.

Do not infer success from a build or launch alone. If the scenario deviated from plan or logs are incomplete, label the result inconclusive.

### E. Return evidence and decide

Send the cloud model a compact evidence packet:

```text
Iteration ID and exact tested commit:
CI run URL and each gate's status:
Artifact identity/checksum:
KSP version and scenario/setup:
Observed outcome and measured metrics:
Relevant trace/log excerpts (with timestamps):
Expected vs actual:
Reproduction notes / deviations:
Sanitization performed:
```

The cloud model should first summarize what the evidence establishes, separate facts from hypotheses, identify the most likely failure stage, and propose the next smallest discriminating test. The user approves whether to implement it, gather more evidence, or revert. Preserve negative and inconclusive results; do not repeatedly change parameters without recording them.

## 5. CI scope: what it can and cannot establish

Automate all stable, reproducible, headless checks that can run in GitHub Actions: evidence-script self-tests, unit/regression tests, build, packaging/manifest, and any suitable deterministic replay or simulation harness. The current branch workflow includes Python evidence self-tests; the supplied build workflow builds against KSP 1.12.5 libraries but only triggers pushes for `master`/`dev`, and its .NET test command is commented out. The test project targets .NET Framework 4.8 (`net48`) and references game/Unity assemblies. Select and validate runner/dependency setup before claiming it runs; Windows is a conservative candidate for native `net48` testing. Identify any checks that cannot yet run and why, then make fixing or documenting that limitation an explicit task.

CI compilation against KSP/Unity reference DLLs checks compile-time compatibility only. Offline tests and simulations cover only their modeled behavior. Neither demonstrates controller behavior under live Unity/KSP physics, runtime UI integration, or safe touchdown. Those require KSP integration tests.

## 6. Safety, privacy, and cost controls

- Require user review before edits leave the local workspace, before CI artifact use, and before merges/releases.
- Keep tokens, credentials, private data, and local environment files out of model prompts, repository changes, artifacts, and logs.
- Share only relevant, sanitized log/trace excerpts; remove usernames, local paths, and unrelated personal data. Keep full logs locally as needed.
- Limit each cloud-model request to one decision or evidence interpretation; provide concise, reproducible context instead of repeatedly resending the entire repository or logs.
- Prefer tests that answer a stated question. Stop and reassess after a failed gate or inconclusive KSP test rather than paying for another broad implementation pass.

## 7. Definition of iteration completion

An iteration is complete when its task record is updated with the implementation commit/diff, actual CI results, artifact status (or explicit no-artifact reason), KSP result if required, evidence links/locations, and a user-approved next decision. “Code written,” “build succeeded,” or “model says fixed” alone is not completion.

## 8. Current setup tasks (not yet assertions of completion)

1. Establish and record the baseline SHA on `design/integrated-landing-m0`.
2. Update CI triggers so this branch gets build/test coverage on pushes and PRs; preserve the existing evidence checks.
3. Validate `net48` test discovery/execution and its KSP/Unity dependencies on an appropriate runner; automate all reliable checks.
4. Make CI status/gates explicit and produce a traceable experimental GameData artifact with commit/run provenance and clear validated/unvalidated status.
5. Define the smallest repeatable KSP landing scenario and structured trace/evidence template.
6. Begin bounded, user-approved iterations only after the above baseline and artifact identity are trustworthy.

This document is a proposed operating contract. It does not claim that these setup tasks have been completed or that CI or KSP validation has passed.
