# Building fork changes so they can go upstream

Fork only. Build every change in this fork as if it will be a pull request to
[AgOpenGPS-Official/AgOpenWeb](https://github.com/AgOpenGPS-Official/AgOpenWeb), so that sending it
upstream later is a copy, not a rewrite. The rules come from the official repository as of
7 Dec 2026: its `CONTRIBUTING.md`, `Plans/CONTRIBUTION_GATE_PLAN.md`, the PR template, its CI, the
commit log (2,723 of 3,384 commits on `develop` by chriskinal) and Chris's reviews on PRs #610,
#613, #888, #900/#944 and #996. Renato (renatorgr) is the model: about 45 of his fork's fixes were
merged upstream as small `fix/...-official` branches rebuilt on official `develop`.

## Where code goes

The architecture rules are hard limits, held by tests that fail a PR on their own.

- **A new feature never grows `MainViewModel`.** Its state and logic go in a service of its own,
  registered once in `RemoteWiring/BackendServices.cs`, started in `WebBackend.StartServices`, stopped
  in `StopServices`. The view model keeps a field and a few forwarding lines (`ImplementGpsService`,
  `FieldProgressService`).
- **Inject, never reach for statics.** No new `ConfigurationStore.Instance` or
  `ApplicationState.Instance` users; a service takes the parts of state it reads, not
  `ApplicationState` (`ThreadingModelTests`).
- **Every service states its thread** in its class comment: who owns its state, who reads it, how a
  change crosses. Writes are checked with `OwnerThread` or `IUiDispatcher.CheckAccess`.
- **The GPS cycle is a list of steps** (`Services/Pipeline/Cycle/`): new per-fix logic is a step
  placed where its order is explained, with no allocation per fix (the hot-path budgets count bytes).
- **Pipeline computes, view model coordinates, web client renders.** No geometry in a view model or
  in `wwwroot/js/`. UI commands push intents through `IPipelineIntents`.
- **Everything in `Shared/`** unless it needs a platform API.
- **A field's state lives in the field session**: a new thing a field opens gets an open step and a
  close step, side by side in `MainViewModel.FieldSteps.cs`.
- **Budgets only go down.** `ArchitectureTests` hold `TestData/ArchitectureBudgets.txt`; never raise a
  budget to pass.
- **Behaviour follows AgOpenGPS** unless there is a stated reason. Name every departure, and every
  place AutoSteer is switched off: Chris decides those explicitly (#613; leaving the field never
  switches AutoSteer off, #494).
- **Warn, don't repair.** The app judges data and tells the operator; it never filters, smooths or
  silently stops (#944, which replaced #900).

## Commits

- Subject `Area: what now holds`, plain words, no `fix:`/`feat:` prefix: `Hard fence: take the rig's
  reach on each side of the pass`.
- Body: the real case that showed it (field, pass, numbers), what the app did, what it does now;
  operator wording in quotes. End with the `Co-Authored-By` line.
- One commit carries the code, its tests and its doc change together.
- One feature per commit series, never mixed with another, so it can be cut out cleanly.
- A staged feature is numbered steps, one PR each (`U-turn planner 2.3b: ...` on
  `planner/2.3b-planned-turns`).

## Tests

- A fix has a unit test that fails without it, built from the bug report dump when a harness found it.
- A feature has unit tests plus a scenario job in the harness for its area (`Docs/HARNESSES.md`),
  including a careless operator ("an operator who does everything wrong", #610).
- Test names are sentences: `Side_hill_points_land_under_the_wheels_within_2_cm`.
- Never skip or quarantine a test to go green.

## Checks upstream CI runs on every PR

The four test projects, `Tools/i18n-extract.py --check`, `Tools/license-headers.py --check`, language
files untouched, client scripts parse, the settings reader map
(`dotnet run --project Tools/settings-readers -- --write`), hot-path and host-loop budgets,
`translations-fit` for `wwwroot` changes, and `claude-md`: only chriskinal may change `CLAUDE.md`
upstream.

## Docs and files

- Update the subject's doc in `Docs/` in the same commit (`UTURN.md`, `FIELD_FILE_FORMATS.md`,
  `GPS_RECEIVERS.md`, `WEB_CLIENT.md`).
- A plan goes in `Plans/` with a `**Status:**` line and an entry in `Plans/README.md`; a done plan
  moves to `Plans/Completed/` with `git mv`.
- New `.cs`/`.js`/`.py`/`.sh` files start with the Apache 2.0 header (`Tools/license-headers.py`).
- UI text in English through `tr('…')`, then commit the regenerated `en.json`; never hand-edit a
  language file.
- Anything on disk or a wire uses `CultureInfo.InvariantCulture`.
- A new field in a wire frame goes last, and a page from before it still reads the frame.

## Fork habits that don't go upstream

- **No Fork Extras switch for new features** (decided 7 Dec 2026). Upstream has no Fork Extras page;
  the passive implement steering work gets none.
- **Fork tails on the Status and Config frames**: upstream frames have their own order. Keep the
  fork's encoding of a feature in one place so it can be rebuilt on upstream's frame.
- **`CLAUDE.md` as the record of each feature**: upstream CI refuses the change. Put the reasoning in
  the subject's `Docs/` file, the code comments and the PR body too.
- **U-turn changes in `YouTurnCreationService`**: upstream is replacing that code with its U-turn
  planner (`Plans/UTURN_PLANNER_BUILD_PLAN.md`, Phase 2 under way). Avoid building on it.

## Sending a change upstream

From Release 1 a PR is a complete package (`Plans/CONTRIBUTION_GATE_PLAN.md`, agreed 2 Dec 2026):

1. An issue Chris has accepted, with its scope. For a large steering feature he wants a design
   before code (#610).
2. One whole feature per PR, nothing delivered piecemeal; separate features in separate PRs.
3. Branch from official `develop` (`fix/...-official`, `feat/...`), the change rebuilt there.
   `CLAUDE.md` untouched.
4. The template filled: What changed (with **Why.** the field case, **How.**, **AgOpenGPS.**,
   **Cost.**), Related issue, Pre-submit checklist, Screenshots.
5. A signed clean harness round: `pr-harness.yml` runs every harness on the branch and its merge
   base; the last commit adds only `HarnessReports/<fix commit>/`. The `harness-report` check fails
   on a confirmed new finding, a base older than 7 days, or changed harness tooling.
6. We answer Sourcery's and Chris's points ourselves; Chris does not fix a contributor's PR.
7. Expect it to wait for the sprint whose theme it fits (`Plans/SPRINTS_AFTER_R1_PLAN.md`).

## Checklist for every change

- [ ] Its own service under `Shared/`, registered in `BackendServices`, its thread stated;
      `MainViewModel` gains only forwarding lines
- [ ] State injected; no new static `Instance` use
- [ ] Per-fix work a pipeline step with no allocation per fix
- [ ] Departures from AgOpenGPS and AutoSteer-off points named in the commit and docs
- [ ] Unit tests with sentence names; a fix's test fails without it
- [ ] A harness scenario job, with a careless operator
- [ ] The subject's `Docs/` file updated in the same commit; a plan in `Plans/` with a Status line
- [ ] Licence headers, `en.json` regenerated, settings reader map current, invariant culture
- [ ] Commits `Area: what now holds`, one feature per series, the real case in the body
- [ ] No Fork Extras switch; fork frame tails kept in one place
