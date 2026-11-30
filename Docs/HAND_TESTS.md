# Guided hand tests (fork only)

A tester keeps a list of tests still to do by hand: on the tractor, on a bench, in the simulator. The app can
guide him through them: he loads his list as a **pack** file, picks a test, and one window over the map shows
each step (what to do, what should happen); he says how each step went, and the test's result is kept.

Version 1 of the pack is **words only**: the window shows the steps and records what the operator says. It
changes nothing else in the app. It never turns on AutoSteer, sections, Bench or Free Drive and never changes a
setting; the operator drives and does every step himself.

## Using it

- App menu › Simulator › **Hand Tests** opens the window (top right, over the map). **Load Tests…** picks a pack
  file (`.json`, at most 512 kB). The pack is kept in the data folder and read again at the next start.
- The list groups the tests by machine or place, with the minutes each takes and the last result (✅ passed,
  ❌ failed, ⏹ stopped, and the day).
- A tap on a test asks to start it. The window then shows that test: *Test N · step x of y*, **Do** and
  **Should**, and **As Expected** (on to the next step), **Not as Expected** (opens the note box), **◀ Back**,
  **Note…** and **Stop Test**. When the last step is said, or a step went wrong, it asks *Passed* or *Failed*
  (or *Next Step* to go on after a step that went wrong). The list is back when the test ends.
- **Failed** offers a bug report with the title and the description already written: the test, the step it failed
  at, the note, and each step with what was said of it. The report has the last minutes of the log, so the
  `[HandTest]` lines sit beside what the app did.
- The window is not a menu panel: tapping the map or opening a menu (a step may need the Boundary menu) leaves it
  where it is. ▾ folds it to its top line.
- **Done today** is one line for the tester's chat (`Hand tests 30 Nov: 73 ✅, 60 ❌ (the U-turn was 6 m off)`),
  with **Copy**.

Only the screen in control can start, mark or end a test, as for every command; an observer sees the window.

## Where things are kept

In the data folder, `HandTests/`:

- `pack.json`: the pack last loaded, as it was written.
- `results.jsonl`: one line per test ended, never rewritten:

```json
{"test":73,"title":"U-turn before a low obstacle","outcome":"failed","note":"The U-turn was 6 m from the ditch","started":"2026-11-30T14:45:58.0000000+00:00","finished":"2026-11-30T14:52:10.0000000+00:00","steps":["ok","not","ok"],"build":"1.0.0+740dc3f"}
```

`outcome` is `passed`, `failed` or `stopped` (Stop Test, another test started, or the test left out of a new
pack); `steps` holds what was said of each step: `ok`, `not`, or `""` for a step not said. A line that does not
read (a power cut while writing) is left out. The window lists the last 500.

The log has a `[HandTest]` line for each test started, step shown, step said, note, and the end. A bug report has
`hand_tests.txt`: the pack, the test being done with each step, and the last 30 results.

A test being done is not saved: an app restarted in the middle of one shows the list again.

## The pack file

The pack is the tester's data, like a field: it is never shipped with the app nor kept in this repository (it can
name his fields and machines). It is UTF-8 JSON; comments and trailing commas are allowed, fields the app does not
know are left alone.

```json
{
  "format": "agopenweb-hand-tests",
  "version": 1,
  "name": "Example pack",
  "made": "2026-11-30",
  "tests": [
    {
      "id": 1,
      "title": "U-turn before a low obstacle",
      "group": "Simulator (tablet or PC)",
      "minutes": 10,
      "where": "A field with a ditch drawn as an obstacle",
      "steps": [
        { "do": "In the Boundary menu, tap the ditch's Hard cell until it says Low.",
          "should": "The ditch is drawn with a dark brown dashed line over it." },
        { "do": "Turn on AutoSteer, Auto sections and automatic U-turns, and drive along a pass towards the ditch.",
          "should": "The U-turn is made before the ditch, the implement about the U-turn distance from it." },
        { "do": "In the implement's profile, Tool › Type, turn on Passes over low obstacles, and drive the same pass again.",
          "should": "The U-turn is made nearer the ditch, the boom over its edge and the tyres outside it." }
      ]
    },
    {
      "id": 2,
      "title": "Sections come back after the Wi-Fi returns",
      "group": "Sprayer bench",
      "minutes": 5,
      "where": "Sprayer module on the bench, tablet on Wi-Fi",
      "steps": [
        { "do": "Turn sections on by hand, then turn the router off for 10 seconds.",
          "should": "The module turns every valve off within 2 seconds." },
        { "do": "Turn the router back on.",
          "should": "The module answers again and the sections stay off until you turn them on." }
      ]
    }
  ]
}
```

| Field | | |
|---|---|---|
| `format` | required | `agopenweb-hand-tests` |
| `version` | required | `1`. A pack of a later version is refused ("made for a newer AgOpenWeb"): a later version will say what the app sets up for a test, and an app that cannot do it must not show a step that says it did. |
| `name`, `made` | | Shown above the list (up to 200 characters). |
| `tests` | required | 1 to 200 tests. |
| `tests[].id` | required | The tester's own number for the test, 1 to 99999, one per test. Results are kept by it, so keep a test's number when the pack is rewritten. |
| `tests[].title` | required | Up to 200 characters. |
| `tests[].group` | | The list's group (the machine or the place), up to 80 characters; `Other` when left out. Groups are shown in the order they first appear. |
| `tests[].minutes` | | 0 to 600. |
| `tests[].where` | | One line on where it is done (field, vehicle, implement), up to 200 characters. |
| `tests[].steps` | required | 1 to 30 steps. |
| `steps[].do` | required | What the operator does, up to 2000 characters. |
| `steps[].should` | | What should happen, up to 2000 characters. |

A pack with anything wrong in it is refused whole, and the toast says what and where (*Test 73: step 2 says
nothing to do, or too much*), so a pack is used as written or not at all. A refused pack leaves the one in use.

## In the code

| Where | What |
|---|---|
| `Models/HandTests/HandTestPack.cs` | The pack and its reading (`HandTestPack.Parse`) |
| `Services/HandTests/HandTestService.cs` | The pack in use, the test being done, the results file, the log lines, `hand_tests.txt`; owned by the host loop, its `Snapshot` read by the broadcaster |
| `RemoteWiring/RemoteServerWiring.HandTests.cs` | The `handtest.*` commands: `load`, `start`, `step`, `mark`, `note`, `finish`, `stop` |
| `WireCodec.EncodeHandTests`, `MapBroadcaster.HandTestsProvider` | The HandTests frame (type 100, fork only): the service's state as one JSON object, in the seed and again when it changes |
| `wwwroot/js/hand-tests.js`, `#ht-win` in `index.html`, `map-hud.css` | The window |

Tests: `HandTestPackTests` (Models), `HandTestServiceTests` (Services), `HandTestsPageTests` (RemoteServer).
