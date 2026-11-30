// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
//
// Guided hand tests (fork only): one window over the map, the pack's tests or the test being done.

// The host's HandTestService keeps the pack, the test being done and the results, and sends them whole in the
// HandTests frame (onHandTests). This window shows them and sends what the operator says (handtest.*); it changes
// nothing else in the app. Opened from the app menu it lists the tests; a test started takes the list's place
// until it ends, then the list is back. It is not a menu panel: tapping the map or opening a menu (a step may need
// the Boundary menu) leaves it where it is; it folds to its top line. The pack's words are the tester's data:
// always put in with textContent, never as HTML.
const HandTests = (() => {
  let state = null;        // the frame: { refusal, pack, run, results }
  let open = false;        // the window shown on this screen (always while a test is being done)
  let folded = false;      // folded to its top line (this screen only)
  let noteOpen = false;
  let lastRunId = null;    // the test shown: another one starts unfolded, its note box closed

  const $ = id => document.getElementById(id);
  const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };
  const test = id => state && state.pack ? state.pack.tests.find(t => t.id === id) : null;
  const running = () => state && state.run && test(state.run.id) ? state.run : null;

  // The last result of each test, by its number.
  function lastResults() {
    const by = new Map();
    for (const r of (state && state.results) || []) by.set(r.id, r);
    return by;
  }

  const OUTCOME = { passed: '✅', failed: '❌', stopped: '⏹' };
  const localDay = iso => { const d = new Date(iso); return isNaN(d) ? '' : d.toDateString(); };
  const shortDate = d => isNaN(d) ? '' : d.toLocaleDateString(undefined, { day: 'numeric', month: 'short' });

  // One line for the tester's chat: today's results, the newest of each test ("Hand tests 30 Nov: 73 ✅, 60 ❌ (note)").
  function summary() {
    const today = new Date().toDateString(), seen = new Map();
    for (const r of (state && state.results) || [])
      if (r.outcome !== 'stopped' && localDay(r.finished) === today) seen.set(r.id, r);
    if (!seen.size) return '';
    const parts = [...seen.values()].map(r => r.id + ' ' + OUTCOME[r.outcome] + (r.note ? ' (' + r.note + ')' : ''));
    return tr('Hand tests {date}: {list}', { date: shortDate(new Date()), list: parts.join(', ') });
  }

  function renderList() {
    const info = $('ht-packinfo'), list = $('ht-list');
    list.replaceChildren();
    const pack = state && state.pack;
    if (!pack) {
      info.textContent = state && state.refusal
        ? tr('The pack in the data folder was not read: {why}', { why: state.refusal })
        : tr('No tests loaded. Load the pack file of tests still to do (Load Tests…).');
    } else {
      info.textContent = tr('{name} · made {made} · {n} tests', { name: pack.name || tr('Hand tests'), made: pack.made || '?', n: pack.tests.length });
      const last = lastResults();
      // Each group once, in the order it first appears in the pack; its tests in the pack's order.
      const groups = new Map();
      for (const t of pack.tests) (groups.get(t.group) || groups.set(t.group, []).get(t.group)).push(t);
      for (const [group, tests] of groups) {
        list.appendChild(el('div', 'ht-group', group));
        for (const t of tests) {
          const row = el('button', 'ht-test');
          row.appendChild(el('span', 'ht-n', String(t.id)));
          const words = el('span', 'ht-t', t.title);
          const meta = [t.where, t.minutes ? tr('{n} min', { n: t.minutes }) : '', t.steps.length === 1 ? tr('1 step') : tr('{n} steps', { n: t.steps.length })].filter(Boolean).join(' · ');
          words.appendChild(el('span', 'ht-m', meta));
          row.appendChild(words);
          const r = last.get(t.id);
          row.appendChild(el('span', 'ht-r', r ? OUTCOME[r.outcome] + ' ' + shortDate(new Date(r.finished)) : ''));
          row.addEventListener('click', e => { e.stopPropagation(); pick(t); });
          list.appendChild(row);
        }
      }
    }
    $('ht-summary').value = summary();
  }

  function pick(t) {
    showConfirm(tr('Start test {n}: {title}?', { n: t.id, title: t.title }),
      tr('{steps} steps, about {min} minutes. The guide shows each step; you do it and say how it went.', { steps: t.steps.length, min: t.minutes || '?' }),
      () => transport.send('handtest.start|' + t.id));
  }

  function renderTest(run) {
    const t = test(run.id), n = t.steps.length, s = Math.min(run.step, n - 1), st = t.steps[s], mark = run.marks[s] || '';
    $('ht-head').textContent = tr('Test {id} · step {s} of {n}', { id: t.id, s: s + 1, n });
    $('ht-title').textContent = t.title;
    $('ht-do').textContent = st.do;
    $('ht-should').textContent = st.should || '';
    $('ht-shouldlbl').hidden = !st.should;
    $('ht-marked').textContent = mark === 'ok' ? tr('You said: as expected') : mark === 'not' ? tr('You said: NOT as expected') : '';
    $('ht-back').disabled = s === 0;
    $('ht-ok').classList.toggle('ht-on', mark === 'ok');
    $('ht-not').classList.toggle('ht-on', mark === 'not');
    // The verdict is asked once the last step is said, or as soon as a step went wrong.
    const last = s === n - 1;
    $('ht-end').hidden = !(mark !== '' && (last || mark === 'not'));
    $('ht-next').hidden = last;
    $('ht-endq').textContent = mark === 'not' && !last ? tr('Go on to the next step, or end the test now?') : tr('How did the test go?');
    $('ht-notebox').hidden = !noteOpen;
    if (!noteOpen) $('ht-note').value = run.note || '';
  }

  function render() {
    const win = $('ht-win'), run = running();
    win.hidden = !(open || run);
    if (win.hidden) return;
    win.classList.toggle('ht-folded', folded);
    $('ht-fold').textContent = folded ? '▴' : '▾';
    $('ht-close').hidden = !!run;          // a test being done ends with its verdict or Stop Test
    $('ht-listview').hidden = !!run;
    $('ht-testview').hidden = !run;
    if (run) renderTest(run);
    else { $('ht-head').textContent = tr('Hand Tests'); renderList(); }
  }

  // The note typed in the open box, sent if it changed (before a step change, the verdict or a stop).
  function saveNote() {
    const run = running();
    if (!run) return '';
    if (!noteOpen) return run.note || '';
    const note = $('ht-note').value.trim();
    if (note !== (run.note || '')) transport.send('handtest.note|' + note);
    return note;
  }

  // A failed test: the bug report panel, its title and description already written (the steps and what was said).
  function bugReport(t, run) {
    const said = m => m === 'ok' ? 'as expected' : m === 'not' ? 'NOT as expected' : 'not said';
    lnOpen('bugreport', 'ln-filemenu', renderBugReport);
    $('br-title').value = 'Hand test ' + t.id + ' failed: ' + t.title;
    $('br-desc').value = 'Hand test ' + t.id + ' (' + t.title + ') failed at step ' + (run.step + 1) + '.\n'
      + (run.note ? 'Note: ' + run.note + '\n' : '') + '\n'
      + t.steps.map((st, i) => (i + 1) + '. ' + st.do + ' -> ' + said(run.marks[i])).join('\n');
    for (const id of ['br-title', 'br-desc']) $(id).dispatchEvent(new Event('input'));
  }

  function finish(passed) {
    const run = running();
    if (!run) return;
    const t = test(run.id), note = saveNote();
    transport.send('handtest.finish|' + (passed ? 'passed' : 'failed'));
    noteOpen = false;
    if (passed) { showToast(tr('Test {n} passed', { n: t.id })); return; }
    showConfirm(tr('Test {n} failed', { n: t.id }),
      tr('Make a bug report now? The last minutes of the log are in it, with this test and its steps.'),
      () => bugReport(t, Object.assign({}, run, { note })));
  }

  function wire() {
    const on = (id, f) => $(id).addEventListener('click', e => { e.stopPropagation(); f(); });
    $('fm-handtests').addEventListener('pointerdown', e => { e.stopPropagation(); lnCloseAll(); open = true; folded = false; render(); });
    on('ht-close', () => { open = false; render(); });
    on('ht-fold', () => { folded = !folded; render(); });
    on('ht-load', () => $('ht-file').click());
    $('ht-file').addEventListener('change', () => {
      const f = $('ht-file').files[0];
      $('ht-file').value = '';
      if (!f) return;
      if (f.size > 512 * 1024) { showToast(tr('{name} is too large (512 kB at most)', { name: f.name })); return; }
      f.text().then(text => transport.send('handtest.load|' + text), () => showToast(tr('{name} could not be read', { name: f.name })));
    });
    on('ht-copy', () => {
      const box = $('ht-summary');
      if (!box.value) return;
      const done = () => showToast(tr('Copied'));
      if (navigator.clipboard && window.isSecureContext) navigator.clipboard.writeText(box.value).then(done, () => {});
      else { box.focus(); box.select(); try { if (document.execCommand('copy')) done(); } catch { /* left selected, to copy by hand */ } }
    });
    const run = () => running();
    on('ht-back', () => { if (run()) { saveNote(); transport.send('handtest.step|' + (run().step - 1)); } });
    on('ht-next', () => { if (run()) { saveNote(); noteOpen = false; transport.send('handtest.step|' + (run().step + 1)); } });
    on('ht-ok', () => { if (run()) transport.send('handtest.mark|' + run().step + '|ok'); });
    on('ht-not', () => { if (run()) { transport.send('handtest.mark|' + run().step + '|not'); noteOpen = true; render(); } });
    on('ht-notebtn', () => { noteOpen = !noteOpen; render(); if (noteOpen) $('ht-note').focus(); });
    on('ht-notesave', () => { saveNote(); noteOpen = false; render(); });
    on('ht-passed', () => finish(true));
    on('ht-failed', () => finish(false));
    on('ht-stop', () => {
      if (!run()) return;
      showConfirm(tr('Stop test {n}?', { n: run().id }), tr('It is written as stopped, with no result.'), () => {
        saveNote();
        noteOpen = false;
        transport.send('handtest.stop');
      });
    });
    // The window is over the map: a tap on it is not a tap on the map.
    $('ht-win').addEventListener('pointerdown', e => e.stopPropagation());
  }
  wire();

  return {
    set(s) {
      state = s;
      const id = s && s.run ? s.run.id : null;
      if (id !== lastRunId) { lastRunId = id; folded = false; noteOpen = false; }
      render();
    },
  };
})();
