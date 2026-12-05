// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
//
// The Fork Extras page (app menu): the fork's extras switched on or off on this computer (fork only).

// Each extra the host can switch off: its bit and key (ForkExtra and ForkExtras.All in AgOpenWeb.Models, the same
// ones), what the fork does with it on, and what the app does with it off: the official app's way at that point.
// The host keeps the choice in AppSettings and sends the extras switched off at the end of the Config frame
// (config.forkExtrasOff); each extra asks extraOn() at its one door.
const FX = { VT: 1, WEB_CARDS: 2, AGSHARE: 4, FIELD_CARD: 8, RATE: 16, FIELD_LEFT: 32, GO_AROUND_SLOW: 64, KMH: 128, UTURN_SLOW: 256,
  FRONT_BENDS: 512, SIDE_STEP: 1024, TIME_LAPSE: 2048, SKIP_PER_FIELD: 4096, DIAG_LINE: 8192,
  OBSTACLES: 16384, UTURN_EXTRAS: 32768, FIELD_TOOLS: 65536,
  STEER_TESTS: 131072, MAP_DRAWINGS: 262144, BUG_REPORT: 524288, SIM_BUTTON: 1048576,
  CAMERA_PAD: 2097152, BAR_BUTTONS: 4194304, PER_IMPLEMENT: 8388608, FIELD_CARD_LOOK: 16777216 };
const FORK_EXTRAS = [
  { key: 'fieldCard', bit: FX.FIELD_CARD, name: tr('Field card beside the buttons'),
    on: tr('The field data card opens beside the buttons on the right, clear of the map ahead of the tractor.'),
    off: tr('It opens under the fix readout, over the map.') },
  { key: 'fieldCardLook', bit: FX.FIELD_CARD_LOOK, name: tr('Field card see-through and compact'),
    on: tr('The field card\'s background is as solid as Screen & Alerts, Field Card Background, sets, its words with a halo so they still read over the map, and its rows and buttons closer together.'),
    off: tr('The card is solid, its rows and buttons spaced as before.') },
  { key: 'rate', bit: FX.RATE, name: tr('Rate counts the sections on'),
    on: tr('Rate is the speed times the width of the sections that are on: 0 with every section off.'),
    off: tr('Rate is the speed times the whole implement.') },
  { key: 'fieldLeft', bit: FX.FIELD_LEFT, name: tr('Ground left, time left and work time'),
    on: tr('Remaining is the ground inside the field still to paint, Time left that ground at the job\'s pace, and Pace shows it. Work time is the job\'s time moving on the field, Sections on its time with a section on, both kept with the job.'),
    off: tr('Remaining is the boundary less the area worked, Time left at the speed times the whole implement, and Actual remaining shows. No work time.') },
  { key: 'goAroundSlowDown', bit: FX.GO_AROUND_SLOW, name: tr('Slow down before a Go around bend'),
    on: tr('A sound and the speed to slow down to, when the tractor is too fast for a bend round a Go around obstacle ahead.'),
    off: tr('No warning. The bend is steered the same.') },
  { key: 'uTurnSlowDown', bit: FX.UTURN_SLOW, name: tr('Slow down before a U-turn'),
    on: tr('A sound and the speed to slow down to, when the steering would take the U-turn ahead too wide at this speed (from the wheel speed Tune steering measured).'),
    off: tr('No warning. The U-turn is steered the same.') },
  { key: 'frontBends', bit: FX.FRONT_BENDS, name: tr('A front implement round bends'),
    on: tr('Round a bend the tractor steers inside it, so a front implement (a front boom, a combine header) runs on the pass, and near the line the wheels follow its bend.'),
    off: tr('The tractor steers the pass itself, and a front implement runs outside it round a bend.'), autoSteerOff: true },
  { key: 'sideStep', bit: FX.SIDE_STEP, name: tr('An S onto a line beside a hard fence'),
    on: tr('Moving onto a line beside a hard fence, AutoSteer drives an S that keeps the implement inside it, or goes off when none fits.'),
    off: tr('The line is joined as anywhere else: a front implement can swing over the fence as the tractor straightens onto the line.'), autoSteerOff: true },
  { key: 'obstacles', bit: FX.OBSTACLES, name: tr('Go around, low obstacles and the obstacle tools'),
    on: tr('An obstacle can be gone around (the pass bends round it) or marked Low, a ditch an implement may pass over; the boundary list adds circles for trees, obstacles drawn on the map, Round all, Size all, and ticks to delete several.'),
    off: tr('An obstacle chosen as Go around gets a U-turn before it and a low one is hard. Those choices and tools are hidden, and kept for when it is switched on again.'), autoSteerOff: true },
  { key: 'uTurnExtras', bit: FX.UTURN_EXTRAS, name: tr('The U-turn tab\'s extras'),
    on: tr('Driving across a headland gap, joining a new line at the start of the pass, the way through the headland at a dead end, U-turns planned for a front or trailed implement, the teardrop U-turn at obstacles, and U-turns near the crop.'),
    off: tr('Turned at the first crossing, the nearest point of a new line, AutoSteer off at a dead end, U-turns planned for the tractor, no teardrop, U-turns at the turn line. Those settings are hidden, and kept for when it is switched on again.'), autoSteerOff: true },
  { key: 'fieldTools', bit: FX.FIELD_TOOLS, name: tr('Field tools: move the field, Along the Passes, unpainted in an area'),
    on: tr('Offset Fix can move the field\'s drawing, a headland can be made along the passes, and the field card shows what is left to paint in an area drawn on the map.'),
    off: tr('Those three tools are hidden. A headland already made along the passes stays the field\'s headland.') },
  { key: 'steerTests', bit: FX.STEER_TESTS, name: tr('Steering tests: Tune steering, Tune on Line, Bench'),
    on: tr('The Steer Wizard measures Minimum To Move, Max Limit and the gain, the AutoSteer page tunes the guidance on a line, and the sim bar\'s Bench lets the simulator move the real steering.'),
    off: tr('The wizard has no Tune steering step and the two buttons are hidden. A line tune running stops and Bench goes off.'), autoSteerOff: true },
  { key: 'mapDrawings', bit: FX.MAP_DRAWINGS, name: tr('Map drawings: implement pictures, colours, texture, wheels and lights'),
    on: tr('The implement drawn as a picture in its colour, the painted area with the texture of the work, the vehicle in its maker\'s colour, dual and rolling wheels, and brake lights.'),
    off: tr('The section bars, the plain coverage colour and the vehicle pictures as they are. Those settings are hidden, and kept for when it is switched on again.') },
  { key: 'bugReport', bit: FX.BUG_REPORT, name: tr('Bug report: screenshot, field image, send to Renato'),
    on: tr('Take Screenshot, the field\'s background image left out unless ticked, and the choice to send the report to Renato: an issue on his GitHub, the zip kept where only he can open it.'),
    off: tr('No screenshot button, the background image always in, and Send Report to the official maintainers.') },
  { key: 'uTurnSkipPerField', bit: FX.SKIP_PER_FIELD, name: tr('U-turn skip kept per field'),
    on: tr('Each field keeps its own U-turn skip mode and rows, also after AgOpenWeb is closed; a field with none opens in Normal.'),
    off: tr('The choice is kept until AgOpenWeb closes, and the next field opened gets the last one used.') },
  { key: 'perImplement', bit: FX.PER_IMPLEMENT, name: tr('Headland, U-turn skip and line kept per implement'),
    on: tr('Each implement keeps its own headland, U-turn skip and chosen line in each field: loading another implement puts its own in the field. One with no headland of its own yet keeps the one in use and is offered one in whole passes of its width.'),
    off: tr('The field has one headland, one U-turn skip and one chosen line, whatever the implement.') },
  { key: 'simButton', bit: FX.SIM_BUTTON, name: tr('SIM button on the map only while the simulator is on'),
    on: tr('With the simulator off there is no SIM button on the map: open the simulator from File / Application Menu, Simulator. With it on and its bar closed, SIM shows, to bring the bar back.'),
    off: tr('SIM shows on the map whenever the simulator bar is closed.') },
  { key: 'cameraPad', bit: FX.CAMERA_PAD, name: tr('Tilt and view buttons folded away until asked for'),
    on: tr('Only zoom − and + show, with an eye between them: the eye shows the tilt and view mode buttons for 10 seconds after the last press. While the map is moved by hand they stay, to bring it back to the tractor.'),
    off: tr('The tilt, zoom and view mode buttons always show.') },
  { key: 'barButtons', bit: FX.BAR_BUTTONS, name: tr('Buttons hidden on the Bar Buttons page'),
    on: tr('The buttons you hide in File / Application Menu, Bar Buttons, are not on the bars.'),
    off: tr('Every button shows on the bars; the ones chosen are kept for when this is on again.') },
  { key: 'timeLapse', bit: FX.TIME_LAPSE, name: tr('The simulator\'s 10x is a time-lapse'),
    on: tr('10x runs time ten times faster at the speed shown, so guidance, U-turns and sections work as at 1x.'),
    off: tr('10x drives the simulated tractor at ten times the speed set.'), sim10xOff: true },
  { key: 'kmh', bit: FX.KMH, name: tr('Speeds in km/h'),
    on: tr('Speeds read km/h.'),
    off: tr('Speeds read kph.') },
  { key: 'diagLine', bit: FX.DIAG_LINE, name: tr('Diagnostics line (FPS, LINK, CTRL)'),
    on: tr('A line under the status bar: this screen\'s frame rate (FPS), the time to the host and back (LINK), and from a GPS fix to the steering command sent (CTRL).'),
    off: tr('Shown only when the .show_dev_overlay file is in the AgOpenWeb folder as AgOpenWeb starts.'), offByDefault: true },
  { key: 'webCards', bit: FX.WEB_CARDS, name: tr('Web cards'),
    on: tr('The modules\' own pages (sprayer, seed drill) open in cards, with the card pane.'),
    off: tr('No web cards.') },
  { key: 'agShare', bit: FX.AGSHARE, name: tr('AgShare'),
    on: tr('Fields sent to and fetched from AgShare.'),
    off: tr('No AgShare.') },
  { key: 'vt', bit: FX.VT, name: tr('ISOBUS virtual terminal'),
    on: tr('VT cards, and the search for gateways on the network.'),
    off: tr('No virtual terminal.'), atNextStart: true },
];

// The extras off until they are switched on (the host's ForkExtraInfo.OffByDefault).
const FX_OFF_BY_DEFAULT = FORK_EXTRAS.reduce((off, x) => x.offByDefault ? off | x.bit : off, 0);
// Is this extra on? Before the first Config frame, as by default: on, but those off until switched on.
function extraOn(bit) { return config ? !((config.forkExtrasOff >>> 0) & bit) : !(FX_OFF_BY_DEFAULT & bit); }

const ForkExtras = (() => {
  const list = document.getElementById('fx-list');
  let lastOff = -1;

  // The virtual terminal the host runs is the one it started with (the Hello frame's fs-no-vt), whatever the choice.
  const vtRuns = () => !document.body.classList.contains('fs-no-vt');

  function render() {
    list.innerHTML = '';
    for (const x of FORK_EXTRAS) {
      const on = extraOn(x.bit);
      const row = document.createElement('div'); row.className = 'fx-row';
      if (x.bit === FX.KMH) row.dataset.keepKmh = ''; // its own words keep "km/h" with the switch off (i18n.js)
      row.innerHTML = '<div class="fx-head"><span class="fx-name"></span><button class="rc-tgl fx-tgl"></button></div>'
        + '<div class="fx-what fx-on"><b></b> <span></span></div><div class="fx-what fx-off"><b></b> <span></span></div>'
        + '<div class="fx-wait"></div><div class="fx-note"></div>';
      row.querySelector('.fx-name').textContent = x.name;
      const btn = row.querySelector('.fx-tgl');
      btn.textContent = on ? tr('On') : tr('Off');
      btn.classList.toggle('on', on);
      btn.addEventListener('pointerdown', e => {
        e.stopPropagation();
        transport.send('extras.set|' + x.key + '|' + (on ? '0' : '1'));
      });
      row.querySelector('.fx-on b').textContent = tr('On:');
      row.querySelector('.fx-on span').textContent = x.on;
      row.querySelector('.fx-off b').textContent = tr('Off:');
      row.querySelector('.fx-off span').textContent = x.off + ' ' + tr('(official)');
      row.querySelector(on ? '.fx-on' : '.fx-off').classList.add('cur');
      if (x.autoSteerOff) row.querySelector('.fx-note').textContent = tr('Switched only with AutoSteer off: it changes the steering.');
      if (x.sim10xOff) row.querySelector('.fx-note').textContent = tr('Switched only with the simulator\'s 10x off.');
      if (x.offByDefault) row.querySelector('.fx-note').textContent = tr('Off until it is switched on here, as official.');
      if (x.atNextStart && on !== vtRuns())
        row.querySelector('.fx-wait').textContent = on
          ? tr('On the next time AgOpenWeb starts.') : tr('Off the next time AgOpenWeb starts.');
      list.appendChild(row);
    }
  }

  // Every Config frame: the page's extras put in force when the choice changed.
  function onConfig(c) {
    const off = (c && c.forkExtrasOff) >>> 0;
    if (off !== lastOff) {
      lastOff = off;
      for (const x of FORK_EXTRAS) document.body.classList.toggle('fx-off-' + x.key, !!(off & x.bit));
      // Web cards and AgShare follow the switch at once, as the host's FeatureSwitches do.
      document.body.classList.toggle('fs-no-webcards', !!(off & FX.WEB_CARDS));
      document.body.classList.toggle('fs-no-agshare', !!(off & FX.AGSHARE));
      // Switched off, the open cards are closed, so their pages stop (WebCards.disable).
      if (!(off & FX.WEB_CARDS)) WebCards.enable(); else WebCards.disable();
      // The field tools switched off while an area is being drawn: the drawing ends (the host clears the area).
      if ((off & FX.FIELD_TOOLS) && areaDraw) endAreaDraw();
      brShowTo(); // the bug report's recipient: the official maintainers with its extra off
      // km/h or kph: the unit label, and every text on the page that says it (i18n.js).
      UNIT_DEFS.kmh.metric = off & FX.KMH ? 'kph' : 'km/h';
      applyUnits();
      I18n.setKph(!!(off & FX.KMH));
    }
    if (document.getElementById('forkextras').classList.contains('open')) render();
  }

  LN_NAV_PANELS.push('forkextras');
  document.getElementById('forkextras').addEventListener('pointerdown', e => e.stopPropagation());
  document.getElementById('fm-forkextras').addEventListener('pointerdown', e => {
    e.stopPropagation();
    lnOpen('forkextras', 'ln-filemenu', render);
  });

  return { onConfig, render };
})();
// The bug report panel's recipient (app-menu.js, loaded before this file), now that extraOn is defined.
brShowTo();
