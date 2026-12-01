// AgOpenWeb
// Copyright (C) 2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0
//
// The Bar Buttons page (app menu): the buttons of the map's bars the operator never uses, hidden on this computer (fork only).

// Each button that can be hidden: its bit and key (BarButton and BarButtons.All in AgOpenWeb.Models, the same ones),
// its bar and its name. The buttons themselves are marked data-bb="key" in index.html (a pair, as the nudge arrows,
// shares a key). AutoSteer, the section buttons, the U-turn button and the File / Application Menu are not here: they
// always show. The host keeps the choice in AppSettings and sends it at the end of the Config frame
// (config.barButtonsHidden); Fork Extras › Buttons hidden on the Bar Buttons page off shows them all, as official.
const BAR_BUTTONS = [
  { key: 'skipRows', bit: 1, bar: 'bottom', name: tr('U-turn skip rows') },
  { key: 'skipMode', bit: 2, bar: 'bottom', name: tr('U-turn skip mode') },
  { key: 'mappingColour', bit: 4, bar: 'bottom', name: tr('Section mapping colour') },
  { key: 'resetTool', bit: 8, bar: 'bottom', name: tr('Reset tool heading') },
  { key: 'sectionsInHeadland', bit: 16, bar: 'bottom', name: tr('Section control in headland') },
  { key: 'headland', bit: 32, bar: 'bottom', name: tr('Headland on/off') },
  { key: 'flags', bit: 64, bar: 'bottom', name: tr('Flags') },
  { key: 'nudge', bit: 128, bar: 'bottom', name: tr('Nudge line left and right') },
  { key: 'snapToPivot', bit: 256, bar: 'bottom', name: tr('Snap to pivot') },
  { key: 'tramLines', bit: 512, bar: 'bottom', name: tr('Tram lines') },
  { key: 'abLineMenu', bit: 1024, bar: 'bottom', name: tr('AB line options') },
  { key: 'contour', bit: 2048, bar: 'right', name: tr('Contour') },
  { key: 'nextTrack', bit: 4096, bar: 'right', name: tr('Next and previous track') },
  { key: 'autoTrack', bit: 8192, bar: 'right', name: tr('Auto track') },
  { key: 'screenAlerts', bit: 16384, bar: 'left', name: tr('Screen & Alerts') },
  { key: 'tools', bit: 32768, bar: 'left', name: tr('Tools') },
  { key: 'vehicle', bit: 65536, bar: 'left', name: tr('Vehicle & Tool Configuration') },
  { key: 'autoSteerConfig', bit: 131072, bar: 'left', name: tr('AutoSteer Configuration') },
  { key: 'fieldOps', bit: 262144, bar: 'left', name: tr('Field Operations') },
  { key: 'fieldTools', bit: 524288, bar: 'left', name: tr('Field Tools') },
  { key: 'vt', bit: 1048576, bar: 'left', name: tr('Virtual Terminal') },
  { key: 'webCards', bit: 2097152, bar: 'left', name: tr('Web Cards') },
  { key: 'network', bit: 4194304, bar: 'left', name: tr('Network IO') },
];
const BAR_NAMES = { bottom: tr('Bottom bar'), right: tr('Right bar'), left: tr('Left bar') };

const BarButtons = (() => {
  const list = document.getElementById('bb-list');
  let lastHidden = -1, lastOn = null;

  const hiddenNow = () => (config && config.barButtonsHidden) >>> 0;

  // The button's own picture on the page (an icon, or its words for a text button), as it looks on the bar now.
  function picture(key) {
    const el = document.querySelector('[data-bb="' + key + '"]');
    const img = el && el.querySelector('img');
    if (img && img.getAttribute('src')) {
      const i = document.createElement('img'); i.className = 'bb-ic'; i.src = img.src; i.alt = ''; return i;
    }
    const t = document.createElement('span'); t.className = 'bb-ic bb-txt'; t.textContent = el ? el.textContent.trim() : '';
    return t;
  }

  function render() {
    list.innerHTML = '';
    const hidden = hiddenNow();
    for (const bar of ['bottom', 'right', 'left']) {
      const head = document.createElement('div'); head.className = 'cfg-label bb-bar'; head.textContent = BAR_NAMES[bar];
      list.appendChild(head);
      for (const b of BAR_BUTTONS.filter(x => x.bar === bar)) {
        const hide = !!(hidden & b.bit);
        const row = document.createElement('div'); row.className = 'bb-row';
        const name = document.createElement('span'); name.className = 'bb-name'; name.textContent = b.name;
        const btn = document.createElement('button'); btn.className = 'rc-tgl bb-tgl';
        btn.textContent = hide ? tr('Hidden') : tr('Shown');
        btn.classList.toggle('on', !hide);
        btn.addEventListener('pointerdown', e => {
          e.stopPropagation();
          transport.send('buttons.hide|' + b.key + '|' + (hide ? '0' : '1'));
        });
        row.append(picture(b.key), name, btn);
        list.appendChild(row);
      }
    }
  }

  // Every Config frame: the buttons hidden put in force when the choice or the extra changed.
  function onConfig(c) {
    const hidden = (c && c.barButtonsHidden) >>> 0, on = extraOn(FX.BAR_BUTTONS);
    if (hidden !== lastHidden || on !== lastOn) {
      lastHidden = hidden; lastOn = on;
      for (const b of BAR_BUTTONS)
        for (const el of document.querySelectorAll('[data-bb="' + b.key + '"]'))
          el.classList.toggle('bb-hidden', on && !!(hidden & b.bit));
    }
    if (document.getElementById('barbuttons').classList.contains('open')) render();
  }

  LN_NAV_PANELS.push('barbuttons');
  document.getElementById('barbuttons').addEventListener('pointerdown', e => e.stopPropagation());
  document.getElementById('fm-barbuttons').addEventListener('pointerdown', e => {
    e.stopPropagation();
    lnOpen('barbuttons', 'ln-filemenu', render);
  });
  document.getElementById('bb-showall').addEventListener('pointerdown', e => {
    e.stopPropagation();
    transport.send('buttons.hide|all|0');
  });

  return { onConfig, render };
})();
