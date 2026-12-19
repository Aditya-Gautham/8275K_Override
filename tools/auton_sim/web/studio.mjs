// Shared shell for both the 3D renderer and the 2D fallback.
const $ = id => document.getElementById(id);
const icons = {
  back:'M20 12H4m7-7-7 7 7 7',
  route:'M7 6h10a4 4 0 0 1 0 8H7a2 2 0 0 0 0 4h9M3 6a2 2 0 1 0 4 0 2 2 0 1 0-4 0M16 18a2 2 0 1 0 4 0 2 2 0 1 0-4 0',
  rotate:'M4 9a8.5 8.5 0 1 1 .8 8M4 4v5h5M9 10h6v6H9z',
  field:'M3 5h18v14H3zM12 5v14M3 10h3v4H3m18 0h-3v-4h3',
  refresh:'M20 10a8 8 0 0 0-14-3l-2 3m0-6v6h6m-6 4a8 8 0 0 0 14 3l2-3m0 6v-6h-6',
  graph:'M3 4v16h18M6 15l4-6 4 4 6-8',
  film:'M3 5h18v14H3zM7 5v14m10-14v14M3 10h4m10 0h4M3 14h4m10 0h4',
  record:'M21 12a9 9 0 1 1-18 0 9 9 0 1 1 18 0M16 12a4 4 0 1 1-8 0 4 4 0 1 1 8 0',
  driver:'M8 5h8q4 0 5 5l1 7q0 4-3 2l-4-4H9l-4 4q-3 2-3-2l1-7q1-5 5-5ZM6 10h4M8 8v4m7-1h.1M18 9h.1',
  keyboard:'M2 5h20v14H2zM5 9h.1M9 9h.1M13 9h.1M17 9h.1M7 12h.1M11 12h.1M15 12h.1M8 15h8',
  stop:'M5 5h14v14H5z',
  settings:'M10 2h4l.7 2.6 2.2 1.3 2.7-.6 2 3.4-1.9 2V13l1.9 2-2 3.5-2.7-.6-2.2 1.3L14 22h-4l-.8-2.8-2.1-1.3-2.7.6-2-3.5 1.9-2v-2.3l-1.9-2 2-3.4 2.7.6 2.1-1.3ZM15.3 12a3.3 3.3 0 1 1-6.6 0 3.3 3.3 0 1 1 6.6 0',
  cube:'M12 2l9 5v10l-9 5-9-5V7zM3 7l9 5 9-5m-9 5v10',
  fit:'M4 9V4h5m6 0h5v5m0 6v5h-5m-6 0H4v-5',
  focus:'M20 12a8 8 0 1 1-16 0 8 8 0 1 1 16 0M2 12h5m10 0h5M12 2v5m0 10v5m0-10h.01',
  trail:'M5 17C5 4 18 21 19 7M3 19a2 2 0 1 0 4 0 2 2 0 1 0-4 0M17 5a2 2 0 1 0 4 0 2 2 0 1 0-4 0',
  sliders:'M3 6h4m4 0h10M3 12h10m4 0h4M3 18h4m4 0h10M7 4v4h4V4zM13 10v4h4v-4zM7 16v4h4v-4z',
  help:'M21 12a9 9 0 1 1-18 0 9 9 0 1 1 18 0M9 9a3 3 0 1 1 5 2.3c-1 .7-2 1-2 2.7m0 3h.01',
  panel:'M3 4h18v16H3zM15 4v16',
  lift:'M3 20h18M5 4v12h14V4M12 3v10m-4-6 4-4 4 4',
  claw:'M12 3v5M4 16l2-8h12l2 8-4 5M4 16l4 5',
  code:'M7 7l-5 5 5 5m10-10 5 5-5 5M14 4l-4 16',
  contact:'M3 8l5 4-5 4M21 8l-5 4 5 4M10 4l2 4 2-4m-4 16 2-4 2 4',
  warning:'M12 3L2 20h20zM12 9v4m0 3.5h.01',
  export:'M4 14v6h16v-6m-8 1V3m-5 5 5-5 5 5',
  next:'M6 5l10 7-10 7zM19 5v14',prev:'M18 5 8 12l10 7zM5 5v14',
  play:'M7 4.8v14.4L19 12z',pause:'M6 5h4v14H6zM14 5h4v14h-4z',
  restart:'M4 11a8 8 0 1 1 2 7M4 5v6h6',
  stepBack:'M6 5v14M18 5l-8 7 8 7',stepNext:'M18 5v14M6 5l8 7-8 7',
  more:'M4 12h.01M12 12h.01M20 12h.01',
};

export function setPlaying(playing) {
  const button = $('play'), label = playing ? 'Pause' : 'Play';
  button.setAttribute('aria-label', label);
  button.title = label + ' (Space)';
  button.querySelector('path').setAttribute('d', playing ? icons.pause : icons.play);
}

export function selectWorkspace(id) {
  document.body.dataset.screen = id;
  for (const button of document.querySelectorAll('[data-workspace]')) {
    const active = button.dataset.workspace === id;
    button.setAttribute('aria-pressed', active);
    $(button.dataset.workspace).hidden = !active;
  }
  $('backField').hidden = id === 'playback';
  document.querySelector('footer').hidden = ['real', 'configuration', 'driver'].includes(id);
}

function setInspector(open) {
  $('inspector').hidden = !open;
  $('openInspector').hidden = open;
  $('openInspector').setAttribute('aria-expanded', open);
}

export function showPanel(id) {
  setInspector(true);
  const overview = id === 'inspect';
  for (const panel of document.querySelectorAll('#inspector > .panel')) panel.hidden = panel.id !== id;
  $('inspector').dataset.detail = id;
  $('overviewBack').hidden = overview;
  $('detailTitle').textContent = $(id).getAttribute('aria-label');
  if (id === 'source') {
    $('events').querySelector('.current')?.scrollIntoView({block:'nearest'});
  }
}

export function initStudio() {
  for (const element of document.querySelectorAll('[data-icon]')) {
    const d = icons[element.dataset.icon];
    element.insertAdjacentHTML('afterbegin', '<svg aria-hidden="true" class="icon" viewBox="0 0 24 24"><path d="'+d+'"/></svg>');
  }
  selectWorkspace('playback');
  const compact = matchMedia('(max-width: 800px)');
  showPanel('inspect');
  setInspector(!compact.matches);
  compact.addEventListener('change', e => setInspector(!e.matches));
  $('openInspector').onclick = () => setInspector(true);
  $('hideInspector').onclick = () => setInspector(false);
  $('backField').onclick = () => $('tab-playback').click();
  for (const button of document.querySelectorAll('[data-panel]')) {
    button.setAttribute('aria-controls',button.dataset.panel);
    button.onclick = () => { showPanel(button.dataset.panel); $('overviewBack').focus({preventScroll:true}); };
  }
  $('overviewBack').onclick = () => {
    const previous = $('inspector').dataset.detail;
    showPanel('inspect');
    document.querySelector('[data-panel="'+previous+'"]')?.focus({preventScroll:true});
  };
  document.addEventListener('click', e => {
    for (const pop of document.querySelectorAll('.popover[open]')) {
      if (!pop.contains(e.target) || e.target.closest('.flyout button:not(#previousFrame, #nextFrame)')) pop.open = false;
    }
  });
  document.addEventListener('keydown', e => {
    if (e.key === 'Escape') {
      const pop = document.querySelector('.popover[open]');
      if (pop) { pop.open = false; pop.querySelector('summary').focus(); }
      else if (!$('backField').hidden) $('backField').click();
      else if (!$('inspector').hidden && !$('overviewBack').hidden) $('overviewBack').click();
      else setInspector(false);
    }
    if (e.key.toLowerCase() === 'i' && !e.ctrlKey && !e.metaKey && !e.altKey &&
        $('backField').hidden && !e.target.closest('input,select,textarea,[contenteditable]')) {
      setInspector($('inspector').hidden);
    }
  });
}
