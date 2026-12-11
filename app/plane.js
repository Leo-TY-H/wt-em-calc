// Plane info (Leo, 2026-11-19): performance, propulsion, mass, aerodynamic and limit figures of up to eight aircraft at
// their settings, their flap speed limits (automatic retraction, critical speed, extension limit) and their radiator
// curves (cooling factor k and drag against opening; POST /api/plane, scripts/plane_info.py). Laid out like the engine
// page; uses app.js's catalog (state.meta), api(), name helpers, settings rules and loadout editor.
// Settings (Leo, 2026-12-10: the full aircraft settings menu): each entry carries the EM page's own settings object
// (app.js conditionsFrom / aircraftConditions) and the popup holds every field of the EM page's popup. A row that
// comes over from the EM page brings its settings; changes made here stay on this page.
(() => {
  'use strict';
  const el = id => document.getElementById(id);
  const root = el('plane-workspace');
  if (!root) return;
  const MAX = 8, defaults = {altitude: 0};
  const EMPTY = '<div class="empty"><span class="empty-glyph">⌁</span><h2>Add an aircraft and press Calculate</h2></div>';

  root.innerHTML = `<aside class="sidebar"><form id="plane-form" novalidate>
    <fieldset id="plane-picker"><legend class="visually-hidden">Add aircraft</legend>
      <input id="plane-search" type="search" placeholder="Search aircraft…" autocomplete="off" aria-label="Search aircraft" aria-controls="plane-list">
      <div id="plane-list" class="aircraft-list" aria-label="Available aircraft"></div>
      <p id="plane-search-empty" class="hint" hidden>No aircraft match your search.</p>
    </fieldset>
    <div id="plane-selected" aria-label="Added aircraft"></div>
    <div class="sidebar-actions"><p id="plane-ready" class="hint" hidden></p>
      <div class="action-row"><button id="plane-run" class="primary-button" type="submit" disabled>Calculate</button><button id="plane-reset" class="secondary-button reset-button" type="button">Reset</button></div></div>
  </form></aside>
  <main>
    <div id="plane-error" class="error" role="alert" hidden></div>
    <div id="plane-empty" class="plane-empty">${EMPTY}</div>
    <div id="plane-body" class="plane-body">
      <div id="plane-tables" class="plane-tables" hidden></div>
      <div id="plane-charts" class="plane-charts" hidden>
        <section class="chart-card" id="plane-flaps-card"><h3>FLAP SPEEDS</h3><div id="plane-flaps-chart" class="plane-chart" aria-label="Flap schedule and critical speed"></div></section>
        <section class="chart-card" id="plane-gears-card"><h3>SUPERCHARGER GEAR SWITCH</h3><div id="plane-gears-chart" class="plane-chart" aria-label="Supercharger gear switch altitude against indicated airspeed"></div></section>
        <div id="plane-radiator-cards" class="plane-pair">
          <section class="chart-card"><h3>RADIATOR FACTOR K</h3><div id="plane-factor-chart" class="plane-chart small" aria-label="Radiator cooling factor against opening"></div></section>
          <section class="chart-card"><h3>RADIATOR DRAG</h3><div id="plane-drag-chart" class="plane-chart small" aria-label="Radiator drag coefficient against opening"></div></section>
        </div>
      </div>
    </div>
    <section id="plane-version-changes" class="version-changes" hidden></section>
  </main>
  <dialog id="plane-dialog" class="entry-dialog" aria-labelledby="plane-dialog-title"><header class="entry-dialog-header"><div><span class="eyebrow">AIRCRAFT SETTINGS</span><h2 id="plane-dialog-title"></h2></div><button type="button" id="plane-dialog-close" class="text-button" aria-label="Close settings">✕</button></header>
    <div class="entry-dialog-body"><div id="plane-version" class="version-picker" hidden></div>
      <div id="plane-sweep-field" hidden><label class="field">Wing sweep <output id="plane-sweep-label">0%</output><input id="plane-sweep" type="range" min="0" max="100" step="1" value="0"></label></div>
      <label class="field">Altitude <div class="input-unit"><input id="plane-altitude" type="number" min="0" max="30000" step="1" value="${defaults.altitude}" required aria-label="Altitude"><span>m</span></div></label>
      <label class="field">Fuel load <output id="plane-fuel-label">30%</output><input id="plane-fuel" type="range" min="1" max="100" step="1" value="30"></label>
      <label id="plane-booster-fuel-field" class="field" hidden>Booster propellant <output id="plane-booster-fuel-label">100%</output><input id="plane-booster-fuel" type="range" min="0" max="100" step="1" value="100"></label>
      <label class="field">Throttle <output id="plane-throttle-label">110%</output><input id="plane-throttle" type="range" min="0" max="110" step="1" value="110"></label>
      <label id="plane-boosters-field" class="check-row" hidden><input id="plane-boosters" type="checkbox"> Booster on</label>
      <div id="plane-manual-field"><label class="check-row"><input id="plane-manual" type="checkbox"> Manual engine controls</label>
        <div id="plane-manual-settings">
          <div id="plane-pitch-field"><label id="plane-pitch-auto-field" class="check-row"><input id="plane-pitch-auto" type="checkbox" checked> Automatic propeller control</label>
            <label class="field"><span id="plane-pitch-name">Propeller control</span> <output id="plane-pitch-label">Automatic</output><input id="plane-pitch" type="range" min="0" max="100" step="1" value="50"></label></div>
          <div id="plane-oil-radiator-field"><label class="field">Oil radiator <output id="plane-oil-radiator-label">0%</output><input id="plane-oil-radiator" type="range" min="0" max="100" step="1" value="0"></label></div>
          <div id="plane-radiator-field"><label class="field"><span id="plane-radiator-name">Radiator</span> <output id="plane-radiator-label">0%</output><input id="plane-radiator" type="range" min="0" max="100" step="1" value="0"></label></div>
        </div></div>
      <div id="plane-flaps-field" class="field"><label for="plane-flaps">Flaps</label> <output id="plane-flaps-label">0%</output><input id="plane-flaps" type="range" min="0" max="100" step="1" value="0">
        <div id="plane-flap-modes" class="flap-modes" role="group" aria-label="Flap positions"><button type="button" data-flap-mode="combat" aria-pressed="false">Combat</button><button type="button" data-flap-mode="takeoff" aria-pressed="false">Takeoff</button><button type="button" data-flap-mode="landing" aria-pressed="false">Landing</button></div></div>
      <div class="field loadout-field"><div class="loadout-field-heading"><span>Loadout</span><button type="button" id="plane-loadout-edit" class="text-button">Change…</button></div>
        <div id="plane-loadout-summary" class="loadout-summary"></div><small id="plane-loadout-detail"></small></div>
      <div class="divider"></div>
      <div class="field">Control mode<div class="mode-switch control-mode-switch" role="radiogroup" aria-label="Control mode">${Object.entries(CONTROL_MODES).map(([k, m]) =>
        `<label><input type="radio" name="plane-control-mode" value="${k}"><span>${m.label}</span></label>`).join('')}</div></div>
      <div class="field" id="plane-turn-field">Turn<div class="mode-switch" role="radiogroup" aria-label="Turn direction"><label><input type="radio" name="plane-turn" value="left" checked><span>Left</span></label><label><input type="radio" name="plane-turn" value="right"><span>Right</span></label></div></div>
      <div class="divider"></div>
      <label id="plane-vehicle-field" class="field" hidden>Armament variant<select id="plane-vehicle"></select></label>
      <label class="field">Additional mass at CG<div class="input-unit"><input id="plane-mass" type="number" min="0" max="5000" step="any" value="0" aria-label="Additional mass at CG"><span>kg</span></div></label>
      <div class="divider"></div>
      <div class="apply-settings"><button id="plane-apply-all" type="button">Apply these settings to all added aircraft</button><span id="plane-apply-status" class="hint" role="status" aria-live="polite"></span></div></div></dialog>`;

  let entries = [], nextEntry = 1, results = new Map(), running = false, shown = null, editing = null;
  const catalog = () => (typeof state !== 'undefined' && state.meta) ? state.meta.aircraft : null;
  const showError = text => { el('plane-error').textContent = text; el('plane-error').hidden = !text; };
  const aircraftOf = entry => metaOf(entry.version)?.aircraft?.[entry.aircraft_id] ?? catalog()?.[entry.aircraft_id];
  const versionSuffix = e => window.GameVersions?.enabled() && (e.version || shown?.entries.some(x => x.version)) ? ` · ${e.version || GameVersions.default}` : '';
  // The request carries the entry's settings as the EM page sends an entry's (normalized for the aircraft and build).
  const body = entry => ({aircraft: entry.aircraft_id, settings: requestConditions(aircraftConditions(entry.aircraft_id, entry.c, entry.version))});
  const key = entry => JSON.stringify({...body(entry), version: entry.version});

  // ---- Aircraft list and cards (as the engine page) ----------------------------------------
  function populate() {
    const aircraft = catalog();
    const symbol = a => Number(cleanName(a.name) !== sortName(a.name));
    const rows = Object.entries({...state.extraAircraft, ...aircraft}).filter(([, a]) => !a.bomb_plane).sort(([, a], [, b]) => Number(b.supported) - Number(a.supported) ||
      sortName(a.name).localeCompare(sortName(b.name), undefined, {numeric: true}) || symbol(a) - symbol(b) || a.name.localeCompare(b.name));
    el('plane-list').innerHTML = rows.map(([id, a]) => `<div class="aircraft-option" data-search="${escapeText(id + ' ' + a.name)}" data-supported="${!!a.supported}" title="${escapeText(a.supported ? '' : a.reason || '')}"><span><strong>${escapeText(cleanName(a.name))}</strong><small><code>${escapeText(nameCode(a.name) || id)}</code>${a.only_in ? escapeText(' · Only in ' + a.only_in) : ''}</small></span><button type="button" data-add="${escapeText(id)}"${a.only_in ? ` data-version="${escapeText(a.only_in)}"` : ''} aria-label="Add ${escapeText(a.name)}"${a.supported ? '' : ' disabled'}>Add</button></div>`).join('');
    filter(); renderEntries(); updateForm();
  }
  function filter() {
    const normalize = text => text.toLowerCase().normalize('NFKD').replace(/[^a-z0-9]/g, '');
    const query = normalize(el('plane-search').value); let visible = 0;
    for (const row of el('plane-list').children) {
      row.hidden = !normalize(row.dataset.search).includes(query); if (!row.hidden) visible++;
      row.querySelector('button').disabled = row.dataset.supported !== 'true' || entries.length >= MAX || running;
    }
    el('plane-list').hidden = !query || !visible;
    el('plane-search-empty').hidden = !query || visible > 0;
  }
  function renderEntries() {
    el('plane-selected').innerHTML = entries.map((e, i) => {
      const a = aircraftOf(e), name = a?.name || e.aircraft_id, off = running ? ' disabled' : '';
      return `<article class="aircraft-entry ${e.id === editing ? 'active' : ''}" data-entry="${e.id}" style="--entry-color:${entryColors[i]}">
        <div class="entry-heading"><span class="entry-number">${i + 1}</span><strong>${escapeText(cleanName(name))}</strong>${window.GameVersions?.enabled() ? `<code class="entry-version" title="${escapeText(GameVersions.rulesNote(e.version))}">${escapeText(GameVersions.rowLabel(e.version, aircraftOf(e)))}</code>` : ''}</div>
        <div class="entry-actions"><button type="button" class="entry-edit entry-icon" data-action="configure" aria-haspopup="dialog" aria-label="Edit settings of entry ${i + 1}" title="Edit settings"${off}>${EDIT_ICON}</button>
        <button type="button" class="entry-icon" data-action="duplicate" aria-label="Duplicate entry ${i + 1}" title="Duplicate"${entries.length >= MAX || running ? ' disabled' : ''}>${COPY_ICON}</button>
        <button type="button" class="entry-icon" data-action="remove" aria-label="Remove entry ${i + 1}" title="Remove"${off}>${REMOVE_ICON}</button></div></article>`;
    }).join('');
  }
  // c: the EM page's settings object for this aircraft and build (app.js aircraftConditions: ammunition only where the
  // aircraft has it, flaps 0 without flaps, loadouts per aircraft, throttle capped without WEP, ...).
  const settingsFor = (aircraft_id, from, version) => structuredClone(aircraftConditions(aircraft_id, from || state.meta.defaults, version));
  const addEntry = (aircraft_id, from = null, version = from?.version) => {
    if (entries.length >= MAX) return;
    // These rows also travel to the other calculators, whose API requires entry_ identifiers.
    let id; do { id = `entry_plane_${nextEntry++}`; } while (entries.some(entry => entry.id === id));
    entries.push({id, aircraft_id, ...(version ? {version} : {}), c: settingsFor(aircraft_id, from?.c, version)});
    renderEntries(); filter(); updateForm();
  };
  el('plane-list').addEventListener('click', event => {
    const button = event.target.closest('[data-add]'); if (button && !button.disabled) addEntry(button.dataset.add, null, button.dataset.version);
  });
  el('plane-selected').addEventListener('click', event => {
    const button = event.target.closest('[data-action]'); if (!button || button.disabled || running) return;
    const index = entries.findIndex(e => e.id === button.closest('[data-entry]').dataset.entry), entry = entries[index];
    if (button.dataset.action === 'duplicate') return addEntry(entry.aircraft_id, entry);
    if (button.dataset.action === 'remove') { entries.splice(index, 1); renderEntries(); filter(); updateForm(); render(); return; }
    editing = entry.id; showSettings(); renderEntries();
    window.GameVersions?.picker(el('plane-version'), {file: aircraftOf(entry)?.fm_id || entry.aircraft_id, kind: 'fm', current: entry.version, onPick: version => setVersion(entry, version)});
    el('plane-dialog-title').textContent = `${index + 1} · ${cleanName(aircraftOf(entry)?.name || entry.aircraft_id)}`;
    el('plane-dialog').style.setProperty('--entry-color', entryColors[index]);
    el('plane-dialog').showModal();
  });

  // The row changes at once. The build's own values and checks follow when its data arrives, unless the row has moved on.
  async function setVersion(entry, version) {
    const previous = entry.version, current = () => entry.version === version && entries.includes(entry);
    const apply = value => { if (value) entry.version = value; else delete entry.version; renderEntries(); updateForm(); };
    const back = text => { if (current()) apply(previous); return text; };
    apply(version);
    try { await GameVersions.ensure(version); } catch (cause) { return back(cause.message); }
    if (!current()) return undefined;
    const row = metaOf(version).aircraft[entry.aircraft_id];
    if (!row) return back('This aircraft is not in that build.');
    if (!row.supported) return back('Not available in that build: ' + (row.reason || 'model integration pending'));
    entry.c = settingsFor(entry.aircraft_id, entry.c, version);
    const note = await dropMissingLoadout(row, entry.aircraft_id, entry.c, version);
    if (!current()) return undefined;
    if (editing === entry.id) showSettings();
    renderEntries(); updateForm();
    return {note: note || (row.data_version_used ? `That build couldn't compile this aircraft, so it uses data from ${row.data_version_used}.` : '')};
  }

  // ---- Settings popup: applies as it changes; ✕, Escape or a click outside puts it away ------
  // The EM page's popup, field for field, with its rules (app.js showCondition, syncLabels, saveCondition).
  const RANGES = {fuel: 'fuel_percent', 'booster-fuel': 'booster_fuel_percent', sweep: 'sweep_percent', flaps: 'flaps_percent',
    pitch: 'propeller_pitch_percent', 'oil-radiator': 'oil_radiator_percent', radiator: 'radiator_percent'};
  const editingEntry = () => entries.find(e => e.id === editing);
  function showSettings() {
    const entry = editingEntry(), a = aircraftOf(entry), c = entry.c, variants = a?.ammunition?.variants;
    for (const [id, k] of Object.entries(RANGES)) el('plane-' + id).value = c[k] ?? (k === 'booster_fuel_percent' ? 100 : 0);
    el('plane-altitude').value = c.altitude_m; el('plane-mass').value = c.extra_mass_kg;
    el('plane-manual').checked = !!c.manual_engine_controls; el('plane-pitch-auto').checked = c.propeller_pitch_auto !== false;
    el('plane-boosters').checked = !!c.boosters;
    // The cap first: a range input clamps a value above its current max.
    el('plane-throttle').max = throttleTop(entry.aircraft_id, entry.version);
    el('plane-throttle').value = Math.round(throttleReading(c.throttle * 100, +el('plane-throttle').max));
    el('plane-vehicle-field').hidden = !variants || Object.keys(variants).length < 2;
    el('plane-vehicle').innerHTML = variants ? Object.keys(variants).map(v => `<option value="${escapeText(v)}">${escapeText(a.vehicle_names?.find(n => n.vehicle_id === v)?.display_name || v)}</option>`).join('') : '';
    if (variants) el('plane-vehicle').value = c.ammunition_vehicle;
    root.querySelector(`input[name=plane-control-mode][value=${controlMode(c)}]`).checked = true;
    // A server without the autotrim or turn setting (older release) has no Realistic mode and only left turns.
    root.querySelector('input[name=plane-control-mode][value=realistic]').closest('label').hidden = !('autotrim' in state.meta.defaults);
    root.querySelector(`input[name=plane-turn][value=${c.turn_direction === 'right' ? 'right' : 'left'}]`).checked = true;
    el('plane-turn-field').hidden = !('turn_direction' in state.meta.defaults);
    el('plane-apply-all').disabled = entries.length < 2; el('plane-apply-status').textContent = '';
    showLoadoutSummary(entry);
    syncSettings();
  }
  function syncSettings() {
    const entry = editingEntry(), a = aircraftOf(entry), caps = a?.manual_controls || {};
    for (const id of ['fuel', 'booster-fuel', 'sweep', 'flaps', 'oil-radiator', 'radiator']) el(`plane-${id}-label`).textContent = el('plane-' + id).value + '%';
    el('plane-throttle-label').textContent = el('plane-throttle').value + '%';
    el('plane-sweep-field').hidden = !a?.has_sweep;
    el('plane-flaps-field').hidden = !a?.has_flaps;
    for (const button of el('plane-flap-modes').children) {
      const percent = a?.flaps?.modes[button.dataset.flapMode];
      button.disabled = percent == null; button.setAttribute('aria-pressed', String(!button.disabled && +el('plane-flaps').value === Math.round(percent)));
    }
    const fitted = !!entry && boostersFitted(entry.aircraft_id, a, entry.c, entry.version);
    el('plane-booster-fuel-field').hidden = !fitted || !('booster_fuel_percent' in state.meta.defaults);
    el('plane-boosters-field').hidden = !fitted || +el('plane-booster-fuel').value === 0;
    el('plane-manual-field').hidden = !a || ['jet', 'rocket'].includes(a.propulsion);
    el('plane-manual-settings').hidden = !el('plane-manual').checked;
    el('plane-pitch-field').hidden = !caps.propeller_pitch; el('plane-pitch-auto-field').hidden = !caps.propeller_auto;
    const auto = !caps.propeller_pitch || !!caps.propeller_auto && el('plane-pitch-auto').checked;
    el('plane-pitch').disabled = auto; el('plane-pitch-label').textContent = auto ? 'Automatic' : el('plane-pitch').value + '%';
    el('plane-pitch-name').textContent = caps.pitch_kind === 'RPM governor' ? 'Propeller RPM setting' : caps.pitch_kind === 'Blade angle' ? 'Propeller blade-angle setting' : 'Propeller control';
    el('plane-oil-radiator-field').hidden = !caps.oil_radiator; el('plane-radiator-field').hidden = !caps.radiator;
    el('plane-radiator-name').textContent = caps.common_radiator ? 'Radiator (oil + engine)' : 'Radiator';
  }
  function saveSettings() {
    const entry = editingEntry(); if (!entry) return;
    const c = entry.c, number = (id, old) => { const v = Number(el(id).value); return el(id).checkValidity() && Number.isFinite(v) ? v : old; };
    for (const [id, k] of Object.entries(RANGES)) if (k !== 'booster_fuel_percent' || c[k] !== undefined) c[k] = Number(el('plane-' + id).value);
    const mode = root.querySelector('input[name=plane-control-mode]:checked')?.value || 'mouse_aim';
    Object.assign(c, {altitude_m: number('plane-altitude', c.altitude_m), extra_mass_kg: number('plane-mass', c.extra_mass_kg),
      manual_engine_controls: el('plane-manual').checked, propeller_pitch_auto: el('plane-pitch-auto').checked, boosters: el('plane-boosters').checked,
      throttle: throttleLever(+el('plane-throttle').value, +el('plane-throttle').max) / 100, afterburner: +el('plane-throttle').value > 100,
      control_mode: mode, instructor: CONTROL_MODES[mode].instructor, torque_gyro: !CONTROL_MODES[mode].autotrim,
      ...('autotrim' in state.meta.defaults ? {autotrim: CONTROL_MODES[mode].autotrim} : {}),
      ...('turn_direction' in state.meta.defaults ? {turn_direction: root.querySelector('input[name=plane-turn]:checked')?.value === 'right' ? 'right' : 'left'} : {})});
    if (!aircraftOf(entry)?.has_flaps) c.flaps_percent = 0;
    syncSettings();
    el('plane-apply-status').textContent = ''; updateForm();
  }
  el('plane-dialog').addEventListener('input', event => { if (event.target.id !== 'plane-vehicle') saveSettings(); });
  el('plane-flap-modes').addEventListener('click', event => {
    const button = event.target.closest('[data-flap-mode]'), entry = editingEntry();
    if (!button || button.disabled || !entry) return;
    el('plane-flaps').value = Math.round(aircraftOf(entry).flaps.modes[button.dataset.flapMode]); saveSettings();
  });
  el('plane-vehicle').addEventListener('change', () => {
    // Each armament variant has its own pylons and presets (as the EM page).
    const entry = editingEntry(); if (!entry) return;
    entry.c = settingsFor(entry.aircraft_id, {...entry.c, ammunition_vehicle: el('plane-vehicle').value, loadout: '', stores_released: false}, entry.version);
    showLoadoutSummary(entry); syncSettings();
  });
  async function showLoadoutSummary(entry) {
    const a = aircraftOf(entry), c = entry.c;
    const available = !!a.loadouts?.supported, ammunition = !!ammunitionFor(a, c.ammunition_vehicle)?.supported;
    el('plane-loadout-edit').disabled = !available && !ammunition;
    el('plane-loadout-summary').textContent = loadoutText(c, cachedLoadouts(entry.aircraft_id, c.ammunition_vehicle, entry.version));
    el('plane-loadout-detail').textContent = c.loadout ? '' : c.default_ammunition ? ammunitionText(a, c.ammunition_vehicle) :
      available || ammunition ? 'Nothing aboard' : (a.loadouts?.reason || 'Loadouts are unavailable for this aircraft.');
    if (!available || !c.loadout) return;
    try {
      const info = await fetchLoadouts(entry.aircraft_id, c.ammunition_vehicle, entry.version);
      if (editing !== entry.id) return;
      el('plane-loadout-summary').textContent = loadoutText(c, info);
      el('plane-loadout-detail').textContent = loadoutFigures(loadoutTotals(c.loadout, info)) + (c.stores_released ? ' · stores released, racks stay' : '');
    } catch (cause) { el('plane-loadout-detail').textContent = 'Could not load loadouts: ' + cause.message; }
  }
  el('plane-loadout-edit').addEventListener('click', () => {
    const entry = entries.find(e => e.id === editing); if (!entry) return;
    openLoadoutEditor({id: entry.id, aircraft_id: entry.aircraft_id, version: entry.version, c: entry.c, applied() { if (editing === entry.id) { showLoadoutSummary(entry); saveSettings(); } }});
  });
  el('plane-apply-all').addEventListener('click', () => {
    // As the EM page: every setting to every entry; a loadout and armament variant only to the same aircraft.
    const source = editingEntry(); if (!source || entries.length < 2) return;
    saveSettings();
    for (const entry of entries) {
      if (entry === source) continue;
      const same = entry.aircraft_id === source.aircraft_id;
      entry.c = settingsFor(entry.aircraft_id, same ? source.c : {...source.c, loadout: '', stores_released: false, ammunition_vehicle: ''}, entry.version);
    }
    el('plane-apply-status').textContent = `Applied to all ${entries.length} aircraft.`;
  });
  el('plane-dialog-close').addEventListener('click', () => el('plane-dialog').close());
  el('plane-dialog').addEventListener('click', event => { if (event.target === el('plane-dialog')) el('plane-dialog').close(); });
  el('plane-dialog').addEventListener('close', () => { editing = null; renderEntries(); });
  el('plane-search').addEventListener('input', filter);
  el('plane-search').addEventListener('keydown', event => { if (event.key === 'Enter') event.preventDefault(); });

  // ---- Form -----------------------------------------------------------------------------
  function updateForm() { el('plane-run').disabled = running || !catalog() || !entries.length; }
  el('plane-reset').addEventListener('click', () => {
    if (running) return;
    for (const e of entries) e.c = settingsFor(e.aircraft_id, null, e.version);
    el('plane-search').value = ''; renderEntries(); filter(); updateForm(); render();
  });

  // ---- Calculation: one request per entry, the button filling as they finish --------------
  const RUN_LABEL = el('plane-run').innerHTML;
  function busy(on) {
    running = on; const run = el('plane-run');
    run.innerHTML = on ? 'Calculating…' : RUN_LABEL; run.classList.toggle('calculating', on); run.style.setProperty('--progress', '0%');
    el('plane-reset').disabled = on; renderEntries(); filter(); updateForm();
  }
  el('plane-form').addEventListener('submit', async event => {
    event.preventDefault(); if (running || !entries.length) return;
    const wanted = [...entries];
    showError(''); busy(true);
    try {
      for (const [i, entry] of wanted.entries()) {
        const id = key(entry);
        if (!results.has(id)) results.set(id, await api('/api/plane', {method: 'POST', headers: {'Content-Type': 'application/json'},
          body: JSON.stringify(body(entry))}, entry.version));
        el('plane-run').style.setProperty('--progress', `${(i + 1) / wanted.length * 100}%`);
      }
      shown = {entries: wanted.map(e => structuredClone(e))};
      render();
      window.GameVersions?.changes(el('plane-version-changes'), wanted.map(e => ({id: e.aircraft_id, kind: 'fm', version: e.version, name: cleanName(aircraftOf(e)?.name || e.aircraft_id)})));
    } catch (error) { showError(error.message); }
    finally { busy(false); }
  });

  // ---- Page -------------------------------------------------------------------------------
  // The calculated entries still on the page, each with its result and colour.
  function displayed() {
    if (!shown) return [];
    return shown.entries.map(e => {
      const index = entries.findIndex(x => x.id === e.id);
      return index < 0 ? null : {entry: e, index, color: entryColors[index], result: results.get(key(e))};
    }).filter(d => d?.result).map((d, _, all) => ({...d, repeated: all.filter(o => o.entry.aircraft_id === d.entry.aircraft_id).length > 1}));
  }
  // The entry's number only where the same aircraft is shown more than once (Leo, 2026-12-10: else it is redundant).
  const entryName = d => `${cleanName(d.result.name)}${d.repeated ? ` · ${d.index + 1}` : ''}${versionSuffix(d.entry)}`;
  function render() {
    const list = displayed(), flapped = list.filter(d => d.result.flaps.available), cooled = list.filter(d => d.result.radiators), geared = list.filter(d => d.result.gears?.length);
    el('plane-empty').hidden = !!list.length; el('plane-tables').hidden = !list.length; el('plane-charts').hidden = !flapped.length && !cooled.length && !geared.length;
    el('plane-flaps-card').hidden = !flapped.length; el('plane-gears-card').hidden = !geared.length; el('plane-radiator-cards').hidden = !cooled.length;
    for (const [id, on] of [['plane-flaps-chart', flapped.length], ['plane-gears-chart', geared.length], ['plane-factor-chart', cooled.length], ['plane-drag-chart', cooled.length]])
      if (!on && el(id).classList.contains('js-plotly-plot')) Plotly.purge(el(id));
    if (!list.length) return;
    renderTables(list);
    if (flapped.length) renderFlaps(flapped);
    if (geared.length) renderGears(geared);
    if (cooled.length) renderRadiators(cooled);
  }

  // One table across the whole page (Leo, 2026-12-10: "make the width of the table always the entire screen"): a label
  // column, then one equal column per aircraft sharing the rest of the width, values centred in it; a band per
  // section. Rows keep each aircraft's own order: a row only some aircraft have goes after the row it follows in its
  // own list. Below the narrowest readable width the table scrolls sideways.
  const LABEL_WIDTH = 236, VALUE_WIDTH = 192;
  function cell(row) {
    if (!row) return '—';
    const number = v => !Number.isFinite(v) ? '—' : row.signed ? (v < 0 ? '−' : '+') + fmt(Math.abs(v), row.digits) : fmt(v, row.digits);
    const text = typeof row.value === 'string' ? escapeText(row.value) : (Array.isArray(row.value) ? row.value.map(number).join(' / ') : number(row.value)) + (row.unit ? ' ' + escapeText(row.unit) : '');
    return text + (row.note ? ` <small>${escapeText(row.note)}</small>` : '');
  }
  // Where only one column of blocks fits (several aircraft), the charts sit in a row under the tables instead of one
  // under another, each at least 380 px wide.
  function renderTables(list) {
    const titles = [...new Set(list.flatMap(d => d.result.sections.map(s => s.title)))];
    el('plane-tables').innerHTML = `<table class="plane-sheet" style="min-width:${LABEL_WIDTH + VALUE_WIDTH * list.length}px"><colgroup><col style="width:${LABEL_WIDTH}px">${list.map(() => '<col>').join('')}</colgroup>` +
      `<thead><tr><th></th>${list.map(d => `<th scope="col" style="--entry-color:${d.color}">${escapeText(entryName(d))}</th>`).join('')}</tr></thead>` + titles.map(title => {
      const sections = list.map(d => d.result.sections.find(s => s.title === title)?.rows || []);
      const labels = [];
      for (const rows of sections) {
        let at = -1;
        for (const r of rows) { const i = labels.indexOf(r.label); if (i >= 0) at = i; else labels.splice(++at, 0, r.label); }
      }
      return `<tbody><tr class="plane-section"><th></th><th scope="colgroup" colspan="${list.length}">${escapeText(title)}</th></tr>${labels.map(label =>
        `<tr><td>${escapeText(label)}</td>${sections.map(rows => `<td>${cell(rows.find(r => r.label === label))}</td>`).join('')}</tr>`).join('')}</tbody>`;
    }).join('') + '</table>';
  }

  const axisStyle = {gridcolor: 'rgba(240,240,250,.09)', zeroline: false, tickfont: {size: 12}, separatethousands: true};
  const layoutBase = (traces, revision) => ({paper_bgcolor: '#000', plot_bgcolor: '#000', font: {family: 'WTSymbols, D-DIN, Bahnschrift, DIN Alternate, Segoe UI, sans-serif', color: '#b9b9c4', size: 12},
    margin: {l: 64, r: 22, t: Math.max(40, Math.ceil(traces.filter(t => t.showlegend !== false).length / 2) * 22), b: 54}, hovermode: 'closest',
    hoverlabel: {bgcolor: '#0c0c0f', bordercolor: 'rgba(240,240,250,.35)', font: {color: '#f4f4fc', size: 12}},
    legend: {orientation: 'h', x: 0, y: 1.02, yanchor: 'bottom', font: {size: 12}, bgcolor: 'rgba(0,0,0,0)', itemdoubleclick: false},
    uirevision: revision, dragmode: 'pan', modebar: {bgcolor: 'rgba(0,0,0,0)', color: '#8a8a96', activecolor: '#f0f0fa'}});
  // A chart keeps a view the user moved only while it shows the same results; new results are fitted afresh.
  const revision = list => list.map(d => key(d.entry)).join('|');
  // Smooth hover (Leo, 2026-12-10): every line carries a hover point every HOVER_PX screen pixels along it, straight
  // between its calculated points as it is drawn, laid again after every zoom, pan and resize. `chart.knots` keeps
  // each line trace's calculated points; a trace's `knotData(x, y)` gives the hover's extra value at a point.
  const HOVER_PX = 3, HOVER_MOST = 4000;
  function smooth(chart) {
    const full = chart._fullLayout, knots = chart.knots;
    if (!full || !knots || !full.xaxis || !full._size) return;
    const size = full._size, xr = full.xaxis.range, yr = full.yaxis.range;
    const px = x => (x - xr[0]) / (xr[1] - xr[0]) * size.w, py = y => (yr[1] - y) / (yr[1] - yr[0]) * size.h;
    const update = {x: [], y: [], customdata: []}, indices = [];
    knots.forEach((line, i) => {
      if (!line) return;
      const xs = [], ys = [];
      for (let k = 0; k < line.x.length; k++) {
        xs.push(line.x[k]); ys.push(line.y[k]);
        if (k + 1 === line.x.length) break;
        // The part of this stretch inside the view (a little beyond it), cut by the view's four sides.
        const ax = px(line.x[k]), ay = py(line.y[k]), dx = px(line.x[k + 1]) - ax, dy = py(line.y[k + 1]) - ay;
        let from = 0, to = 1;
        for (const [d, low, high] of [[dx, -ax - 20, size.w + 20 - ax], [dy, -ay - 20, size.h + 20 - ay]]) {
          if (d === 0) { if (low > 0 || high < 0) from = 2; continue; }
          const t0 = low / d, t1 = high / d;
          from = Math.max(from, Math.min(t0, t1)); to = Math.min(to, Math.max(t0, t1));
        }
        if (from >= to) continue;
        const steps = Math.min(HOVER_MOST, Math.ceil(Math.hypot(dx, dy) * (to - from) / HOVER_PX));
        for (let n = 1; n < steps; n++) {
          const t = from + (to - from) * n / steps;
          xs.push(line.x[k] + (line.x[k + 1] - line.x[k]) * t); ys.push(line.y[k] + (line.y[k + 1] - line.y[k]) * t);
        }
      }
      update.x.push(xs); update.y.push(ys); update.customdata.push(line.data ? xs.map((x, n) => line.data(x, ys[n])) : null); indices.push(i);
    });
    if (indices.length) Plotly.restyle(chart, update, indices);
  }
  // Both follow the view: the hover points, and on the flap chart the setting names.
  function follow(chart) {
    if (chart.following || !chart._fullLayout) return;
    chart.following = true;
    try { smooth(chart); if (chart.id === 'plane-flaps-chart') placeFlapNames(chart); }
    finally { chart.following = false; }
  }
  function draw(id, list, traces, layout, name) {
    const chart = el(id);
    chart.knots = traces.map(t => t.mode === 'lines' ? {x: [...t.x], y: [...t.y], data: t.knotData || null} : null);
    for (const t of traces) delete t.knotData;
    Plotly.react(chart, traces, layout, {responsive: true, displaylogo: false, scrollZoom: false, modeBarButtonsToRemove: ['select2d', 'lasso2d'],
      toImageButtonOptions: {format: 'png', scale: 2, filename: `WT-${name}-` + list.map(d => d.entry.aircraft_id).join('-vs-')},
      modeBarButtonsToAdd: [{name: 'Download data (JSON)', icon: DATA_ICONS.json, click: download}]}).then(() => {
      if (!chart.followsView) { chart.followsView = true; chart.on('plotly_relayout', () => follow(chart)); }
      follow(chart);
    });
  }
  // Flap speeds: extension against indicated airspeed, only the limits that apply (Leo, 2026-11-19). Holding an
  // extension: the critical speed solid, the automatic retraction dashed, each where it is the lower one; extending:
  // the speed where the flaps stop travelling out, dotted.
  // The IAS limits are the game's forward IAS; a Mach limit is placed at its level-flight IAS at the page's altitude.
  const LIMITS = {critical: ['Critical speed', 'solid', 1], retraction: ['Auto retraction', 'dash', 0], retraction_mach: ['Auto retraction by Mach', 'dashdot', 0],
    extension: ['Extension limit', 'dot', 1]};
  // The speed where an aircraft's holding limit (critical speed or automatic retraction) passes an extension, or null.
  function limitSpeed(flaps, percent) {
    for (const segment of flaps.limits) {
      if (segment.kind === 'extension') continue;
      for (let i = 0; i + 1 < segment.points.length; i++) {
        const [x0, y0] = segment.points[i], [x1, y1] = segment.points[i + 1];
        if ((percent - y0) * (percent - y1) <= 0 && y0 !== y1) return x0 + (x1 - x0) * (percent - y0) / (y1 - y0);
      }
    }
    return null;
  }
  const FLAP_MODES = {combat: 'Combat', takeoff: 'Takeoff', landing: 'Landing'};
  // The setting names beside their marks (Leo, 2026-12-10: the text must not interfere with the curves): each name
  // takes the first place around its mark that crosses no drawn curve and covers no other name or mark, nearest
  // places first; worked out in screen pixels for the view as it is, so again after every zoom, pan and resize.
  const NAME_SPOTS = [[12, 0, 'left'], [-12, 0, 'right'], [0, 15, 'center'], [0, -15, 'center'], [11, 13, 'left'], [-11, 13, 'right'], [11, -13, 'left'], [-11, -13, 'right'],
    [24, 0, 'left'], [-24, 0, 'right'], [0, 28, 'center'], [0, -28, 'center'], [20, 24, 'left'], [-20, 24, 'right'], [20, -24, 'left'], [-20, -24, 'right'],
    [40, 0, 'left'], [-40, 0, 'right'], [34, 30, 'left'], [-34, 30, 'right'], [34, -30, 'left'], [-34, -30, 'right'], [0, 44, 'center'], [0, -44, 'center']];
  function placeFlapNames(chart) {
    const full = chart._fullLayout, marks = chart.marks || [], knots = chart.knots || [];
    if (!full || !full._size) return;
    const size = full._size, xr = full.xaxis.range, yr = full.yaxis.range;
    const px = x => (x - xr[0]) / (xr[1] - xr[0]) * size.w, py = y => (yr[1] - y) / (yr[1] - yr[0]) * size.h;
    const lines = knots.filter(Boolean).map(line => line.x.map((x, i) => [px(x), py(line.y[i])]));
    // Whether the stretch a-b passes through the box (grown by 2 px).
    const crosses = (a, b, r) => {
      let from = 0, to = 1;
      for (const [start, d, low, high] of [[a[0], b[0] - a[0], r.left - 2, r.left + r.w + 2], [a[1], b[1] - a[1], r.top - 2, r.top + r.h + 2]]) {
        if (d === 0) { if (start < low || start > high) return false; continue; }
        const t0 = (low - start) / d, t1 = (high - start) / d;
        from = Math.max(from, Math.min(t0, t1)); to = Math.min(to, Math.max(t0, t1));
      }
      return from <= to;
    };
    const overlap = (r, o) => r.left < o.left + o.w && o.left < r.left + r.w && r.top < o.top + o.h && o.top < r.top + r.h;
    const taken = marks.map(mark => ({left: px(mark.x) - 7, top: py(mark.y) - 7, w: 14, h: 14, mark}));
    const annotations = marks.map(mark => {
      const w = 5.9 * mark.text.length + 4, h = 14, x = px(mark.x), y = py(mark.y);
      const box = ([dx, dy, anchor]) => ({left: x + dx - (anchor === 'right' ? w : anchor === 'center' ? w / 2 : 0), top: y - dy - h / 2, w, h});
      // A mark lying on this name's own mark (99% and 100% on the F-16A) is not in its way.
      const cost = spot => {
        const r = box(spot);
        return (r.left < 0 || r.left + w > size.w || r.top < 0 || r.top + h > size.h ? 1000 : 0) +
          100 * taken.filter(o => !(o.mark && Math.hypot(o.left + 7 - x, o.top + 7 - y) < 10) && overlap(r, o)).length +
          10 * lines.reduce((n, line) => n + line.slice(1).filter((point, i) => crosses(line[i], point, r)).length, 0);
      };
      const costs = NAME_SPOTS.map(cost), spot = NAME_SPOTS[costs.indexOf(Math.min(...costs))];
      taken.push(box(spot));
      return {x: mark.x, y: mark.y, text: mark.text, showarrow: false, xshift: spot[0], yshift: spot[1], xanchor: spot[2], font: {color: mark.color, size: 11}};
    });
    if (JSON.stringify(annotations) !== JSON.stringify((chart.layout.annotations || []).map(({x, y, text, showarrow, xshift, yshift, xanchor, font}) => ({x, y, text, showarrow, xshift, yshift, xanchor, font}))))
      Plotly.relayout(chart, {annotations});
  }
  function renderFlaps(list) {
    const traces = [], marks = [];
    for (const d of list) {
      const name = entryName(d);
      for (const segment of d.result.flaps.limits) {
        const [label, dash] = LIMITS[segment.kind], points = segment.points, group = `${d.entry.id}-${segment.kind}`;
        traces.push({type: 'scatter', mode: 'lines', x: points.map(p => p[0]), y: points.map(p => p[1]), name: `${name} · ${label.toLowerCase()}`,
          legendgroup: group, showlegend: !traces.some(t => t.legendgroup === group), line: {color: d.color, width: 2.4, dash}, hoverlabel: {bordercolor: d.color},
          ...(segment.kind === 'retraction_mach' && {customdata: points.map(p => p[0] / d.result.flaps.ias_per_mach), knotData: x => x / d.result.flaps.ias_per_mach}),
          hovertemplate: `%{y:.0f}% · ${segment.kind === 'retraction_mach' ? 'Mach %{customdata:.2f} · ' : ''}%{x:,.0f} km/h IAS<extra>${escapeText(name)} · ${label.toLowerCase()}</extra>`});
      }
      // The flap settings this aircraft has (Leo, 2026-12-10), each marked where its extension meets the limit.
      for (const [mode, text] of Object.entries(FLAP_MODES)) {
        const percent = d.result.flaps.detents[mode], x = percent == null ? null : limitSpeed(d.result.flaps, percent);
        if (x != null) marks.push({x, y: percent, text, color: d.color, name});
      }
    }
    for (const color of new Set(marks.map(m => m.color))) {
      const own = marks.filter(m => m.color === color);
      traces.push({type: 'scatter', mode: 'markers', x: own.map(m => m.x), y: own.map(m => m.y), showlegend: false, cliponaxis: false,
        marker: {color: '#000', size: 9, symbol: 'diamond', line: {color, width: 2}}, hoverlabel: {bordercolor: color},
        customdata: own.map(m => m.text), hovertemplate: `%{customdata} %{y:.0f}% · %{x:,.0f} km/h IAS<extra>${escapeText(own[0].name)}</extra>`});
    }
    const layout = layoutBase(traces, 'flaps:' + revision(list));
    // Fitted to the curves (Leo, 2026-12-10: auto scaled by default), not from 0 km/h.
    const speeds = traces.flatMap(t => t.x), low = Math.min(...speeds), high = Math.max(...speeds), pad = Math.max(10, .04 * (high - low));
    const from = speeds.length ? Math.max(0, low - pad) : 0, to = speeds.length ? high + pad : 1;
    layout.xaxis = {...axisStyle, title: {text: 'Forward IAS (km/h)', standoff: 8, font: {size: 13}}, range: [from, to]};
    layout.yaxis = {...axisStyle, title: {text: 'Flap extension (%)', standoff: 8, font: {size: 13}}, range: [0, 110], tickvals: [0, 20, 40, 60, 80, 100]};
    layout.annotations = [];
    el('plane-flaps-chart').marks = marks.sort((p, q) => q.y - p.y || p.x - q.x);
    draw('plane-flaps-chart', list, traces, layout, 'flap-speeds');
  }
  // Radiators (Leo, 2026-12-10; the engine settings calculator's curves): against opening, each pilot-controlled
  // radiator's factor k on the engine's cooling coefficient and the drag coefficient it adds. The engine's radiator
  // (water or cylinder head) solid, the oil radiator dashed, in the aircraft's colour.
  // Supercharger gear switch (Leo, 2026-12-10): the altitude where each gear takes over against indicated airspeed, at
  // the popup's throttle and propeller pitch; the faster the flight, the more ram air and the higher the switch. The
  // points are solved (one every 200 m of altitude); the lines between are straight and the hover reads along them.
  const GEAR_DASH = ['solid', 'dash', 'dot', 'dashdot'];
  function renderGears(list) {
    const traces = [];
    for (const d of list) for (const c of d.result.gears) {
      const label = `${entryName(d)} · gear ${c.gear}`;
      traces.push({type: 'scatter', mode: 'lines', x: c.ias_kmh, y: c.altitude_m, name: label, line: {color: d.color, width: 2.4, dash: GEAR_DASH[(c.gear - 2) % GEAR_DASH.length]},
        hoverlabel: {bordercolor: d.color}, hovertemplate: `%{y:,.0f} m · %{x:,.0f} km/h IAS<extra>${escapeText(label)}</extra>`});
    }
    const layout = layoutBase(traces, 'gears:' + revision(list));
    layout.xaxis = {...axisStyle, title: {text: 'IAS (km/h)', standoff: 8, font: {size: 13}}, autorange: true};
    layout.yaxis = {...axisStyle, title: {text: 'Switch altitude (m)', standoff: 8, font: {size: 13}}, autorange: true};
    draw('plane-gears-chart', list, traces, layout, 'gear-switch');
  }
  function renderRadiators(list) {
    for (const [id, pick, title, digits, name] of [['plane-factor-chart', c => c.factor, 'Cooling factor k', 3, 'radiator-factor'], ['plane-drag-chart', c => c.drag, 'Drag coefficient', 5, 'radiator-drag']]) {
      const traces = [];
      for (const d of list) for (const c of d.result.radiators.curves) {
        const y = pick(c); if (!y) continue;
        const label = `${entryName(d)} · ${c.label.toLowerCase()}`;
        traces.push({type: 'scatter', mode: 'lines', x: d.result.radiators.opening_percent, y, name: label, line: {color: d.color, width: 2.4, dash: c.channel === 'oil' ? 'dash' : 'solid'},
          hoverlabel: {bordercolor: d.color}, hovertemplate: `%{y:.${digits}f} · %{x:.0f}% open<extra>${escapeText(label)}</extra>`});
      }
      const layout = layoutBase(traces, name + ':' + revision(list));
      layout.xaxis = {...axisStyle, title: {text: 'Radiator open (%)', standoff: 8, font: {size: 13}}, range: [0, 100], dtick: 25};
      layout.yaxis = {...axisStyle, title: {text: title, standoff: 8, font: {size: 13}}, autorange: true};
      draw(id, list, traces, layout, name);
    }
  }
  function download() {
    const list = displayed(); if (!list.length) return;
    const link = document.createElement('a');
    link.href = URL.createObjectURL(new Blob([JSON.stringify(list.map(d => ({entry: d.index + 1, ...d.result})), null, 1)], {type: 'application/json'}));
    link.download = `WT-plane-${list.map(d => d.result.aircraft_id).join('-vs-')}.json`;
    link.click(); setTimeout(() => URL.revokeObjectURL(link.href), 1000);
  }

  // The catalog arrives with the EM page's start; the list fills once it is there.
  function whenReady() { if (catalog()) populate(); else setTimeout(whenReady, 300); }
  document.addEventListener('game-versions-ready', () => { if (catalog()) populate(); });
  document.addEventListener('tool-tab-leave', event => {
    if (event.detail === 'plane' && catalog())
      sidebarRows.aircraft = entries.map(({id, aircraft_id, version}) => ({id, aircraft_id, ...(version ? {version} : {})}));
  });
  const resize = () => { for (const id of ['plane-flaps-chart', 'plane-gears-chart', 'plane-factor-chart', 'plane-drag-chart']) { const chart = el(id); if (chart.data && chart.clientWidth) Promise.resolve(Plotly.Plots.resize(chart)).then(() => follow(chart)); } };
  document.addEventListener('tool-tab-change', event => {
    if (event.detail !== 'plane') return;
    if (sidebarRows.aircraft && catalog()) {
      const previous = new Map(entries.map(e => [e.id, e]));
      entries = sidebarRows.aircraft.map(row => {
        const old = previous.get(row.id);
        if (old && old.version === row.version) return old;
        // A row new to this page takes the settings it has on the EM page (app.js state.conditions), else the defaults.
        return {id: row.id, aircraft_id: row.aircraft_id, ...(row.version ? {version: row.version} : {}),
          c: settingsFor(row.aircraft_id, old?.c || state.conditions?.[row.id], row.version)};
      });
      if (!entries.some(e => e.id === editing)) editing = null;
      renderEntries(); filter(); updateForm(); render();
    }
    requestAnimationFrame(resize);
  });
  new ResizeObserver(() => { if (!root.hidden) resize(); }).observe(el('plane-body'));
  updateForm(); whenReady();
})();
