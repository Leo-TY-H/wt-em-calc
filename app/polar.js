// Drag polar (Leo, 2026-12-10): the whole aircraft's trimmed, power-off drag polar (CL up against CD across, or either
// coefficient against the angle of attack; Leo: "for polar use cl vs cd only because that's the convention"), at chosen Mach
// numbers, for up to eight aircraft at their settings (POST /api/polar, scripts/drag_polar.py). Laid out like the
// engine page; uses app.js's catalog (state.meta), api(), name helpers, settings rules and loadout editor.
// Each entry carries the EM page's own settings object (app.js aircraftConditions); the popup holds the fields that
// change the aircraft's shape or balance (thrust is off, so throttle and propeller settings are left out; no control
// mode either). A row that
// comes over from the EM page brings its settings; changes made here stay on this page.
(() => {
  'use strict';
  const el = id => document.getElementById(id);
  const root = el('polar-workspace');
  if (!root) return;
  const MAX = 8, MACH = {low: .05, high: 3.5, max: 8, start: [.3, .6, .9]}, ALPHA = {low: -89, high: 89, start: [-10, 30]};
  // The coefficients' symbols, subscripted (Leo, 2026-12-10), in the page's HTML and in Plotly's text alike.
  const CL = 'C<sub>L</sub>', CD = 'C<sub>D</sub>', CM = 'C<sub>m</sub>';
  const EMPTY = '<div class="empty"><span class="empty-glyph">⌁</span><h2>Add an aircraft and press Calculate</h2></div>';
  const ENDS = {'positive stall': 'Positive stall', 'negative stall': 'Negative stall', 'elevator limit': 'Trim authority limit', VNE: 'VNE', 'flaps break': 'Flaps break',
    'flaps retract': 'Flaps retract', 'trim jump': 'Trim jumps'};
  const PART_NAMES = {wing: 'Wing', fuselage: 'Fuselage', horizontal_tail: 'Horizontal tail', vertical_tail: 'Vertical tail', gear: 'Landing gear',
    radiators: 'Radiators', stores: 'Stores', controls: 'Ailerons'};

  root.innerHTML = `<aside class="sidebar"><form id="polar-form" novalidate>
    <fieldset id="polar-picker"><legend class="visually-hidden">Add aircraft</legend>
      <input id="polar-search" type="search" placeholder="Search aircraft…" autocomplete="off" aria-label="Search aircraft" aria-controls="polar-list">
      <div id="polar-list" class="aircraft-list" aria-label="Available aircraft"></div>
      <p id="polar-search-empty" class="hint" hidden>No aircraft match your search.</p>
    </fieldset>
    <div id="polar-selected" aria-label="Added aircraft"></div>
    <span class="eyebrow">SHARED PLOT SETTINGS</span>
    <div class="field contour-settings"><span>Mach</span><div id="polar-mach-levels" class="contour-levels"></div><div class="contour-add"><input id="polar-mach-input" type="number" min="${MACH.low}" max="${MACH.high}" step="any" aria-label="New Mach number" placeholder="New Mach"><button id="polar-mach-add" type="button">Add</button></div><span id="polar-mach-status" class="hint" role="status"></span></div>
    <div class="field">Angle of attack<div class="mode-switch" role="radiogroup" aria-label="Angle of attack range"><label><input type="radio" name="polar-range" value="stall" checked><span>Pre-stall</span></label><label><input type="radio" name="polar-range" value="manual"><span>Custom range</span></label></div></div>
    <div class="field" id="polar-alpha-field" hidden><div class="field-label">Angle of attack range <span>°</span></div><div class="two-inputs"><input id="polar-alpha-min" aria-label="Lowest angle of attack" type="number" min="${ALPHA.low}" max="${ALPHA.high}" step="any" value="${ALPHA.start[0]}" required><span>→</span><input id="polar-alpha-max" aria-label="Highest angle of attack" type="number" min="${ALPHA.low}" max="${ALPHA.high}" step="any" value="${ALPHA.start[1]}" required></div></div>
    <div class="field">Controls<div class="mode-switch" role="radiogroup" aria-label="Controls"><label><input type="radio" name="polar-controls" value="trimmed" checked><span>Trimmed</span></label><label><input type="radio" name="polar-controls" value="neutral"><span>Neutral</span></label></div></div>
    <div class="field">Axes<div class="mode-switch control-mode-switch" role="radiogroup" aria-label="Axes"><label><input type="radio" name="polar-axes" value="polar" checked><span>Polar</span></label><label><input type="radio" name="polar-axes" value="cl"><span>C<sub>L</sub> vs AoA</span></label><label><input type="radio" name="polar-axes" value="cd"><span>C<sub>D</sub> vs AoA</span></label></div></div>
    <div class="sidebar-actions"><p id="polar-ready" class="hint" hidden></p>
      <div class="action-row"><button id="polar-run" class="primary-button" type="submit" disabled>Calculate</button><button id="polar-reset" class="secondary-button reset-button" type="button">Reset</button></div></div>
  </form></aside>
  <main>
    <div id="polar-error" class="error" role="alert" hidden></div>
    <section class="chart-card"><div id="polar-chart" aria-label="Drag polar">${EMPTY}</div></section>
    <section id="polar-version-changes" class="version-changes" hidden></section>
    <section id="polar-inspector" class="inspector" hidden><div class="inspector-heading"><h2 id="polar-point-title"></h2></div><div id="polar-point"></div></section>
  </main>
  <dialog id="polar-dialog" class="entry-dialog" aria-labelledby="polar-dialog-title"><header class="entry-dialog-header"><div><span class="eyebrow">AIRCRAFT SETTINGS</span><h2 id="polar-dialog-title"></h2></div><button type="button" id="polar-dialog-close" class="text-button" aria-label="Close settings">✕</button></header>
    <div class="entry-dialog-body"><div id="polar-version" class="version-picker" hidden></div>
      <div id="polar-sweep-field" hidden><label class="field">Wing sweep <output id="polar-sweep-label">0%</output><input id="polar-sweep" type="range" min="0" max="100" step="1" value="0"></label></div>
      <label class="field">Altitude <div class="input-unit"><input id="polar-altitude" type="number" min="0" max="30000" step="1" value="0" required aria-label="Altitude"><span>m</span></div></label>
      <label class="field">Fuel load <output id="polar-fuel-label">30%</output><input id="polar-fuel" type="range" min="1" max="100" step="1" value="30"></label>
      <label id="polar-booster-fuel-field" class="field" hidden>Booster propellant <output id="polar-booster-fuel-label">100%</output><input id="polar-booster-fuel" type="range" min="0" max="100" step="1" value="100"></label>
      <div id="polar-manual-field"><label class="check-row"><input id="polar-manual" type="checkbox"> Manual engine controls</label>
        <div id="polar-manual-settings">
          <div id="polar-oil-radiator-field"><label class="field">Oil radiator <output id="polar-oil-radiator-label">0%</output><input id="polar-oil-radiator" type="range" min="0" max="100" step="1" value="0"></label></div>
          <div id="polar-radiator-field"><label class="field"><span id="polar-radiator-name">Radiator</span> <output id="polar-radiator-label">0%</output><input id="polar-radiator" type="range" min="0" max="100" step="1" value="0"></label></div>
        </div></div>
      <div id="polar-flaps-field" class="field"><label for="polar-flaps">Flaps</label> <output id="polar-flaps-label">0%</output><input id="polar-flaps" type="range" min="0" max="100" step="1" value="0">
        <div id="polar-flap-modes" class="flap-modes" role="group" aria-label="Flap positions"><button type="button" data-flap-mode="combat" aria-pressed="false">Combat</button><button type="button" data-flap-mode="takeoff" aria-pressed="false">Takeoff</button><button type="button" data-flap-mode="landing" aria-pressed="false">Landing</button></div></div>
      <div class="field loadout-field"><div class="loadout-field-heading"><span>Loadout</span><button type="button" id="polar-loadout-edit" class="text-button">Change…</button></div>
        <div id="polar-loadout-summary" class="loadout-summary"></div><small id="polar-loadout-detail"></small></div>
      <div class="divider"></div>
      <label id="polar-vehicle-field" class="field" hidden>Armament variant<select id="polar-vehicle"></select></label>
      <label class="field">Additional mass at CG<div class="input-unit"><input id="polar-mass" type="number" min="0" max="5000" step="any" value="0" aria-label="Additional mass at CG"><span>kg</span></div></label>
      <div class="divider"></div>
      <div class="apply-settings"><button id="polar-apply-all" type="button">Apply these settings to all added aircraft</button><span id="polar-apply-status" class="hint" role="status" aria-live="polite"></span></div></div></dialog>`;

  let entries = [], nextEntry = 1, results = new Map(), running = false, shown = null, editing = null, machs = [...MACH.start], notes = [], measure = null, drawn = [], refreshing = false, drawnFor = '';
  const catalog = () => (typeof state !== 'undefined' && state.meta) ? state.meta.aircraft : null;
  const showError = text => { el('polar-error').textContent = text; el('polar-error').hidden = !text; };
  const aircraftOf = entry => metaOf(entry.version)?.aircraft?.[entry.aircraft_id] ?? catalog()?.[entry.aircraft_id];
  const versionSuffix = e => window.GameVersions?.enabled() && (e.version || shown?.entries.some(x => x.version)) ? ` · ${e.version || GameVersions.default}` : '';
  const checked = name => root.querySelector(`input[name=${name}]:checked`).value;
  // The Mach number as it was typed, so two close ones stay apart in labels and details.
  const machText = m => 'M ' + (Number.isInteger(m) ? m.toFixed(1) : String(m));
  // The request carries the entry's settings as the EM page sends an entry's (normalized for the aircraft and build).
  // No control mode on this page (Leo, 2026-12-12): the polar is the airframe's, with no Instructor limit, so every
  // row is calculated in the default mode whatever it carries from the EM page (the mode only sets how stores shift
  // the centre of gravity).
  const settingsOf = entry => ({...requestConditions(aircraftConditions(entry.aircraft_id, entry.c, entry.version)),
    instructor: true, torque_gyro: false, ...('autotrim' in state.meta.defaults ? {autotrim: true} : {})});
  // One cached curve per entry settings, Mach number, angle range and controls (trimmed or neutral).
  const key = (entry, mach, range, controls = 'trimmed') => JSON.stringify({aircraft: entry.aircraft_id, settings: settingsOf(entry), version: entry.version, mach, range, controls});

  // ---- Aircraft list and cards (as the engine page) ----------------------------------------
  function populate() {
    const aircraft = catalog();
    const symbol = a => Number(cleanName(a.name) !== sortName(a.name));
    const rows = Object.entries({...state.extraAircraft, ...aircraft}).filter(([, a]) => !a.bomb_plane).sort(([, a], [, b]) => Number(b.supported) - Number(a.supported) ||
      sortName(a.name).localeCompare(sortName(b.name), undefined, {numeric: true}) || symbol(a) - symbol(b) || a.name.localeCompare(b.name));
    el('polar-list').innerHTML = rows.map(([id, a]) => `<div class="aircraft-option" data-search="${escapeText(id + ' ' + a.name)}" data-supported="${!!a.supported}" title="${escapeText(a.supported ? '' : a.reason || '')}"><span><strong>${escapeText(cleanName(a.name))}</strong><small><code>${escapeText(nameCode(a.name) || id)}</code>${a.only_in ? escapeText(' · Only in ' + a.only_in) : ''}</small></span><button type="button" data-add="${escapeText(id)}"${a.only_in ? ` data-version="${escapeText(a.only_in)}"` : ''} aria-label="Add ${escapeText(a.name)}"${a.supported ? '' : ' disabled'}>Add</button></div>`).join('');
    filter(); renderEntries(); updateForm();
  }
  function filter() {
    const normalize = text => text.toLowerCase().normalize('NFKD').replace(/[^a-z0-9]/g, '');
    const query = normalize(el('polar-search').value); let visible = 0;
    for (const row of el('polar-list').children) {
      row.hidden = !normalize(row.dataset.search).includes(query); if (!row.hidden) visible++;
      row.querySelector('button').disabled = row.dataset.supported !== 'true' || entries.length >= MAX || running;
    }
    el('polar-list').hidden = !query || !visible;
    el('polar-search-empty').hidden = !query || visible > 0;
  }
  function renderEntries() {
    el('polar-selected').innerHTML = entries.map((e, i) => {
      const a = aircraftOf(e), name = a?.name || e.aircraft_id, off = running ? ' disabled' : '';
      return `<article class="aircraft-entry ${e.id === editing ? 'active' : ''}" data-entry="${e.id}" style="--entry-color:${entryColors[i]}">
        <div class="entry-heading"><span class="entry-number">${i + 1}</span><strong>${escapeText(cleanName(name))}</strong>${window.GameVersions?.enabled() ? `<code class="entry-version" title="${escapeText(GameVersions.rulesNote(e.version))}">${escapeText(GameVersions.rowLabel(e.version, aircraftOf(e)))}</code>` : ''}</div>
        <div class="entry-actions"><button type="button" class="entry-edit entry-icon" data-action="configure" aria-haspopup="dialog" aria-label="Edit settings of entry ${i + 1}" title="Edit settings"${off}>${EDIT_ICON}</button>
        <button type="button" class="entry-icon" data-action="duplicate" aria-label="Duplicate entry ${i + 1}" title="Duplicate"${entries.length >= MAX || running ? ' disabled' : ''}>${COPY_ICON}</button>
        <button type="button" class="entry-icon" data-action="remove" aria-label="Remove entry ${i + 1}" title="Remove"${off}>${REMOVE_ICON}</button></div></article>`;
    }).join('');
  }
  // c: the EM page's settings object for this aircraft and build (app.js aircraftConditions: ammunition only where the
  // aircraft has it, flaps 0 without flaps, loadouts per aircraft, ...).
  const settingsFor = (aircraft_id, from, version) => structuredClone(aircraftConditions(aircraft_id, from || state.meta.defaults, version));
  const addEntry = (aircraft_id, from = null, version = from?.version) => {
    if (entries.length >= MAX) return;
    // These rows also travel to the other calculators, whose API requires entry_ identifiers.
    let id; do { id = `entry_polar_${nextEntry++}`; } while (entries.some(entry => entry.id === id));
    entries.push({id, aircraft_id, ...(version ? {version} : {}), c: settingsFor(aircraft_id, from?.c, version)});
    renderEntries(); filter(); updateForm();
  };
  el('polar-list').addEventListener('click', event => {
    const button = event.target.closest('[data-add]'); if (button && !button.disabled) addEntry(button.dataset.add, null, button.dataset.version);
  });
  el('polar-selected').addEventListener('click', event => {
    const button = event.target.closest('[data-action]'); if (!button || button.disabled || running) return;
    const index = entries.findIndex(e => e.id === button.closest('[data-entry]').dataset.entry), entry = entries[index];
    if (button.dataset.action === 'duplicate') return addEntry(entry.aircraft_id, entry);
    if (button.dataset.action === 'remove') { entries.splice(index, 1); renderEntries(); filter(); updateForm(); render(); return; }
    editing = entry.id; showSettings(); renderEntries();
    window.GameVersions?.picker(el('polar-version'), {file: aircraftOf(entry)?.fm_id || entry.aircraft_id, kind: 'fm', current: entry.version, onPick: version => setVersion(entry, version)});
    el('polar-dialog-title').textContent = `${index + 1} · ${cleanName(aircraftOf(entry)?.name || entry.aircraft_id)}`;
    el('polar-dialog').style.setProperty('--entry-color', entryColors[index]);
    el('polar-dialog').showModal();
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
  // The EM page's popup and rules (app.js showCondition, syncLabels, saveCondition) for the fields kept here.
  const RANGES = {fuel: 'fuel_percent', 'booster-fuel': 'booster_fuel_percent', sweep: 'sweep_percent', flaps: 'flaps_percent',
    'oil-radiator': 'oil_radiator_percent', radiator: 'radiator_percent'};
  const editingEntry = () => entries.find(e => e.id === editing);
  function showSettings() {
    const entry = editingEntry(), a = aircraftOf(entry), c = entry.c, variants = a?.ammunition?.variants;
    for (const [id, k] of Object.entries(RANGES)) el('polar-' + id).value = c[k] ?? (k === 'booster_fuel_percent' ? 100 : 0);
    el('polar-altitude').value = c.altitude_m; el('polar-mass').value = c.extra_mass_kg;
    el('polar-manual').checked = !!c.manual_engine_controls;
    el('polar-vehicle-field').hidden = !variants || Object.keys(variants).length < 2;
    el('polar-vehicle').innerHTML = variants ? Object.keys(variants).map(v => `<option value="${escapeText(v)}">${escapeText(a.vehicle_names?.find(n => n.vehicle_id === v)?.display_name || v)}</option>`).join('') : '';
    if (variants) el('polar-vehicle').value = c.ammunition_vehicle;
    el('polar-apply-all').disabled = entries.length < 2; el('polar-apply-status').textContent = '';
    showLoadoutSummary(entry);
    syncSettings();
  }
  function syncSettings() {
    const entry = editingEntry(), a = aircraftOf(entry), caps = a?.manual_controls || {};
    for (const id of ['fuel', 'booster-fuel', 'sweep', 'flaps', 'oil-radiator', 'radiator']) el(`polar-${id}-label`).textContent = el('polar-' + id).value + '%';
    el('polar-sweep-field').hidden = !a?.has_sweep;
    el('polar-flaps-field').hidden = !a?.has_flaps;
    for (const button of el('polar-flap-modes').children) {
      const percent = a?.flaps?.modes[button.dataset.flapMode];
      button.disabled = percent == null; button.setAttribute('aria-pressed', String(!button.disabled && +el('polar-flaps').value === Math.round(percent)));
    }
    const fitted = !!entry && boostersFitted(entry.aircraft_id, a, entry.c, entry.version);
    el('polar-booster-fuel-field').hidden = !fitted || !('booster_fuel_percent' in state.meta.defaults);
    // Thrust is off: of the manual engine controls only the radiators (drag) matter here.
    el('polar-manual-field').hidden = !caps.oil_radiator && !caps.radiator;
    el('polar-manual-settings').hidden = !el('polar-manual').checked;
    el('polar-oil-radiator-field').hidden = !caps.oil_radiator; el('polar-radiator-field').hidden = !caps.radiator;
    el('polar-radiator-name').textContent = caps.common_radiator ? 'Radiator (oil + engine)' : 'Radiator';
  }
  function saveSettings() {
    const entry = editingEntry(); if (!entry) return;
    const c = entry.c, number = (id, old) => { const v = Number(el(id).value); return el(id).checkValidity() && Number.isFinite(v) ? v : old; };
    for (const [id, k] of Object.entries(RANGES)) if (k !== 'booster_fuel_percent' || c[k] !== undefined) c[k] = Number(el('polar-' + id).value);
    Object.assign(c, {altitude_m: number('polar-altitude', c.altitude_m), extra_mass_kg: number('polar-mass', c.extra_mass_kg),
      manual_engine_controls: el('polar-manual').checked});
    if (!aircraftOf(entry)?.has_flaps) c.flaps_percent = 0;
    syncSettings();
    el('polar-apply-status').textContent = ''; updateForm();
  }
  el('polar-dialog').addEventListener('input', event => { if (event.target.id !== 'polar-vehicle') saveSettings(); });
  el('polar-flap-modes').addEventListener('click', event => {
    const button = event.target.closest('[data-flap-mode]'), entry = editingEntry();
    if (!button || button.disabled || !entry) return;
    el('polar-flaps').value = Math.round(aircraftOf(entry).flaps.modes[button.dataset.flapMode]); saveSettings();
  });
  el('polar-vehicle').addEventListener('change', () => {
    // Each armament variant has its own pylons and presets (as the EM page).
    const entry = editingEntry(); if (!entry) return;
    entry.c = settingsFor(entry.aircraft_id, {...entry.c, ammunition_vehicle: el('polar-vehicle').value, loadout: '', stores_released: false}, entry.version);
    showLoadoutSummary(entry); syncSettings(); updateForm();
  });
  async function showLoadoutSummary(entry) {
    const a = aircraftOf(entry), c = entry.c;
    const available = !!a.loadouts?.supported, ammunition = !!ammunitionFor(a, c.ammunition_vehicle)?.supported;
    el('polar-loadout-edit').disabled = !available && !ammunition;
    el('polar-loadout-summary').textContent = loadoutText(c, cachedLoadouts(entry.aircraft_id, c.ammunition_vehicle, entry.version));
    el('polar-loadout-detail').textContent = c.loadout ? '' : c.default_ammunition ? ammunitionText(a, c.ammunition_vehicle) :
      available || ammunition ? 'Nothing aboard' : (a.loadouts?.reason || 'Loadouts are unavailable for this aircraft.');
    if (!available || !c.loadout) return;
    try {
      const info = await fetchLoadouts(entry.aircraft_id, c.ammunition_vehicle, entry.version);
      if (editing !== entry.id) return;
      el('polar-loadout-summary').textContent = loadoutText(c, info);
      el('polar-loadout-detail').textContent = loadoutFigures(loadoutTotals(c.loadout, info)) + (c.stores_released ? ' · stores released, racks stay' : '');
    } catch (cause) { el('polar-loadout-detail').textContent = 'Could not load loadouts: ' + cause.message; }
  }
  el('polar-loadout-edit').addEventListener('click', () => {
    const entry = editingEntry(); if (!entry) return;
    openLoadoutEditor({id: entry.id, aircraft_id: entry.aircraft_id, version: entry.version, c: entry.c, applied() { if (editing === entry.id) { showLoadoutSummary(entry); saveSettings(); } }});
  });
  el('polar-apply-all').addEventListener('click', () => {
    // As the EM page: every setting to every entry; a loadout and armament variant only to the same aircraft.
    const source = editingEntry(); if (!source || entries.length < 2) return;
    saveSettings();
    for (const entry of entries) {
      if (entry === source) continue;
      const same = entry.aircraft_id === source.aircraft_id;
      entry.c = settingsFor(entry.aircraft_id, same ? source.c : {...source.c, loadout: '', stores_released: false, ammunition_vehicle: ''}, entry.version);
    }
    el('polar-apply-status').textContent = `Applied to all ${entries.length} aircraft.`; updateForm();
  });
  el('polar-dialog-close').addEventListener('click', () => el('polar-dialog').close());
  el('polar-dialog').addEventListener('click', event => { if (event.target === el('polar-dialog')) el('polar-dialog').close(); });
  el('polar-dialog').addEventListener('close', () => { editing = null; renderEntries(); });
  el('polar-search').addEventListener('input', filter);
  el('polar-search').addEventListener('keydown', event => { if (event.key === 'Enter') event.preventDefault(); });

  // ---- Plot settings ------------------------------------------------------------------------
  // Mach numbers as the EM page's SEP contours: a list to add to and remove from. With a chart on the page a change
  // recalculates at once (curves already calculated are kept).
  function renderMachs() {
    el('polar-mach-levels').innerHTML = machs.map(m => `<button type="button" data-mach-remove="${m}" aria-label="Remove Mach ${m}">${m} ×</button>`).join('');
  }
  el('polar-mach-levels').addEventListener('click', event => {
    const button = event.target.closest('[data-mach-remove]'); if (!button || running) return;
    if (machs.length < 2) { el('polar-mach-status').textContent = 'Keep at least one Mach number'; return; }
    machs = machs.filter(m => m !== Number(button.dataset.machRemove));
    el('polar-mach-status').textContent = ''; renderMachs(); if (shown) calculate();
  });
  el('polar-mach-add').addEventListener('click', () => {
    const input = el('polar-mach-input'), m = Number(input.value);
    if (running) return;
    if (!input.value.trim() || !Number.isFinite(m) || m < MACH.low || m > MACH.high || machs.includes(m) || machs.length >= MACH.max) {
      el('polar-mach-status').textContent = machs.length >= MACH.max ? `Up to ${MACH.max} Mach numbers` : machs.includes(m) ? 'Already added' : `Mach ${MACH.low} to ${MACH.high}`;
      return;
    }
    machs.push(m); machs.sort((a, b) => a - b); input.value = ''; el('polar-mach-status').textContent = '';
    renderMachs(); if (shown) calculate();
  });
  el('polar-mach-input').addEventListener('keydown', event => { if (event.key === 'Enter') { event.preventDefault(); el('polar-mach-add').click(); } });
  const manual = () => checked('polar-range') === 'manual';
  const alphaRange = () => manual() ? [Number(el('polar-alpha-min').value), Number(el('polar-alpha-max').value)] : null;
  function updateForm() {
    el('polar-alpha-field').hidden = !manual();
    el('polar-alpha-max').setCustomValidity(!manual() || Number(el('polar-alpha-max').value) - Number(el('polar-alpha-min').value) >= 1 ? '' : 'must exceed the lowest by at least 1°');
    const invalid = manual() && ['polar-alpha-min', 'polar-alpha-max'].map(el).find(input => !input.checkValidity());
    el('polar-ready').textContent = invalid && entries.length ? `${invalid.getAttribute('aria-label')}: ${invalid.validationMessage}` : '';
    el('polar-ready').hidden = !el('polar-ready').textContent;
    el('polar-run').disabled = running || !catalog() || !entries.length || !!invalid;
    // A change of an entry's settings takes its curves off the chart (and puts them back if it is undone).
    if (shown && !running && freshness() !== drawnFor) { el('polar-inspector').hidden = true; render(); }
  }
  // With a chart on the page a change of the range recalculates at once, as a change of the Mach list does.
  root.querySelectorAll('input[name=polar-range]').forEach(input => input.addEventListener('change', () => { updateForm(); if (shown) calculate(); }));
  for (const id of ['polar-alpha-min', 'polar-alpha-max']) el(id).addEventListener('change', () => { updateForm(); if (shown) calculate(); });
  // Trimmed (the elevator balances the aircraft in pitch at every angle) or neutral (stick and trim centred, the
  // pitching moment left as it is; Leo, 2026-12-12).
  root.querySelectorAll('input[name=polar-controls]').forEach(input => input.addEventListener('change', () => { if (shown) calculate(); }));
  // The axes are a matter of drawing: the same curves the other way round.
  root.querySelectorAll('input[name=polar-axes]').forEach(input => input.addEventListener('change', () => { el('polar-inspector').hidden = true; render(); }));
  el('polar-form').addEventListener('input', event => { if (event.target.type === 'number' && event.target.id.startsWith('polar-alpha')) updateForm(); });
  el('polar-reset').addEventListener('click', () => {
    if (running) return;
    for (const e of entries) e.c = settingsFor(e.aircraft_id, null, e.version);
    machs = [...MACH.start]; renderMachs(); el('polar-mach-status').textContent = '';
    root.querySelector('input[name=polar-range][value=stall]').checked = true; root.querySelector('input[name=polar-axes][value=polar]').checked = true;
    root.querySelector('input[name=polar-controls][value=trimmed]').checked = true;
    [el('polar-alpha-min').value, el('polar-alpha-max').value] = ALPHA.start;
    // The chart goes too: what it showed was calculated for the settings just put back.
    shown = null; el('polar-version-changes').hidden = true;
    el('polar-search').value = ''; renderEntries(); filter(); updateForm(); render();
  });

  // ---- Calculation: one request per entry for the Mach numbers it still lacks ---------------
  const RUN_LABEL = el('polar-run').innerHTML;
  function busy(on) {
    running = on; const run = el('polar-run');
    run.innerHTML = on ? 'Calculating…' : RUN_LABEL; run.classList.toggle('calculating', on); run.style.setProperty('--progress', '0%');
    el('polar-reset').disabled = on; renderEntries(); filter(); updateForm();
  }
  async function calculate() {
    if (running || !entries.length || el('polar-run').disabled) return;
    const wanted = [...entries], list = [...machs], range = alphaRange(), controls = checked('polar-controls');
    showError(''); busy(true);
    try {
      for (const [i, entry] of wanted.entries()) {
        const missing = list.filter(m => !results.has(key(entry, m, range, controls)));
        if (missing.length) {
          const result = await api('/api/polar', {method: 'POST', headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({aircraft: entry.aircraft_id, settings: settingsOf(entry), mach: missing, alpha_range: range, controls})}, entry.version);
          const {curves, ...info} = result;
          for (const curve of curves) results.set(key(entry, missing.find(m => Math.abs(m - curve.mach) < 1e-9), range, controls), {info, curve});
        }
        el('polar-run').style.setProperty('--progress', `${(i + 1) / wanted.length * 100}%`);
      }
      shown = {machs: list, range, controls, entries: wanted.map(e => structuredClone(e))};
      el('polar-inspector').hidden = true; render();
      window.GameVersions?.changes(el('polar-version-changes'), wanted.map(e => ({id: e.aircraft_id, kind: 'fm', version: e.version, name: cleanName(aircraftOf(e)?.name || e.aircraft_id)})));
    } catch (error) { showError(error.message); }
    finally { busy(false); }
  }
  el('polar-form').addEventListener('submit', event => { event.preventDefault(); calculate(); });

  // ---- Plot -------------------------------------------------------------------------------
  // The calculated entries still on the page, each with its curves and colour.
  // An entry whose settings (or build) have changed since the calculation is left out until Calculate is pressed again:
  // the curves on the chart always belong to the settings on the page.
  const current = e => { const now = entries.find(x => x.id === e.id); return !!now && key(now, 0, null) === key(e, 0, null); };
  const freshness = () => shown ? shown.entries.map(e => current(e) ? '1' : '0').join('') : '';
  function displayed() {
    if (!shown) return [];
    return shown.entries.map(e => {
      const index = current(e) ? entries.findIndex(x => x.id === e.id) : -1;
      const curves = shown.machs.map(m => results.get(key(e, m, shown.range, shown.controls))).filter(Boolean);
      return index < 0 || !curves.length ? null : {entry: e, index, color: entryColors[index], info: curves[0].info, curves: curves.map(c => c.curve)};
    }).filter(Boolean).map((d, _, all) => ({...d, repeated: all.filter(o => o.entry.aircraft_id === d.entry.aircraft_id).length > 1}));
  }
  // The entry's number only where the same aircraft is shown more than once.
  const entryName = d => `${cleanName(d.info.name)}${d.repeated ? ` · ${d.index + 1}` : ''}${versionSuffix(d.entry)}`;
  const column = (d, name) => d.info.columns.indexOf(name);
  function render() {
    const list = displayed(), chart = el('polar-chart');
    drawnFor = freshness();
    if (!list.length) {
      if (chart.classList.contains('js-plotly-plot')) { Plotly.purge(chart); chart.classList.remove('js-plotly-plot'); }
      chart.innerHTML = EMPTY; el('polar-inspector').hidden = true; return;
    }
    // Polar: CL up against CD across (the convention); or either coefficient against the angle of attack.
    const view = checked('polar-axes'), traces = [], missing = [], listed = new Set(), neutral = shown.controls === 'neutral';
    drawn = [];
    for (const d of list) {
      const A = column(d, 'alpha_deg'), L = column(d, 'cl'), D = column(d, 'cd'), E = column(d, 'elevator_deg'), M = column(d, 'cm');
      d.curves.forEach(curve => {
        // Every curve a solid line in the aircraft's colour, its Mach number written at its end (Leo, 2026-12-10); one
        // legend row per aircraft, which shows or hides all of its curves.
        const name = `${entryName(d)} · ${machText(curve.mach)}`;
        if (!curve.segments.length) { const why = curve.unavailable || 'No trimmed state'; missing.push(`${name}: ${why[0].toLowerCase()}${why.slice(1)}`); return; }
        curve.segments.forEach((segment, n) => {
          // The calculated points (knots) of this trace, kept beside it: the hover points are laid along the line
          // between them (hoverPoints) and the labels are placed against them.
          const rows = segment.rows, last = rows.length - 1, xi = view === 'polar' ? D : A, yi = view === 'cd' ? D : L;
          const end = i => ENDS[i === 0 ? segment.start : i === last ? segment.end : ''] || '';
          const knot = (r, i) => [r[A], r[L], r[D], r[L] / r[D], r[E], end(i) ? '<br>' + end(i) : '', r[M]];
          drawn.push({d, curve, rows, cols: {A, L, D, E, C: column(d, 'command')}, xi: [A, L, D].indexOf(xi), yi: [A, L, D].indexOf(yi), knot, at: rows.map((_, i) => [i, 0])});
          traces.push({type: 'scatter', mode: 'lines', x: rows.map(r => r[xi]), y: rows.map(r => r[yi]), name: entryName(d) + (neutral ? ' · neutral controls' : ''), legendgroup: d.entry.id, showlegend: !listed.has(d.entry.id),
            meta: {entry: d.entry.id, mach: curve.mach, segment: n, label: name, text: machText(curve.mach)}, line: {color: d.color, width: 2.4}, hoverlabel: {bordercolor: d.color},
            customdata: rows.map(knot),
            hovertemplate: 'α %{customdata[0]:.2f}°<br>' + CL + ' %{customdata[1]:.3f}<br>' + CD + ' %{customdata[2]:.4f}<br>L/D %{customdata[3]:.2f}<br>' + (neutral ? CM + ' %{customdata[6]:.4f}' : 'Elevator %{customdata[4]:.1f}°') + '%{customdata[5]}<extra>' + escapeText(name) + '</extra>'});
          listed.add(d.entry.id);
        });
      });
    }
    const axisStyle = {gridcolor: 'rgba(240,240,250,.09)', zeroline: true, zerolinecolor: 'rgba(240,240,250,.22)', tickfont: {size: 12}};
    const title = text => ({text, standoff: 8, font: {size: text.includes('<sub>') ? 16 : 13}});
    const lift = {...axisStyle, title: title(CL)}, drag = {...axisStyle, title: title(CD), rangemode: 'tozero'}, angle = {...axisStyle, title: title('Angle of attack (°)')};
    const layout = {paper_bgcolor: '#000', plot_bgcolor: '#000', font: {family: 'WTSymbols, D-DIN, Bahnschrift, DIN Alternate, Segoe UI, sans-serif', color: '#b9b9c4', size: 12},
      margin: {l: 64, r: 52, t: Math.max(40, Math.ceil(traces.filter(t => t.showlegend).length / 2) * 22), b: 54}, hovermode: 'closest', hoverdistance: 30,
      hoverlabel: {bgcolor: '#0c0c0f', bordercolor: 'rgba(240,240,250,.35)', font: {color: '#f4f4fc', size: 12}},
      xaxis: view === 'polar' ? drag : angle, yaxis: view === 'cd' ? drag : lift,
      legend: {orientation: 'h', x: 0, y: 1.02, yanchor: 'bottom', font: {size: 12}, bgcolor: 'rgba(0,0,0,0)', itemdoubleclick: false},
      uirevision: `${view}-${JSON.stringify(shown.range)}-${shown.controls}`, dragmode: 'pan', modebar: {bgcolor: 'rgba(0,0,0,0)', color: '#8a8a96', activecolor: '#f0f0fa'}};
    notes = [];
    if (missing.length) {
      // Curves with nothing to draw, named below the x axis title.
      notes = [{xref: 'paper', yref: 'paper', x: 0, y: 0, xanchor: 'left', yanchor: 'top', yshift: -46, showarrow: false, align: 'left',
        font: {size: 12, color: '#8a8a96'}, text: missing.map(escapeText).join('<br>')}];
      layout.margin.b += 18 * missing.length;
    }
    // The labels in place keep their spots until the new ones are found (no flicker on a redraw).
    layout.annotations = [...notes, ...(chart.layout?.uirevision === layout.uirevision ? chart.layout.annotations || [] : []).filter(a => a.xref === 'x')];
    if (!chart.classList.contains('js-plotly-plot')) chart.innerHTML = '';
    Plotly.react(chart, traces, layout, {responsive: true, displaylogo: false, scrollZoom: true, modeBarButtonsToRemove: ['select2d', 'lasso2d'],
      toImageButtonOptions: {format: 'png', scale: 2, filename: 'WT-polar-' + (neutral ? 'neutral-' : '') + list.map(d => d.entry.aircraft_id).join('-vs-')},
      modeBarButtonsToAdd: [{name: 'Download data (CSV)', icon: DATA_ICONS.csv, click: () => download('csv')},
                            {name: 'Download data (JSON)', icon: DATA_ICONS.json, click: () => download('json')}]}).then(refresh);
    for (const name of ['plotly_click', 'plotly_relayout', 'plotly_restyle']) chart.removeAllListeners?.(name);
    // Zoom, pan or a resize changes what a pixel covers: the hover points and the labels are laid out again. A legend
    // click hides curves: the labels follow.
    chart.on('plotly_relayout', event => { if (!Object.keys(event || {}).every(k => k.startsWith('annotations'))) refresh(); });
    chart.on('plotly_restyle', () => { if (!refreshing) placeLabels(); });
    chart.on('plotly_click', async event => {
      const p = event.points?.[0], item = p && drawn[p.curveNumber], spot = item?.at[p.pointNumber]; if (!spot) return;
      const {d, curve, rows, cols} = item, [k, t] = spot;
      if (!t) return inspect(d, curve, rows[k]);
      // Between two calculated points: the server solves that exact angle of attack (the elevator command read off
      // the line picks the same trim).
      const lerp = c => rows[k][c] + (rows[k + 1][c] - rows[k][c]) * t;
      try {
        const answer = await api('/api/polar', {method: 'POST', headers: {'Content-Type': 'application/json'},
          body: JSON.stringify({aircraft: d.entry.aircraft_id, settings: settingsOf(d.entry), mach: [curve.mach], alpha: lerp(cols.A), command: lerp(cols.C), controls: shown.controls})}, d.entry.version);
        if (drawn.includes(item)) inspect(d, curve, answer.row);
      } catch (error) { showError(error.message); }
    });
  }
  // Hover (Leo, 2026-12-10: "make sure i can hover smoothly over the curves"): a hover point every few screen pixels
  // along each drawn line, at any zoom, each reading the line itself there (straight between the calculated points,
  // which are 0.25 degrees apart). Laid out again after every zoom, pan or resize; then the labels are placed.
  const HOVER_PIXELS = 3, HOVER_MOST = 400;
  async function refresh() {
    const chart = el('polar-chart'), full = chart._fullLayout;
    if (!full?.xaxis || !chart.data?.length || chart.data.length !== drawn.length) return;
    const xa = full.xaxis, ya = full.yaxis, W = xa._length, H = ya._length, xs = [], ys = [], data = [];
    for (const item of drawn) {
      const {rows, cols, knot} = item, values = rows.map(knot), x = [], y = [], custom = [];
      item.at = [];
      const px = values.map(v => [xa.c2p(v[item.xi]), ya.c2p(v[item.yi])]);
      values.forEach((v, i) => {
        x.push(v[item.xi]); y.push(v[item.yi]); custom.push(v); item.at.push([i, 0]);
        const w = values[i + 1]; if (!w) return;
        const [a, b] = px[i], [c, e] = px[i + 1];
        // Pieces of the line outside the view get no extra points.
        if (Math.max(a, c) < 0 || Math.min(a, c) > W || Math.max(b, e) < 0 || Math.min(b, e) > H) return;
        const pieces = Math.min(HOVER_MOST, Math.ceil(Math.hypot(c - a, e - b) / HOVER_PIXELS));
        for (let j = 1; j < pieces; j++) {
          const t = j / pieces, m = [0, 1, 2, 4, 6].map(q => v[q] + (w[q] - v[q]) * t);
          const value = [m[0], m[1], m[2], m[1] / m[2], m[3], '', m[4]];
          x.push(value[item.xi]); y.push(value[item.yi]); custom.push(value); item.at.push([i, t]);
        }
      });
      xs.push(x); ys.push(y); data.push(custom);
    }
    refreshing = true;
    try { await Plotly.restyle(chart, {x: xs, y: ys, customdata: data}); } finally { refreshing = false; }
    placeLabels();
  }

  // Mach labels (Leo, 2026-12-10: solid lines, the Mach number at each curve's end): each curve's label sits at its last
  // point in view (the high angle of attack end), on the side where it covers no curve and no other label; where every
  // side covers something, the side that covers least. Worked out in screen pixels, so it is redone after a zoom or pan.
  function placeLabels() {
    const chart = el('polar-chart'), full = chart._fullLayout;
    if (!full?.xaxis || !chart.data?.length || chart.data.length !== drawn.length) return;
    const xa = full.xaxis, ya = full.yaxis, W = xa._length, H = ya._length, right = W + full._size.r - 2;
    measure ||= document.createElement('canvas').getContext('2d');
    measure.font = `12px ${full.font.family}`;
    const visible = chart.data.map((t, i) => chart._fullData.find(f => f.index === i)?.visible === true);
    const knots = drawn.map(item => item.rows.map(r => { const v = [r[item.cols.A], r[item.cols.L], r[item.cols.D]]; return [v[item.xi], v[item.yi]]; }));
    const lines = knots.map((points, i) => visible[i] ? points.map(([x, y]) => [xa.c2p(x), ya.c2p(y)]) : []);
    // Whether a line passes through the box (a, b)-(c, d): Liang-Barsky on each of its pieces near the box.
    const crosses = (line, a, b, c, d) => {
      for (let k = 1; k < line.length; k++) {
        const [x0, y0] = line[k - 1], [x1, y1] = line[k];
        if (Math.max(x0, x1) < a || Math.min(x0, x1) > c || Math.max(y0, y1) < b || Math.min(y0, y1) > d) continue;
        let t0 = 0, t1 = 1, inside = true;
        for (const [p, q] of [[x0 - x1, x0 - a], [x1 - x0, c - x0], [y0 - y1, y0 - b], [y1 - y0, d - y0]]) {
          if (p === 0) { if (q < 0) { inside = false; break; } continue; }
          const r = q / p;
          if (p < 0) { if (r > t1) { inside = false; break; } t0 = Math.max(t0, r); } else { if (r < t0) { inside = false; break; } t1 = Math.min(t1, r); }
        }
        if (inside) return true;
      }
      return false;
    };
    // One label per curve (aircraft and Mach number): at the last point in view of its highest piece.
    const curves = new Map();
    chart.data.forEach((t, i) => { if (visible[i]) curves.set(`${t.meta.entry}|${t.meta.mach}`, i); });
    const placed = [], labels = [];
    // dx, dy from the point to the label's nearest edge or corner, in pixels (y down).
    const SIDES = [[7, 0], [7, -10], [7, 10], [0, -11], [0, 11], [-7, -10], [-7, 10], [-7, 0], [16, 0], [16, -16], [16, 16], [0, -22], [0, 22]];
    for (const i of curves.values()) {
      const t = chart.data[i], line = lines[i];
      let k = line.length - 1;
      while (k >= 0 && !(line[k][0] >= 0 && line[k][0] <= W && line[k][1] >= 0 && line[k][1] <= H)) k--;
      if (k < 0) continue;
      const w = measure.measureText(t.meta.text).width + 6, h = 20;
      // Where the end is crowded the label steps back along its curve, about two label heights at a time.
      const anchors = [k];
      for (let j = k - 1, run = 0; j >= 0 && anchors.length < 8; j--) {
        run += Math.hypot(line[j][0] - line[j + 1][0], line[j][1] - line[j + 1][1]);
        if (run >= 28 && line[j][0] >= 0 && line[j][0] <= W && line[j][1] >= 0 && line[j][1] <= H) { anchors.push(j); run = 0; }
      }
      let best = null;
      search: for (const [step, j] of anchors.entries()) {
        const [x, y] = line[j];
        for (const [dx, dy] of SIDES) {
          const a = dx > 0 ? x + dx : dx < 0 ? x + dx - w : x - w / 2, b = dy > 0 ? y + dy : dy < 0 ? y + dy - h : y - h / 2, c = a + w, d = b + h;
          // Covering another label is worst, leaving the chart next, then each curve under the label; the end is preferred.
          const cost = placed.filter(p => a < p[2] + 2 && c > p[0] - 2 && b < p[3] + 1 && d > p[1] - 1).length * 1000 + (a < 0 || c > right || b < 0 || d > H ? 300 : 0) +
            lines.filter(other => other.length && crosses(other, a - 1, b - 1, c + 1, d + 1)).length * 10 + step;
          if (!best || cost < best.cost) best = {cost, dx, dy, j, box: [a, b, c, d]};
          if (cost === step) break search;
        }
      }
      placed.push(best.box);
      k = best.j;
      labels.push({xref: 'x', yref: 'y', x: knots[i][k][0], y: knots[i][k][1], text: t.meta.text, showarrow: false, xshift: best.dx, yshift: -best.dy,
        xanchor: best.dx > 0 ? 'left' : best.dx < 0 ? 'right' : 'center', yanchor: best.dy > 0 ? 'top' : best.dy < 0 ? 'bottom' : 'middle', font: {size: 12, color: t.line.color}});
    }
    Plotly.relayout(chart, {annotations: [...notes, ...labels]});
  }

  // ---- Details of a clicked point -------------------------------------------------------
  function inspect(d, curve, row) {
    const info = d.info, at = name => row[column(d, name)], count = info.parts.length, base = info.columns.length;
    const dl = rows => '<dl>' + rows.filter(([, v]) => v != null).map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('') + '</dl>';
    const section = (title, rows) => rows.some(([, v]) => v != null) ? `<section><h3>${title}</h3>${dl(rows)}</section>` : '';
    // A part's share: listed where it carries any of the coefficient.
    const shares = (offset, digits) => info.parts.map((part, i) => [PART_NAMES[part] || part, Math.abs(row[base + offset + i]) >= .5 * 10 ** -digits ? fmt(row[base + offset + i], digits) : null]);
    el('polar-inspector').hidden = false;
    el('polar-point-title').textContent = `${entryName(d)} · ${machText(curve.mach)} · α ${fmt(at('alpha_deg'), 2)}°`;
    el('polar-point').innerHTML = `<div class="point-grid">${section('POLAR', [
      ['Angle of attack', fmt(at('alpha_deg'), 2) + '°'], [CL, fmt(at('cl'), 4)], [CD, fmt(at('cd'), 5)], ['L/D', fmt(at('cl') / at('cd'), 2)],
      ['Elevator', fmt(at('elevator_deg'), 2) + '°'], [CM, info.controls === 'neutral' ? fmt(at('cm'), 4) : null], ['Mach', machText(curve.mach).slice(2)], ['True airspeed', fmt(curve.speed_kmh, 0) + ' km/h'], ['Altitude', fmt(info.altitude_m, 0) + ' m'],
      ['Wing area', fmt(info.wing_area_m2, 2) + ' m²']])}${section('DRAG BY PART', shares(count, 5))}${section('LIFT BY PART', shares(0, 4))}</div>`;
  }

  // ---- Downloads ------------------------------------------------------------------------
  function download(kind) {
    const list = displayed(); if (!list.length) return;
    const text = kind === 'json' ? JSON.stringify(list.map(d => ({entry: d.index + 1, ...d.info, curves: d.curves})), null, 1) :
      [['entry', 'aircraft', 'mach', 'segment', ...list[0].info.columns, ...list[0].info.parts.map(p => 'cl_' + p), ...list[0].info.parts.map(p => 'cd_' + p)].join(','),
        ...list.flatMap(d => d.curves.flatMap(c => c.segments.flatMap((s, n) => s.rows.map(r => [d.index + 1, d.info.aircraft_id, c.mach, n + 1, ...r.map(v => +v.toFixed(7))].join(',')))))].join('\n');
    const link = document.createElement('a');
    link.href = URL.createObjectURL(new Blob([text], {type: kind === 'json' ? 'application/json' : 'text/csv'}));
    link.download = `WT-polar-${list.map(d => d.info.aircraft_id).join('-vs-')}.${kind}`;
    link.click(); setTimeout(() => URL.revokeObjectURL(link.href), 1000);
  }

  // The catalog arrives with the EM page's start; the list fills once it is there.
  function whenReady() { if (catalog()) populate(); else setTimeout(whenReady, 300); }
  document.addEventListener('game-versions-ready', () => { if (catalog()) populate(); });
  document.addEventListener('tool-tab-leave', event => {
    if (event.detail === 'polar' && catalog())
      sidebarRows.aircraft = entries.map(({id, aircraft_id, version}) => ({id, aircraft_id, ...(version ? {version} : {})}));
  });
  document.addEventListener('tool-tab-change', event => {
    if (event.detail !== 'polar') return;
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
    requestAnimationFrame(() => { if (el('polar-chart').data) Plotly.Plots.resize(el('polar-chart')); });
  });
  new ResizeObserver(() => { if (!root.hidden && el('polar-chart').data) Plotly.Plots.resize(el('polar-chart')); }).observe(el('polar-chart'));
  renderMachs(); updateForm(); whenReady();
})();
