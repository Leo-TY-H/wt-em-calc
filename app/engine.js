// Engine performance (Leo, 2026-10-28): shaft power, thrust and propeller efficiency (nose on the flight path) and SEP
// (1 g level flight) over altitude or true airspeed, at each aircraft's EM-page settings, for up to eight aircraft, fully
// upgraded (POST /api/engine, scripts/engine_performance.py). Laid out like the EM page; uses app.js's catalog
// (state.meta), api(), name helpers and loadout editor.
(() => {
  'use strict';
  const el = id => document.getElementById(id);
  const root = el('engine-workspace');
  if (!root) return;
  const MAX = 8, PROPS = ['piston', 'turboprop', 'mixed'];
  // Ranges (Leo, 2026-10-28): true airspeed 0-800 km/h for propeller aircraft, 0-1,300 with a jet added; altitude 0-10 km.
  const defaults = {altitude: 1000, speed: 300, axis: 'altitude', quantity: 'power', altitudes: [0, 10000], pitch: 15};
  // y(row, result): the plotted value of a sweep row (engine or propeller 1 where there are several; the details list
  // them all). base: the sweep a plot is drawn from, when it is another plot's over the aircraft's mass.
  const QUANTITIES = {
    power: {label: 'Power', title: 'Shaft power (hp)', y: r => r.power_hp, digits: 0, unit: ' hp', props: true},
    // Over the entry's mass at its settings (fuel, loadout, ammunition, additional mass; Leo, 2026-10-29).
    power_weight: {label: 'Power/weight', title: 'Power/weight (hp/kg)', y: (r, result) => r.power_hp / result.mass_kg, digits: 3, unit: ' hp/kg', props: true, base: 'power'},
    thrust: {label: 'Thrust', title: 'Thrust (kgf)', y: r => r.thrust_kgf, digits: 0, unit: ' kgf'},
    thrust_weight: {label: 'Thrust/weight', title: 'Thrust/weight', y: (r, result) => r.thrust_kgf / result.mass_kg, digits: 3, unit: '', base: 'thrust'},
    efficiency: {label: 'Efficiency', title: 'Propeller efficiency (%)', y: r => r.efficiency, digits: 1, unit: '%', props: true},
    // The game's fuel demand in the same engine state, all engines (Leo, 2026-10-29); mass flow: litres need a density.
    fuel: {label: 'Fuel flow', title: 'Fuel flow (kg/h)', y: r => r.fuel_kgh, digits: 0, unit: ' kg/h'},
    // In the game engine model's units, at no particular altitude or speed (Leo, 2026-10-29): pistons' BSFC against their
    // shaft power, jets' and turboprops' (turbine) TSFC and rockets' fuel flow against throttle.
    sfc: {label: 'SFC', y: r => r.bsfc ?? r.tsfc, sweep: 'sfc'},
    // 1 g level flight (Leo, 2026-10-28): the EM plotter's point solve, not the engine at angle of attack 0.
    // With 'Hold pitch angle' (Leo, 2026-12-10): the steady climb with the nose held that far above the horizon
    // (scripts/climb_state.py) instead of level flight, and a second line for its climb rate.
    sep: {label: 'SEP', title: 'SEP in level flight (m/s)', y: r => r.ps_mps, digits: 2, unit: ' m/s', level: true},
    // The mixture lever settings that give full power (Leo, 2026-11-08; engine_performance.mixture_band): a band from
    // the leanest (lean) to the richest (y), with the power left at 100% (power).
    mixture: {label: 'Mixture for full power', title: 'Mixture (%)', y: r => r.mixture_rich_percent?.[0], lean: r => r.mixture_lean_percent?.[0],
      power: r => r.mixture_power_percent?.[0], upperLean: r => r.mixture_upper_lean_percent?.[0], upperRich: r => r.mixture_upper_rich_percent?.[0],
      digits: 0, unit: '%', props: true, band: true}};
  const AXES = {altitude: {label: 'Altitude', x: r => r.altitude_m, title: 'Altitude (m)', unit: ' m'},
    speed: {label: 'Speed', x: r => r.speed_kmh, title: 'True airspeed (km/h)', unit: ' km/h'}};
  const GOVERNOR = {'target RPM': 'Holding RPM', 'minimum pitch': 'Fine pitch stop', 'maximum pitch': 'Coarse pitch stop',
    'fixed pitch': 'Fixed pitch', 'manual blade pitch': 'Manual blade angle'};
  const field = (id, label, unit, value, min, max) => `<label class="field" id="${id}-field">${label}<div class="input-unit"><input id="${id}" type="number" min="${min}" max="${max}" step="any" value="${value}" required aria-label="${label}"><span>${unit}</span></div></label>`;
  // Two inputs as the EM page's speed range: minimum → maximum.
  const range = (id, label, unit, name, [lo, hi], max) => `<div class="field" id="${id}-field"><div class="field-label">${label} <span>${unit}</span></div><div class="two-inputs"><input id="${id}-min" aria-label="Minimum ${name}" type="number" min="0" max="${max}" step="any" value="${lo}" required><span>→</span><input id="${id}-max" aria-label="Maximum ${name}" type="number" min="0" max="${max}" step="any" value="${hi}" required></div></div>`;
  const radios = (name, items, checked, label) => `<div class="mode-switch" role="radiogroup" aria-label="${label}">${Object.entries(items).map(([k, q]) =>
    `<label><input type="radio" name="${name}" value="${k}"${k === checked ? ' checked' : ''}><span>${q.label}</span></label>`).join('')}</div>`;

  root.innerHTML = `<aside class="sidebar"><form id="engine-form" novalidate>
    <fieldset id="engine-picker"><legend class="visually-hidden">Add aircraft</legend>
      <input id="engine-search" type="search" placeholder="Search aircraft…" autocomplete="off" aria-label="Search aircraft" aria-controls="engine-list">
      <div id="engine-list" class="aircraft-list" aria-label="Available aircraft"></div>
      <p id="engine-search-empty" class="hint" hidden>No aircraft match your search.</p>
    </fieldset>
    <div id="engine-selected" aria-label="Added aircraft"></div>
    <label class="field">Plot<select id="engine-quantity">${Object.entries(QUANTITIES).map(([k, q]) => `<option value="${k}"${k === defaults.quantity ? ' selected' : ''}>${q.label}</option>`).join('')}</select></label>
    <div class="field" id="engine-axis-field">X axis${radios('engine-axis', AXES, defaults.axis, 'X axis')}</div>
    ${field('engine-speed', 'True airspeed', 'km/h', defaults.speed, 5, '')}
    ${range('engine-altitude-range', 'Altitude range', 'm', 'altitude', defaults.altitudes, 30000)}
    ${field('engine-altitude', 'Altitude', 'm', defaults.altitude, 0, 30000)}
    ${range('engine-speed-range', 'True airspeed range', 'km/h', 'true airspeed', [0, 800], '')}
    <div id="engine-climb-field" hidden><label class="check-row"><input id="engine-climb" type="checkbox"> Hold pitch angle</label>
      ${field('engine-climb-pitch', 'Pitch angle', '°', defaults.pitch, -30, 90)}</div>
    <div class="sidebar-actions"><p id="engine-ready" class="hint" hidden></p>
      <div class="action-row"><button id="engine-run" class="primary-button" type="submit" disabled>Calculate</button><button id="engine-reset" class="secondary-button reset-button" type="button">Reset</button></div></div>
  </form></aside>
  <main>
    <div id="engine-error" class="error" role="alert" hidden></div>
    <section class="chart-card">
      <div id="engine-chart" aria-label="Engine performance"><div class="empty"><span class="empty-glyph">⌁</span><h2>Add an aircraft and press Calculate</h2></div></div></section>
    <section id="engine-version-changes" class="version-changes" hidden></section>
    <section id="engine-inspector" class="inspector" hidden><div class="inspector-heading"><h2 id="engine-point-title"></h2></div><div id="engine-point"></div></section>
  </main>
  <dialog id="engine-dialog" class="entry-dialog" aria-labelledby="engine-dialog-title"><header class="entry-dialog-header"><div><span class="eyebrow">AIRCRAFT SETTINGS</span><h2 id="engine-dialog-title"></h2></div><button type="button" id="engine-dialog-close" class="text-button" aria-label="Close settings">✕</button></header>
    <div class="entry-dialog-body"><div id="engine-version" class="version-picker" hidden></div><label class="field">Fuel load <output id="engine-fuel-label">30%</output><input id="engine-fuel" type="range" min="1" max="100" step="1" value="30"></label>
      <label id="engine-booster-fuel-field" class="field" hidden>Booster propellant <output id="engine-booster-fuel-label">100%</output><input id="engine-booster-fuel" type="range" min="0" max="100" step="1" value="100"></label>
      <label class="field">Throttle <output id="engine-throttle-label">110%</output><input id="engine-throttle" type="range" min="0" max="110" step="1" value="110"></label>
      <label id="engine-boosters-field" class="check-row" hidden><input id="engine-boosters" type="checkbox"> Booster on</label>
      <div id="engine-manual-field"><label class="check-row"><input id="engine-manual" type="checkbox"> Manual engine controls</label>
      <div id="engine-manual-settings"><label id="engine-pitch-auto-field" class="check-row"><input id="engine-pitch-auto" type="checkbox" checked> Automatic propeller control</label>
      <label class="field"><span id="engine-pitch-name">Propeller control</span> <output id="engine-pitch-label">Automatic</output><input id="engine-pitch" type="range" min="0" max="100" step="1" value="50"></label></div></div>
      <div id="engine-flaps-field" class="field"><label for="engine-flaps">Flaps</label> <output id="engine-flaps-label">0%</output><input id="engine-flaps" type="range" min="0" max="100" step="1" value="0">
        <div id="engine-flap-modes" class="flap-modes" role="group" aria-label="Flap positions"><button type="button" data-flap-mode="combat" aria-pressed="false">Combat</button><button type="button" data-flap-mode="takeoff" aria-pressed="false">Takeoff</button><button type="button" data-flap-mode="landing" aria-pressed="false">Landing</button></div></div>
      <div class="field loadout-field"><div class="loadout-field-heading"><span>Loadout</span><button type="button" id="engine-loadout-edit" class="text-button">Change…</button></div>
        <div id="engine-loadout-summary" class="loadout-summary"></div><small id="engine-loadout-detail"></small></div>
      <label id="engine-vehicle-field" class="field" hidden>Armament variant<select id="engine-vehicle"></select></label>
      <label class="field">Additional mass at CG<div class="input-unit"><input id="engine-mass" type="number" min="0" max="5000" step="any" value="0" aria-label="Additional mass at CG"><span>kg</span></div></label>
      <div class="divider"></div>
      <div class="apply-settings"><button id="engine-apply-all" type="button">Apply these settings to all added aircraft</button><span id="engine-apply-status" class="hint" role="status" aria-live="polite"></span></div></div></dialog>`;

  let entries = [], nextEntry = 1, results = new Map(), running = false, shown = null, editing = null;
  const catalog = () => (typeof state !== 'undefined' && state.meta) ? state.meta.aircraft : null;
  const showError = text => { el('engine-error').textContent = text; el('engine-error').hidden = !text; };
  const value = id => Number(el(id).value);
  const checked = name => root.querySelector(`input[name=${name}]:checked`).value;
  const propeller = a => PROPS.includes(a?.propulsion);
  const pitchable = a => propeller(a) && !!a?.manual_controls?.propeller_pitch;
  // The Automatic option keeps what the user chose; it applies where the game allows automatic pitch (on by default,
  // as the game's auto-pitch toggle) and a lever-only aircraft runs on the setting, so copying settings from one
  // aircraft never turns another aircraft's automatic pitch off.
  const autoPitch = (a, manual, auto) => !pitchable(a) || !manual || !!a.manual_controls.propeller_auto && auto;
  const pitchRequest = entry => autoPitch(aircraftOf(entry), entry.manual, entry.auto) ? 'auto' : entry.setting;
  // As app.js normalizeManualControls: an aircraft without automatic pitch keeps Automatic on (its propellers run on
  // the setting anyway); the request follows the entry's aircraft and build. Run after any change to either.
  const settlePitch = entry => {
    const a = aircraftOf(entry); if (!a) return;
    if (!pitchable(a) || !a.manual_controls.propeller_auto) entry.auto = true;
    entry.pitch = pitchRequest(entry);
  };
  const aircraftOf = entry => metaOf(entry.version)?.aircraft?.[entry.aircraft_id] ?? catalog()?.[entry.aircraft_id];
  const versionSuffix = e => window.GameVersions?.enabled() && (e.version || shown?.entries.some(x => x.version)) ? ` · ${e.version || GameVersions.default}` : '';
  // One sweep per calculation (Leo, 2026-10-28: the plot is chosen in the sidebar before Calculate).
  // run: {axis, level, altitude, speed, altitudes, speeds, climb}; the fixed value and range the axis does not use stay
  // out of the request and the cache key, and so does the pitch angle (climb) unless it is held. quantity: the plot asked for; the server refines only that curve and reuses points it
  // has solved (Leo, 2026-10-29).
  const body = (entry, run) => ({aircraft: entry.aircraft_id, sweep: run.axis, level: run.level, quantity: QUANTITIES[run.quantity].base || run.quantity,
    altitude_m: run.axis === 'speed' ? run.altitude : 0, speed_kmh: run.axis === 'altitude' ? run.speed : 300,
    ...(run.axis === 'altitude' && {altitude_range: run.altitudes}), ...(run.axis === 'speed' && {speed_range: run.speeds}),
    ...(run.level && run.climb != null && {climb_pitch: run.climb}),
    // SFC covers every throttle setting: the entry's own throttle plays no part.
    throttle: run.axis === 'sfc' ? +full(entry.aircraft_id, entry.version) : +entry.throttle, pitch: entry.pitch === 'auto' ? 'auto' : +entry.pitch, mass: entry.c});
  const key = (entry, run) => JSON.stringify({...body(entry, run), version: entry.version});
  const levelPlot = () => !!QUANTITIES[el('engine-quantity').value].level;
  // Plots of one group share a calculation: the engine sweeps, level flight (SEP), the throttle sweep (SFC).
  const group = q => QUANTITIES[q].level ? 'level' : QUANTITIES[q].sweep || 'engine';

  // ---- Aircraft list and cards ----------------------------------------------------------
  function populate() {
    const aircraft = catalog();
    const symbol = a => Number(cleanName(a.name) !== sortName(a.name));
    const rows = Object.entries({...state.extraAircraft, ...aircraft}).filter(([, a]) => !a.bomb_plane).sort(([, a], [, b]) => Number(b.supported) - Number(a.supported) ||
      sortName(a.name).localeCompare(sortName(b.name), undefined, {numeric: true}) || symbol(a) - symbol(b) || a.name.localeCompare(b.name));
    el('engine-list').innerHTML = rows.map(([id, a]) => `<div class="aircraft-option" data-search="${escapeText(id + ' ' + a.name)}" data-supported="${!!a.supported}" title="${escapeText(a.supported ? '' : a.reason || '')}"><span><strong>${escapeText(cleanName(a.name))}</strong><small><code>${escapeText(nameCode(a.name) || id)}</code>${a.only_in ? escapeText(' · Only in ' + a.only_in) : ''}</small></span><button type="button" data-add="${escapeText(id)}"${a.only_in ? ` data-version="${escapeText(a.only_in)}"` : ''} aria-label="Add ${escapeText(a.name)}"${a.supported ? '' : ' disabled'}>Add</button></div>`).join('');
    filter(); renderEntries(); updateForm();
  }
  function filter() {
    const normalize = text => text.toLowerCase().normalize('NFKD').replace(/[^a-z0-9]/g, '');
    const query = normalize(el('engine-search').value); let visible = 0;
    for (const row of el('engine-list').children) {
      row.hidden = !normalize(row.dataset.search).includes(query); if (!row.hidden) visible++;
      row.querySelector('button').disabled = row.dataset.supported !== 'true' || entries.length >= MAX || running;
    }
    // Only search results are listed (Leo, 2026-10-28): nothing until something is typed.
    el('engine-list').hidden = !query || !visible;
    el('engine-search-empty').hidden = !query || visible > 0;
  }
  // Cards as on the EM page (Leo, 2026-10-28): edit, duplicate and remove icons; edit opens the settings popup, which
  // holds only what changes engine output: the throttle (as the EM page's slider) and the propeller control.
  function renderEntries() {
    el('engine-selected').innerHTML = entries.map((e, i) => {
      const a = aircraftOf(e), name = a?.name || e.aircraft_id, off = running ? ' disabled' : '';
      return `<article class="aircraft-entry ${e.id === editing ? 'active' : ''}" data-entry="${e.id}" style="--entry-color:${entryColors[i]}">
        <div class="entry-heading"><span class="entry-number">${i + 1}</span><strong>${escapeText(cleanName(name))}</strong>${window.GameVersions?.enabled() ? `<code class="entry-version" title="${escapeText(GameVersions.rulesNote(e.version))}">${escapeText(GameVersions.rowLabel(e.version, aircraftOf(e)))}</code>` : ''}</div>
        <div class="entry-actions"><button type="button" class="entry-edit entry-icon" data-action="configure" aria-haspopup="dialog" aria-label="Edit settings of entry ${i + 1}" title="Edit settings"${off}>${EDIT_ICON}</button>
        <button type="button" class="entry-icon" data-action="duplicate" aria-label="Duplicate entry ${i + 1}" title="Duplicate"${entries.length >= MAX || running ? ' disabled' : ''}>${COPY_ICON}</button>
        <button type="button" class="entry-icon" data-action="remove" aria-label="Remove entry ${i + 1}" title="Remove"${off}>${REMOVE_ICON}</button></div></article>`;
    }).join('');
  }
  // The EM page's engine settings: throttle (%), Manual engine controls, Automatic propeller control and the propeller
  // setting (%); pitch is what they request: 'auto', or the manual setting. Full throttle is 110%, or 100% for aircraft
  // without WEP (app.js noWep: the game's throttle stops there). That is the lever; the slider, legend and SFC axis
  // show the game's reading of it (app.js throttleTop, throttleReading).
  // c: the EM page's mass settings (fuel, flaps, loadout, ammunition, additional mass), normalized as app.js
  // aircraftConditions does: ammunition only where the aircraft has it, flaps 0 without flaps, loadouts per aircraft.
  const FRESH = {throttle: null, manual: false, auto: true, setting: '50', pitch: 'auto', c: null};
  const full = (aircraft_id, version) => noWep(aircraft_id, version) ? '100' : '110';
  const reading = entry => Math.round(throttleReading(+entry.throttle, throttleTop(entry.aircraft_id, entry.version)));
  function massSettings(aircraft_id, from, version) {
    const a = metaOf(version).aircraft[aircraft_id] ?? catalog()[aircraft_id], d = state.meta.defaults, c = {fuel_percent: d.fuel_percent, extra_mass_kg: d.extra_mass_kg, flaps_percent: 0,
      loadout: '', stores_released: false, default_ammunition: d.default_ammunition, ammunition_vehicle: '', ...(from || {})};
    if (!a.ammunition?.variants?.[c.ammunition_vehicle]) c.ammunition_vehicle = a.ammunition?.vehicle_id || '';
    if (!ammunitionFor(a, c.ammunition_vehicle)?.supported) c.default_ammunition = false;
    c.flaps_percent = a.has_flaps ? Math.max(0, Math.min(100, Math.round(c.flaps_percent || 0))) : 0;
    if (!a.loadouts?.supported || !c.loadout) { c.loadout = ''; c.stores_released = false; }
    // 'Booster on' only where a booster is fitted and holds propellant (app.js boostersFitted); sent with the mass
    // settings, as is the booster propellant (100% = the game's spawn load) where the server knows it.
    if ('booster_fuel_percent' in d) c.booster_fuel_percent = Math.max(0, Math.min(100, Math.round(c.booster_fuel_percent ?? 100)));
    else delete c.booster_fuel_percent;
    c.boosters = !!c.boosters && boostersFitted(aircraft_id, a, c, version) && c.booster_fuel_percent !== 0;
    return c;
  }
  const addEntry = (aircraft_id, from = FRESH, version = from.version) => {
    if (entries.length >= MAX) return;
    const {manual, auto, setting, pitch} = from, throttle = from.throttle ?? full(aircraft_id, version);
    // These rows also travel to EM and altitude, whose API requires entry_ identifiers.
    let id; do { id = `entry_engine_${nextEntry++}`; } while (entries.some(entry => entry.id === id));
    entries.push({id, aircraft_id, ...(version ? {version} : {}), throttle, manual, auto, setting, pitch, c: massSettings(aircraft_id, from.c && structuredClone(from.c), version)});
    renderEntries(); filter(); updateForm();
  };
  el('engine-list').addEventListener('click', event => {
    const button = event.target.closest('[data-add]'); if (button && !button.disabled) addEntry(button.dataset.add, FRESH, button.dataset.version);
  });
  el('engine-selected').addEventListener('click', event => {
    const button = event.target.closest('[data-action]'); if (!button || button.disabled || running) return;
    const index = entries.findIndex(e => e.id === button.closest('[data-entry]').dataset.entry), entry = entries[index];
    if (button.dataset.action === 'duplicate') return addEntry(entry.aircraft_id, entry);
    if (button.dataset.action === 'remove') { entries.splice(index, 1); renderEntries(); filter(); updateForm(); render(); return; }
    editing = entry.id; showSettings(); renderEntries();
    window.GameVersions?.picker(el('engine-version'), {file: aircraftOf(entry)?.fm_id || entry.aircraft_id, kind: 'fm', current: entry.version, onPick: version => setVersion(entry, version)});
    el('engine-dialog-title').textContent = `${index + 1} · ${cleanName(aircraftOf(entry)?.name || entry.aircraft_id)}`;
    el('engine-dialog').style.setProperty('--entry-color', entryColors[index]);
    el('engine-dialog').showModal();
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
    entry.c = massSettings(entry.aircraft_id, entry.c, version);
    if (+entry.throttle > +full(entry.aircraft_id, version)) entry.throttle = full(entry.aircraft_id, version);
    settlePitch(entry);
    const note = await dropMissingLoadout(row, entry.aircraft_id, entry.c, version);
    if (!current()) return undefined;
    if (editing === entry.id) showSettings();
    renderEntries(); updateForm();
    return {note: note || (row.data_version_used ? `That build couldn't compile this aircraft, so it uses data from ${row.data_version_used}.` : '')};
  }

  // ---- Settings popup: applies as it changes; ✕, Escape or a click outside puts it away ------
  // The EM page's rules (app.js syncLabels, normalizeManualControls); radiators are left out (drag only).
  function showSettings() {
    const entry = entries.find(e => e.id === editing), a = aircraftOf(entry), kind = a?.manual_controls?.pitch_kind, variants = a?.ammunition?.variants;
    el('engine-fuel').value = entry.c.fuel_percent; el('engine-flaps').value = entry.c.flaps_percent; el('engine-mass').value = entry.c.extra_mass_kg;
    el('engine-vehicle-field').hidden = !variants || Object.keys(variants).length < 2;
    el('engine-vehicle').innerHTML = variants ? Object.keys(variants).map(v => `<option value="${escapeText(v)}">${escapeText(a.vehicle_names?.find(n => n.vehicle_id === v)?.display_name || v)}</option>`).join('') : '';
    if (variants) el('engine-vehicle').value = entry.c.ammunition_vehicle;
    el('engine-apply-all').disabled = entries.length < 2; el('engine-apply-status').textContent = '';
    showLoadoutSummary(entry);
    el('engine-throttle').max = throttleTop(entry.aircraft_id, entry.version); el('engine-throttle').value = reading(entry); el('engine-manual').checked = entry.manual;
    el('engine-boosters').checked = !!entry.c.boosters;el('engine-booster-fuel').value = entry.c.booster_fuel_percent ?? 100;
    el('engine-pitch-auto').checked = entry.auto; el('engine-pitch').value = entry.setting;
    el('engine-pitch-name').textContent = kind === 'RPM governor' ? 'Propeller RPM setting' : kind === 'Blade angle' ? 'Propeller blade-angle setting' : 'Propeller control';
    syncSettings();
  }
  function syncSettings() {
    const a = aircraftOf(entries.find(e => e.id === editing)), caps = a?.manual_controls || {};
    el('engine-fuel-label').textContent = el('engine-fuel').value + '%';
    el('engine-throttle-label').textContent = el('engine-throttle').value + '%';
    el('engine-flaps-field').hidden = !a?.has_flaps; el('engine-flaps-label').textContent = el('engine-flaps').value + '%';
    for (const button of el('engine-flap-modes').children) {
      const percent = a?.flaps?.modes[button.dataset.flapMode];
      button.disabled = percent == null; button.setAttribute('aria-pressed', String(!button.disabled && +el('engine-flaps').value === Math.round(percent)));
    }
    el('engine-manual-field').hidden = !caps.propeller_pitch;
    const entry = entries.find(e => e.id === editing);
    const fitted = !!entry && boostersFitted(entry.aircraft_id, a, entry.c, entry.version);
    el('engine-booster-fuel-field').hidden = !fitted || !('booster_fuel_percent' in state.meta.defaults);
    el('engine-booster-fuel-label').textContent = el('engine-booster-fuel').value + '%';
    el('engine-boosters-field').hidden = !fitted || +el('engine-booster-fuel').value === 0;
    el('engine-manual-settings').hidden = !el('engine-manual').checked;
    el('engine-pitch-auto-field').hidden = !caps.propeller_auto;
    const auto = autoPitch(a, true, el('engine-pitch-auto').checked);
    el('engine-pitch').disabled = auto; el('engine-pitch-label').textContent = auto ? 'Automatic' : el('engine-pitch').value + '%';
  }
  function saveSettings() {
    syncSettings();
    const entry = entries.find(e => e.id === editing); if (!entry) return;
    Object.assign(entry, {throttle: String(throttleLever(+el('engine-throttle').value, +el('engine-throttle').max)), manual: el('engine-manual').checked, auto: el('engine-pitch-auto').checked, setting: el('engine-pitch').value});
    settlePitch(entry);
    const mass = Number(el('engine-mass').value);
    Object.assign(entry.c, {fuel_percent: Number(el('engine-fuel').value), flaps_percent: Number(el('engine-flaps').value),
      boosters: el('engine-boosters').checked && !el('engine-boosters-field').hidden,
      ...(entry.c.booster_fuel_percent !== undefined && {booster_fuel_percent: Number(el('engine-booster-fuel').value)}),
      extra_mass_kg: el('engine-mass').checkValidity() && Number.isFinite(mass) ? mass : entry.c.extra_mass_kg});
    el('engine-apply-status').textContent = '';
  }
  for (const id of ['engine-fuel', 'engine-booster-fuel', 'engine-throttle', 'engine-boosters', 'engine-manual', 'engine-pitch-auto', 'engine-pitch', 'engine-flaps', 'engine-mass']) el(id).addEventListener('input', saveSettings);
  el('engine-flap-modes').addEventListener('click', event => {
    const button = event.target.closest('[data-flap-mode]'), entry = entries.find(e => e.id === editing);
    if (!button || button.disabled || !entry) return;
    el('engine-flaps').value = Math.round(aircraftOf(entry).flaps.modes[button.dataset.flapMode]); saveSettings();
  });
  el('engine-vehicle').addEventListener('change', () => {
    // Each armament variant has its own pylons and presets (as the EM page).
    const entry = entries.find(e => e.id === editing); if (!entry) return;
    entry.c = massSettings(entry.aircraft_id, {...entry.c, ammunition_vehicle: el('engine-vehicle').value, loadout: '', stores_released: false});
    showLoadoutSummary(entry);
  });
  // Loadout: the EM page's summary and editor (app.js openLoadoutEditor with this entry's settings).
  async function showLoadoutSummary(entry) {
    const a = aircraftOf(entry), c = entry.c;
    const available = !!a.loadouts?.supported, ammunition = !!ammunitionFor(a, c.ammunition_vehicle)?.supported;
    el('engine-loadout-edit').disabled = !available && !ammunition;
    el('engine-loadout-summary').textContent = loadoutText(c, cachedLoadouts(entry.aircraft_id, c.ammunition_vehicle, entry.version));
    el('engine-loadout-detail').textContent = c.loadout ? '' : c.default_ammunition ? ammunitionText(a, c.ammunition_vehicle) :
      available || ammunition ? 'Nothing aboard' : (a.loadouts?.reason || 'Loadouts are unavailable for this aircraft.');
    if (!available || !c.loadout) return;
    try {
      const info = await fetchLoadouts(entry.aircraft_id, c.ammunition_vehicle, entry.version);
      if (editing !== entry.id) return;
      el('engine-loadout-summary').textContent = loadoutText(c, info);
      el('engine-loadout-detail').textContent = loadoutFigures(loadoutTotals(c.loadout, info)) + (c.stores_released ? ' · stores released, racks stay' : '');
    } catch (cause) { el('engine-loadout-detail').textContent = 'Could not load loadouts: ' + cause.message; }
  }
  el('engine-loadout-edit').addEventListener('click', () => {
    const entry = entries.find(e => e.id === editing); if (!entry) return;
    openLoadoutEditor({id: entry.id, aircraft_id: entry.aircraft_id, version: entry.version, c: entry.c, applied() { if (editing === entry.id) { showLoadoutSummary(entry); saveSettings(); } }});
  });
  el('engine-apply-all').addEventListener('click', () => {
    // As the EM page: every setting to every entry; a loadout and armament variant only to the same aircraft.
    const source = entries.find(e => e.id === editing); if (!source || entries.length < 2) return;
    saveSettings();
    for (const entry of entries) {
      if (entry === source) continue;
      const same = entry.aircraft_id === source.aircraft_id;
      entry.c = massSettings(entry.aircraft_id, same ? structuredClone(source.c) : {...source.c, loadout: '', stores_released: false, ammunition_vehicle: ''});
      entry.throttle = String(Math.min(+source.throttle, +full(entry.aircraft_id)));
      Object.assign(entry, {manual: source.manual, auto: source.auto, setting: source.setting});
      settlePitch(entry);
    }
    el('engine-apply-status').textContent = `Applied to all ${entries.length} aircraft.`;
  });
  el('engine-dialog-close').addEventListener('click', () => el('engine-dialog').close());
  el('engine-dialog').addEventListener('click', event => { if (event.target === el('engine-dialog')) el('engine-dialog').close(); });
  el('engine-dialog').addEventListener('close', () => { editing = null; renderEntries(); });
  el('engine-search').addEventListener('input', filter);
  el('engine-search').addEventListener('keydown', event => { if (event.key === 'Enter') event.preventDefault(); });

  // ---- Form -----------------------------------------------------------------------------
  function axisControls() {
    // Over altitude the sweep holds one speed; over speed, one altitude; SFC needs neither.
    const axis = checked('engine-axis'), sfc = !!QUANTITIES[el('engine-quantity').value].sweep;
    el('engine-axis-field').hidden = sfc;
    el('engine-speed-field').hidden = sfc || axis !== 'altitude'; el('engine-altitude-field').hidden = sfc || axis !== 'speed';
    el('engine-altitude-range-field').hidden = sfc || axis === 'speed'; el('engine-speed-range-field').hidden = sfc || axis === 'altitude';
    el('engine-climb-field').hidden = !levelPlot(); el('engine-climb-pitch-field').hidden = !el('engine-climb').checked;
  }
  let speedRangeEdited = false;
  const defaultTopSpeed = () => entries.some(e => !propeller(aircraftOf(e))) ? 1300 : 800;
  const rangeOf = id => [value(id + '-min'), value(id + '-max')];
  // Plot choices no added aircraft has (power and efficiency need a propeller).
  function plotOptions() {
    const kinds = entries.map(e => aircraftOf(e)?.propulsion);
    for (const option of el('engine-quantity').options)
      option.disabled = !!entries.length && !!QUANTITIES[option.value].props && !kinds.some(k => PROPS.includes(k));
    if (el('engine-quantity').selectedOptions[0]?.disabled) el('engine-quantity').value = 'thrust';
  }
  function updateForm() {
    plotOptions();
    if (!speedRangeEdited) el('engine-speed-range-max').value = defaultTopSpeed();
    for (const id of ['engine-altitude-range', 'engine-speed-range'])
      el(id + '-max').setCustomValidity(value(id + '-max') > value(id + '-min') ? '' : 'must exceed the minimum');
    const invalid = ['engine-speed', 'engine-altitude', 'engine-altitude-range-min', 'engine-altitude-range-max', 'engine-speed-range-min', 'engine-speed-range-max', 'engine-climb-pitch']
      .map(el).find(input => !input.closest('[hidden]') && !input.checkValidity());
    el('engine-ready').textContent = invalid && entries.length ? `${invalid.getAttribute('aria-label')}: ${invalid.validationMessage}` : '';
    el('engine-ready').hidden = !el('engine-ready').textContent;
    el('engine-run').disabled = running || !catalog() || !entries.length || !!invalid;
  }
  // The x axis takes effect at the next Calculate; the plotted quantity redraws at once from the calculated sweep.
  root.querySelectorAll('input[name=engine-axis]').forEach(input => input.addEventListener('change', axisControls));
  el('engine-climb').addEventListener('change', () => { axisControls(); updateForm(); });
  // Engine quantities share one calculation; SEP is another (level flight), so switching to or from it waits for Calculate.
  el('engine-quantity').addEventListener('change', () => { axisControls(); updateForm(); if (shown && group(el('engine-quantity').value) === shown.group) render(); });
  el('engine-form').addEventListener('input', event => {
    if (event.target.id.startsWith('engine-speed-range'))speedRangeEdited = true;
    if (event.target.type === 'number') updateForm();
  });
  el('engine-reset').addEventListener('click', () => {
    if (running) return;
    el('engine-speed').value = defaults.speed; el('engine-altitude').value = defaults.altitude;
    [el('engine-altitude-range-min').value, el('engine-altitude-range-max').value] = defaults.altitudes;
    el('engine-speed-range-min').value = 0; speedRangeEdited = false;
    root.querySelector(`input[name=engine-axis][value=${defaults.axis}]`).checked = true;
    el('engine-quantity').value = defaults.quantity; el('engine-climb').checked = false; el('engine-climb-pitch').value = defaults.pitch;
    for (const e of entries) Object.assign(e, FRESH, {throttle: full(e.aircraft_id), c: massSettings(e.aircraft_id)});
    el('engine-search').value = ''; axisControls(); renderEntries(); filter(); updateForm(); render();
  });

  // ---- Calculation: one request per entry, the button filling as they finish --------------
  const RUN_LABEL = el('engine-run').innerHTML;
  function busy(on) {
    running = on; const run = el('engine-run');
    run.innerHTML = on ? 'Calculating…' : RUN_LABEL; run.classList.toggle('calculating', on); run.style.setProperty('--progress', '0%');
    el('engine-reset').disabled = on; renderEntries(); filter(); updateForm();
  }
  el('engine-form').addEventListener('submit', async event => {
    event.preventDefault(); if (running || !entries.length) return;
    const quantity = el('engine-quantity').value, axis = QUANTITIES[quantity].sweep || checked('engine-axis'), wanted = [...entries];
    const run = {axis, level: levelPlot(), group: group(quantity), quantity, altitude: value('engine-altitude'), speed: value('engine-speed'),
      altitudes: rangeOf('engine-altitude-range'), speeds: rangeOf('engine-speed-range'),
      climb: levelPlot() && el('engine-climb').checked ? value('engine-climb-pitch') : null};
    showError(''); busy(true);
    try {
      for (const [i, entry] of wanted.entries()) {
        const id = key(entry, run);
        if (!results.has(id)) results.set(id, await api('/api/engine', {method: 'POST', headers: {'Content-Type': 'application/json'},
          body: JSON.stringify(body(entry, run))}, entry.version));
        el('engine-run').style.setProperty('--progress', `${(i + 1) / wanted.length * 100}%`);
      }
      shown = {...run, entries: wanted.map(e => structuredClone(e))};
      el('engine-inspector').hidden = true; render();
      window.GameVersions?.changes(el('engine-version-changes'), wanted.map(e => ({id: e.aircraft_id, kind: 'fm', version: e.version, name: cleanName(aircraftOf(e)?.name || e.aircraft_id)})));
    } catch (error) { showError(error.message); }
    finally { busy(false); }
  });

  // ---- Plot -------------------------------------------------------------------------------
  // The calculated entries still on the page, each with its result and colour.
  function displayed() {
    if (!shown) return [];
    return shown.entries.map(e => {
      const index = entries.findIndex(x => x.id === e.id);
      return index < 0 ? null : {entry: e, index, color: entryColors[index], result: results.get(key(e, shown))};
    }).filter(d => d?.result);
  }
  const available = (q, list) => list.some(d => (!QUANTITIES[q].props || propeller(aircraftOf(d.entry))) &&
    d.result.modes.some(m => m[shown.axis].some(r => Number.isFinite(QUANTITIES[q].y(r, d.result)))));
  // Legend: aircraft · number, then the settings that differ from the defaults (full throttle, automatic pitch).
  const entryName = (d, swept) => `${cleanName(d.result.name)} · ${d.index + 1}${versionSuffix(d.entry)}${!swept && d.entry.throttle !== full(d.entry.aircraft_id, d.entry.version) ? ` · ${reading(d.entry)}%` : ''}${d.entry.pitch !== 'auto' ? ` · ${d.entry.pitch}% pitch` : ''}${d.entry.c?.boosters ? ' · boosters on' : ''}`;
  function render() {
    const list = displayed(), chart = el('engine-chart');
    if (!list.length) {
      if (chart.classList.contains('js-plotly-plot')) Plotly.purge(chart);
      chart.innerHTML = '<div class="empty"><span class="empty-glyph">⌁</span><h2>Add an aircraft and press Calculate</h2></div>';
      el('engine-inspector').hidden = true; return;
    }
    if (shown.axis === 'sfc') return renderSfc(list);
    // A plot of another group keeps the one calculated until the next Calculate.
    let q = group(el('engine-quantity').value) === shown.group ? el('engine-quantity').value : shown.quantity;
    // Mixture stays chosen without a lever to show: the plot says which aircraft have none.
    if (!available(q, list) && q !== 'mixture') { q = shown.level ? 'sep' : 'thrust'; el('engine-quantity').value = q; }
    const axis = shown.axis, quantity = QUANTITIES[q], x = AXES[axis], traces = [], noLever = new Set(), older = new Set();
    // A held pitch angle: SEP of the climb, its climb rate dashed, and a ring where the two cross (no acceleration
    // along the path: at that pitch the aircraft settles there).
    const climbing = q === 'sep' && shown.climb != null, rings = [];
    for (const d of list) {
      const modes = d.result.modes;
      for (const mode of modes) {
        const rows = mode[axis], value = f => rows.map(r => r.solved ? f(r, d.result) ?? null : null), y = value(quantity.y);
        // An entry without this quantity (a jet's power) draws nothing and takes no legend row. Under the mixture plot it
        // is named: no lever, or rows from a calculator without the band (another build's server).
        if (!y.some(Number.isFinite)) {
          const solved = rows.filter(r => r.solved);
          if (quantity.band && solved.length) (!propeller(aircraftOf(d.entry)) || solved.every(r => Array.isArray(r.mixture_rich_percent)) ? noLever : older).add(entryName(d));
          continue;
        }
        // Hover every 1 km/h or 1 m along the drawn curve (Leo, 2026-10-29): between solved points its own straight
        // segments (the refinement keeps them within 0.05% of the plotted range); a click solves the exact point.
        // Each series sampled the same way: the plotted value, and for the mixture band its lean edge, the power at 100%
        // and the full-power piece above a gap (null where there is none).
        const series = [y, ...(quantity.band ? [quantity.lean, quantity.power, quantity.upperLean, quantity.upperRich].map(value) : []),
          ...(climbing ? [value(r => r.climb_mps), value(r => r.accel_mps2)] : [])];
        const hx = [], hs = series.map(() => []);
        rows.forEach((r, i) => {
          const x0 = x.x(r), x1 = i + 1 < rows.length ? x.x(rows[i + 1]) : x0;
          hx.push(x0); series.forEach((s, k) => hs[k].push(s[i]));
          if (!Number.isFinite(y[i]) || !Number.isFinite(y[i + 1])) return;
          // Where a type 1 mixer's full-power piece above a gap joins the one below, the richest edge jumps (the Mosquito
          // near 6 km): no line joins the two rows (Leo, 2026-11-08).
          if (quantity.band && Number.isFinite(series[3][i]) !== Number.isFinite(series[3][i + 1]) && Math.abs(y[i + 1] - y[i]) > .5) {
            hx.push((x0 + x1) / 2); series.forEach((s, k) => hs[k].push(null)); return;
          }
          for (let v = Math.floor(x0) + 1; v < x1; v++) {
            hx.push(v); series.forEach((s, k) => hs[k].push(Number.isFinite(s[i]) && Number.isFinite(s[i + 1]) ? s[i] + (s[i + 1] - s[i]) * (v - x0) / (x1 - x0) : null));
          }
        });
        const name = entryName(d), meta = {entry: d.entry.id, mode: mode.key};
        if (quantity.band) { traces.push(...bandTraces(d, name, meta, hx, hs, x.unit)); continue; }
        if (climbing) {
          // Hover on either line: SEP, climb rate and acceleration along the path there.
          const both = hx.map((_, i) => [hs[0][i], hs[1][i], hs[2][i]]);
          const text = `${escapeText(mode.label)}<br>SEP %{customdata[0]:,.2f} m/s<br>Climb rate %{customdata[1]:,.2f} m/s<br>Acceleration %{customdata[2]:,.2f} m/s²<br>%{x:,.0f}${x.unit}<extra></extra>`;
          traces.push({type: 'scatter', mode: 'lines', x: hx, y: hs[0], name, meta, line: {color: d.color, width: 2.4}, connectgaps: false,
            hoverlabel: {bordercolor: d.color}, customdata: both, hovertemplate: text});
          traces.push({type: 'scatter', mode: 'lines', x: hx, y: hs[1], name: `Climb rate · ${d.index + 1}`, meta, line: {color: d.color, width: 1.8, dash: 'dash'},
            connectgaps: false, hoverlabel: {bordercolor: d.color}, customdata: both, hovertemplate: text});
          rows.forEach((r, i) => {
            const next = rows[i + 1], a = y[i] - r.climb_mps, b = next && y[i + 1] - next.climb_mps;
            if (!next || !Number.isFinite(a) || !Number.isFinite(b) || a === b || a * b > 0 || !b) return;
            const t = a / (a - b);
            rings.push({color: d.color, x: x.x(r) + (x.x(next) - x.x(r)) * t, y: y[i] + (y[i + 1] - y[i]) * t});
          });
          continue;
        }
        traces.push({type: 'scatter', mode: 'lines', x: hx, y: hs[0], name, meta, line: {color: d.color, width: 2.4}, connectgaps: false,
          hoverlabel: {bordercolor: d.color},
          hovertemplate: `${escapeText(mode.label)}<br>%{y:,.${quantity.digits}f}${quantity.unit}<br>%{x:,.0f}${x.unit}<extra></extra>`});
        // Supercharger gear changes over altitude: a mark where each new gear starts.
        if (axis === 'altitude' && !quantity.band && d.result.stages.some(n => n > 1)) {
          const marks = rows.filter((r, i) => r.solved && i && rows[i - 1].solved && String(r.gear) !== String(rows[i - 1].gear));
          if (marks.length) traces.push({type: 'scatter', mode: 'markers', x: marks.map(x.x), y: marks.map(r => quantity.y(r, d.result)), showlegend: false,
            meta: {entry: d.entry.id, mode: mode.key}, marker: {color: d.color, size: 9, symbol: 'diamond-open', line: {width: 2}},
            hoverlabel: {bordercolor: d.color}, customdata: marks.map(r => `${mode.label} · gear ${r.gear.join(' / ')}`),
            hovertemplate: `%{customdata}<br>%{x:,.0f}${x.unit}<extra></extra>`});
        }
      }
    }
    for (const color of new Set(rings.map(r => r.color))) {
      const own = rings.filter(r => r.color === color);
      traces.push({type: 'scatter', mode: 'markers', x: own.map(r => r.x), y: own.map(r => r.y), showlegend: false,
        marker: {color, size: 9, symbol: 'circle-open', line: {width: 2}}, hoverlabel: {bordercolor: color},
        hovertemplate: `SEP = climb rate<br>%{y:,.2f} m/s<br>%{x:,.0f}${x.unit}<extra></extra>`});
    }
    const fixed = axis === 'altitude' ? `${fmt(shown.speed, 0)} km/h TAS` : `${fmt(shown.altitude, 0)} m`;
    const axisStyle = {gridcolor: 'rgba(240,240,250,.09)', zeroline: false, tickfont: {size: 12}, separatethousands: true};
    const layout = {paper_bgcolor: '#000', plot_bgcolor: '#000', font: {family: 'WTSymbols, D-DIN, Bahnschrift, DIN Alternate, Segoe UI, sans-serif', color: '#b9b9c4', size: 12},
      margin: {l: 64, r: 22, t: Math.max(40, Math.ceil(traces.filter(t => t.showlegend !== false).length / 2) * 22), b: 54}, hovermode: 'closest',
      hoverlabel: {bgcolor: '#0c0c0f', bordercolor: 'rgba(240,240,250,.35)', font: {color: '#f4f4fc', size: 12}},
      xaxis: {...axisStyle, title: {text: `${x.title} · ${fixed}`, standoff: 8, font: {size: 13}}, range: axis === 'altitude' ? shown.altitudes : shown.speeds},
      yaxis: {...axisStyle, title: {text: climbing ? `SEP and climb rate at ${fmt(shown.climb, 1).replace(/\.0$/, '')}° pitch (m/s)` : quantity.title, standoff: 8, font: {size: 13}}, rangemode: ['efficiency', 'sep'].includes(q) ? 'normal' : 'tozero', zeroline: !!quantity.level, zerolinecolor: 'rgba(240,240,250,.35)'},
      legend: {orientation: 'h', x: 0, y: 1.02, yanchor: 'bottom', font: {size: 12}, bgcolor: 'rgba(0,0,0,0)', itemdoubleclick: false},
      uirevision: `${axis}-${q}${climbing ? '-climb' : ''}`, dragmode: 'pan', modebar: {bgcolor: 'rgba(0,0,0,0)', color: '#8a8a96', activecolor: '#f0f0fa'}};
    if (quantity.band) {
      // The lever runs from 0 to 120% (the game caps it there); 100% marked. Filled traces would reverse the legend.
      Object.assign(layout.yaxis, {range: [0, 125], ticksuffix: '%', tickvals: [0, 20, 40, 60, 80, 100, 120]});
      layout.legend.traceorder = 'normal';
      layout.shapes = [{type: 'line', xref: 'paper', x0: 0, x1: 1, y0: 100, y1: 100, line: {color: 'rgba(240,240,250,.35)', width: 1, dash: 'dash'}}];
      // Entries drawn without a band, named below the x axis title, a few to a line.
      const lines = [['No mixture lever', noLever], ["Not in this build's calculator", older]].filter(([, names]) => names.size).flatMap(([label, names]) =>
        [...names].reduce((out, n, i) => (i % 3 ? out[out.length - 1].push(n) : out.push([n]), out), []).map((part, i) => (i ? '' : label + ': ') + part.map(escapeText).join(', ')));
      if (lines.length) {
        layout.annotations = [{xref: 'paper', yref: 'paper', x: 0, y: 0, xanchor: 'left', yanchor: 'top', yshift: -46, showarrow: false, align: 'left',
          font: {size: 12, color: '#8a8a96'}, text: lines.join('<br>')}];
        layout.margin.b += 18 * lines.length;
      }
    }
    draw(list, traces, layout, (mode, p, d) => mode[axis].find(r => x.x(r) === p.x) || exact(d, axis, p.x));
  }
  // The mixture band of one entry: for each run of solved rows and each full-power piece, its lean edge and
  // then its richest setting filled down to it, so a fill never spans a gap or reaches another entry's trace. One
  // legend row per entry, toggling all of its pieces. hs: plotted (richest), lean, power at 100%, upper lean, upper rich.
  function bandTraces(d, name, meta, hx, hs, unit) {
    const out = [], legendgroup = `${meta.entry}-${meta.mode}`;
    const runs = (lo, hi) => hx.reduce((list, _, i) => {
      if (!Number.isFinite(lo[i]) || !Number.isFinite(hi[i])) return list;
      if (i && Number.isFinite(lo[i - 1]) && Number.isFinite(hi[i - 1])) list[list.length - 1][1] = i + 1; else list.push([i, i + 1]);
      return list;
    }, []);
    for (const [lo, hi, text] of [[hs[1], hs[0], 'Full power'], [hs[3], hs[4], 'Full power again']])
      for (const [a, b] of runs(lo, hi)) {
        const xs = hx.slice(a, b), los = lo.slice(a, b);
        // Both edges solid (Leo, 2026-11-08).
        out.push({type: 'scatter', mode: 'lines', x: xs, y: los, showlegend: false, legendgroup, meta, line: {color: d.color, width: 2.4}, hoverinfo: 'skip'});
        out.push({type: 'scatter', mode: 'lines', x: xs, y: hi.slice(a, b), name, legendgroup, showlegend: !out.some(t => t.showlegend), meta,
          line: {color: d.color, width: 2.4}, fill: 'tonexty', fillcolor: rgba(d.color, .12), hoverlabel: {bordercolor: d.color},
          customdata: xs.map((_, i) => [los[i], hs[2][a + i]]),
          hovertemplate: `${escapeText(name)}<br>${text} from %{customdata[0]:.0f}% to %{y:.0f}% mixture<br>At 100%: %{customdata[1]:.0f}% power<br>%{x:,.0f}${unit}<extra></extra>`});
      }
    return out;
  }
  // The exact state at a clicked point between solved ones: the server solves it as the sweep solves its points.
  async function exact(d, axis, at) {
    const request = {...body(d.entry, shown), point: true, altitude_m: axis === 'altitude' ? at : shown.altitude, speed_kmh: axis === 'speed' ? at : shown.speed};
    try { return (await api('/api/engine', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(request)}, d.entry.version)).row; }
    catch (error) { showError(error.message); return null; }
  }
  // find(mode, point, entry): the clicked sweep row (or its promise).
  function draw(list, traces, layout, find) {
    const chart = el('engine-chart');
    if (!chart.classList.contains('js-plotly-plot')) chart.innerHTML = '';
    Plotly.react(chart, traces, layout, {responsive: true, displaylogo: false, scrollZoom: true, modeBarButtonsToRemove: ['select2d', 'lasso2d'],
      toImageButtonOptions: {format: 'png', scale: 2, filename: 'WT-engine-' + list.map(d => d.entry.aircraft_id).join('-vs-')},
      modeBarButtonsToAdd: [{name: 'Download data (CSV)', icon: DATA_ICONS.csv, click: () => download('csv')},
                            {name: 'Download data (JSON)', icon: DATA_ICONS.json, click: () => download('json')}]});
    chart.removeAllListeners?.('plotly_click');
    chart.on('plotly_click', async event => {
      const p = event.points?.[0], meta = p?.data.meta; if (!meta) return;
      const d = list.find(item => item.entry.id === meta.entry), mode = d?.result.modes.find(m => m.key === meta.mode);
      const row = mode && await find(mode, p, d); if (row?.solved) inspect(d, mode, row);
    });
  }

  // SFC, in the game engine model's units (hp of 746 W, kgf of 9.81 N in TSFC, as its fuel laws). None of it depends
  // on altitude or speed (Leo, 2026-10-29; checked): pistons' BSFC is the game's piston fuel law over shaft power; jets'
  // and turboprops' TSFC (turboprops: turbine TSFC, the turbine scalar thrust their fuel law multiplies) and rockets'
  // fuel flow (kg/s, as FuelConsumptionOnWEP) are over every throttle setting. One panel each, side by side.
  const PANELS = {
    bsfc: {x: r => r.shaft_hp, y: r => r.bsfc, xTitle: 'Shaft power (hp)', yTitle: 'BSFC (kg/hp·h)',
      hover: label => `${label} %{y:.4f} kg/hp·h<br>%{x:,.0f} hp`},
    tsfc: {x: (r, top) => throttleReading(r.throttle_percent, top), y: r => r.tsfc, xTitle: 'Throttle (%)', yTitle: 'TSFC (kg/kgf·h)',
      hover: label => `${label} %{y:.4f} kg/kgf·h<br>throttle %{x:.2f}%`},
    rocket: {x: (r, top) => throttleReading(r.throttle_percent, top), y: r => r.fuel_kgs, xTitle: 'Throttle (%)', yTitle: 'Fuel flow (kg/s)',
      hover: () => 'Fuel flow %{y:.4f} kg/s<br>throttle %{x:.2f}%'}};
  function renderSfc(list) {
    const panels = {bsfc: [], tsfc: [], rocket: []};
    for (const d of list) for (const mode of d.result.modes) {
      // The server's curves (engine_performance.sfc_curves), one per distinct engine of each kind; engines that differ
      // get their numbers in the legend.
      const turboprop = aircraftOf(d.entry)?.propulsion === 'turboprop';
      // throttle_top: the curve's engine's reading at full lever (a server without it: the lever itself).
      for (const key of Object.keys(panels)) for (const curve of mode.sfc[key]) panels[key].push({d, mode, rows: curve.rows, top: curve.throttle_top || 110,
        ok: r => Number.isFinite(PANELS[key].y(r)), label: key === 'bsfc' ? 'BSFC' : turboprop ? 'Turbine TSFC' : 'TSFC',
        suffix: mode.sfc[key].length > 1 ? ` · engine ${curve.engines.map(i => i + 1).join('/')}` : ''});
    }
    const used = Object.keys(panels).filter(k => panels[k].length), gap = .08, width = (1 - gap * (used.length - 1)) / used.length, traces = [];
    const axisStyle = {gridcolor: 'rgba(240,240,250,.09)', zeroline: false, tickfont: {size: 12}, separatethousands: true};
    const title = text => ({text, standoff: 8, font: {size: 13}}), top = Math.max(...list.map(d => throttleTop(d.entry.aircraft_id, d.entry.version))), layout = {};
    used.forEach((key, n) => {
      const panel = PANELS[key], axis = n ? String(n + 1) : '';
      for (const {d, mode, rows, top, ok, label, suffix} of panels[key]) traces.push({type: 'scatter', mode: 'lines',
        x: rows.map(r => ok(r) ? panel.x(r, top) : null), y: rows.map(r => ok(r) ? panel.y(r) : null), xaxis: 'x' + axis, yaxis: 'y' + axis,
        name: entryName(d, true) + suffix, legendgroup: d.entry.id + suffix, showlegend: !traces.some(t => t.legendgroup === d.entry.id + suffix),
        meta: {entry: d.entry.id, mode: mode.key, rows}, line: {color: d.color, width: 2.2}, connectgaps: false, hoverlabel: {bordercolor: d.color},
        hovertemplate: `${panel.hover(label)}<extra>${escapeText(entryName(d, true) + suffix)}</extra>`});
      // Near zero shaft power the fuel law's 5% power floor sends BSFC up without bound: the first view stops at 2.5x the
      // BSFC at the highest power (zoom out or double-click for all of it).
      const ends = traces.filter(t => t.yaxis === 'y' + axis).map(t => t.y[t.y.findLastIndex(Number.isFinite)]);
      layout['xaxis' + axis] = {...axisStyle, title: title(panel.xTitle), domain: [n * (width + gap), n * (width + gap) + width],
        ...(n && {anchor: 'y' + axis}), ...(key === 'bsfc' ? {rangemode: 'tozero'} : {range: [0, top]})};
      layout['yaxis' + axis] = {...axisStyle, title: title(panel.yTitle), rangemode: 'tozero', ...(n && {anchor: 'x' + axis}),
        ...(key === 'bsfc' && {range: [0, 2.5 * Math.max(...ends)]})};
    });
    Object.assign(layout, {paper_bgcolor: '#000', plot_bgcolor: '#000', font: {family: 'WTSymbols, D-DIN, Bahnschrift, DIN Alternate, Segoe UI, sans-serif', color: '#b9b9c4', size: 12},
      margin: {l: 64, r: 22, t: Math.max(40, Math.ceil(list.length / 2) * 22), b: 54}, hovermode: 'closest',
      hoverlabel: {bgcolor: '#0c0c0f', bordercolor: 'rgba(240,240,250,.35)', font: {color: '#f4f4fc', size: 12}},
      legend: {orientation: 'h', x: 0, y: 1.02, yanchor: 'bottom', font: {size: 12}, bgcolor: 'rgba(0,0,0,0)', itemdoubleclick: false},
      uirevision: 'sfc', dragmode: 'pan', modebar: {bgcolor: 'rgba(0,0,0,0)', color: '#8a8a96', activecolor: '#f0f0fa'}});
    // The curves are the fuel laws, not solved states: a click opens no details.
    draw(list, traces, layout, (mode, p) => p.data.meta.rows[p.pointNumber]);
  }

  // ---- Details of a clicked point -------------------------------------------------------
  function inspect(d, mode, r) {
    const result = d.result, list = (values, digits, unit = '') => values?.length ? values.map(v => Number.isFinite(v) ? fmt(v, digits) + unit : '—').join(' / ') : null;
    const dl = rows => '<dl>' + rows.filter(([, v]) => v != null).map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('') + '</dl>';
    const section = (title, rows) => rows.some(([, v]) => v != null) ? `<section><h3>${title}</h3>${dl(rows)}</section>` : '';
    const prop = propeller(aircraftOf(d.entry));
    el('engine-inspector').hidden = false;
    el('engine-point-title').textContent = `${cleanName(result.name)} · ${mode.label} · ${fmt(r.altitude_m, 0)} m · ${fmt(r.speed_kmh, 0)} km/h`;
    if (mode.level) {
      const climb = Number.isFinite(r.climb_mps);
      el('engine-point').innerHTML = `<div class="point-grid">${section(climb ? 'CLIMB' : 'LEVEL FLIGHT', [
        ['SEP', fmt(r.ps_mps, 2) + ' m/s'], ['Climb rate', climb ? fmt(r.climb_mps, 2) + ' m/s' : null],
        ['Acceleration', climb && Number.isFinite(r.accel_mps2) ? fmt(r.accel_mps2, 2) + ' m/s²' : null],
        ['Pitch angle', climb ? fmt(result.climb_pitch_deg, 2) + '°' : null], ['Path angle', climb ? fmt(r.path_deg, 2) + '°' : null],
        ['Angle of attack', fmt(r.alpha_deg, 2) + '°']])}${section('FLIGHT', [
        ['Altitude', fmt(r.altitude_m, 0) + ' m'], ['True airspeed', fmt(r.speed_kmh, 0) + ' km/h'], ['IAS', fmt(r.ias_kmh, 0) + ' km/h'], ['Mach', fmt(r.mach, 3)]])}${section('ENGINE', [
        ['Throttle', mode.label], ['Thrust', fmt(r.thrust_kgf, 0) + ' kgf'], ['Power', Number.isFinite(r.power_hp) ? fmt(r.power_hp, 0) + ' hp' : null], ['RPM', list(r.rpm, 0)],
        ['Mass', fmt(result.mass_kg, 0) + ' kg']])}</div>`;
      return;
    }
    el('engine-point').innerHTML = `<div class="point-grid">${section('FLIGHT', [
      ['Altitude', fmt(r.altitude_m, 0) + ' m'], ['True airspeed', fmt(r.speed_kmh, 0) + ' km/h'], ['IAS', fmt(r.ias_kmh, 0) + ' km/h'], ['Mach', fmt(r.mach, 3)]])}${section('ENGINE', [
      ['Throttle', mode.label], ['Thrust', fmt(r.thrust_kgf, 0) + ' kgf'],
      ['Power', prop ? list(r.engine_power_hp, 0, ' hp') : null], ['Mass', fmt(result.mass_kg, 0) + ' kg'],
      ['Power/weight', Number.isFinite(r.power_hp) ? fmt(r.power_hp / result.mass_kg, 3) + ' hp/kg' : null], ['Thrust/weight', fmt(r.thrust_kgf / result.mass_kg, 3)],
      ['BSFC', Number.isFinite(r.bsfc) ? `${fmt(r.bsfc, 4)} kg/hp·h at ${fmt(r.piston_power_hp, 1)} hp` : null],
      [aircraftOf(d.entry)?.propulsion === 'turboprop' ? 'Turbine TSFC' : 'TSFC', Number.isFinite(r.tsfc) ? `${fmt(r.tsfc, 4)} kg/kgf·h at ${fmt(r.turbine_thrust_kgf, 1)} kgf` : null],
      ['Fuel flow', Number.isFinite(r.fuel_kgh) ? fmt(r.fuel_kgh, 0) + ' kg/h' + (r.engine_fuel_kgh?.length > 1 ? ` (${list(r.engine_fuel_kgh, 0)})` : '') : null],
      ['RPM', list(r.rpm, 0)], ['RPM limit', list(result.rpm_limit, 0)],
      ['Manifold pressure', list(r.manifold_ata, 3, ' ata')], ['Supercharger gear', result.stages.some(n => n > 1) ? r.gear.join(' / ') : null],
      ['Mixture for full power', r.mixture_rich_percent?.some(Number.isFinite) ? r.mixture_rich_percent.map((v, i) => !Number.isFinite(v) ? 'no lever' :
        `${fmt(r.mixture_lean_percent[i], 0)}–${fmt(v, 0)}%` + (Number.isFinite(r.mixture_upper_rich_percent?.[i]) ? ` and ${fmt(r.mixture_upper_lean_percent[i], 0)}–${fmt(r.mixture_upper_rich_percent[i], 0)}%` : '')).join(' / ') : null],
      ['Power at 100% mixture', r.mixture_power_percent?.some(Number.isFinite) ? list(r.mixture_power_percent, 1, '%') : null]])}${prop ? section('PROPELLER', [
      ['Efficiency', Number.isFinite(r.efficiency) ? fmt(r.efficiency, 1) + '%' : null],
      ['Blade angle', r.pitch_deg.map((v, i) => fmt(v, 2) + '°' + (Number.isFinite(r.pitch_percent?.[i]) ? ' / ' + fmt(r.pitch_percent[i], 0) + '%' : '')).join(' · ')],
      ['Propeller control', d.entry.pitch === 'auto' ? 'Automatic' : d.entry.pitch + '% manual'],
      ['Governor', r.governor?.length ? r.governor.map(g => GOVERNOR[g] || g).join(' / ') : null],
      ['Tip Mach', list(r.tip_mach, 3)]]) : ''}</div>`;
  }

  // ---- Downloads ------------------------------------------------------------------------
  function download(kind) {
    const list = displayed(); if (!list.length) return;
    const join = v => Array.isArray(v) ? v.map(x => Number.isFinite(x) ? +x.toFixed(4) : x ?? '').join('/') : Number.isFinite(v) ? +v.toFixed(4) : v ?? '';
    const columns = ['altitude_m', 'speed_kmh', 'ias_kmh', 'mach', 'ps_mps', 'alpha_deg', 'thrust_kgf', 'power_hp', 'engine_power_hp', 'efficiency', 'fuel_kgh', 'engine_fuel_kgh', 'piston_power_hp', 'bsfc', 'turbine_thrust_kgf', 'tsfc', 'rpm', 'pitch_deg', 'pitch_percent', 'manifold_ata', 'gear', 'governor', 'tip_mach', 'mixture_lean_percent', 'mixture_rich_percent', 'mixture_power_percent', 'mixture_upper_lean_percent', 'mixture_upper_rich_percent', 'path_deg', 'climb_mps', 'accel_mps2'];
    // SFC curves: one row per point of each engine's curve.
    const sfcColumns = ['engines', 'shaft_hp', 'bsfc', 'throttle_percent', 'tsfc', 'fuel_kgs'];
    const text = kind === 'json' ? JSON.stringify(list.map(d => ({entry: d.index + 1, propeller_pitch: d.entry.pitch, ...d.result})), null, 1) : shown.axis === 'sfc' ?
      [['entry', 'aircraft', 'curve', ...sfcColumns].join(','), ...list.flatMap(d => d.result.modes.flatMap(m => Object.entries(m.sfc).flatMap(([curve, items]) => items.flatMap(c =>
        c.rows.map(r => [d.index + 1, d.result.aircraft_id, curve, ...sfcColumns.map(k => join(k === 'engines' ? c.engines.map(i => i + 1) : r[k]))].join(','))))))].join('\n') :
      [['entry', 'aircraft', 'propeller_pitch', 'throttle', 'sweep', ...columns].join(','), ...list.flatMap(d => d.result.modes.flatMap(m => ['altitude', 'speed'].filter(sweep => m[sweep]).flatMap(sweep =>
        m[sweep].filter(r => r.solved).map(r => [d.index + 1, d.result.aircraft_id, d.entry.pitch, m.label, sweep, ...columns.map(c => join(r[c]))].join(',')))))].join('\n');
    const link = document.createElement('a');
    link.href = URL.createObjectURL(new Blob([text], {type: kind === 'json' ? 'application/json' : 'text/csv'}));
    link.download = `WT-engine-${list.map(d => d.result.aircraft_id).join('-vs-')}.${kind}`;
    link.click(); setTimeout(() => URL.revokeObjectURL(link.href), 1000);
  }

  // The catalog arrives with the EM page's start; the list fills once it is there.
  function whenReady() { if (catalog()) populate(); else setTimeout(whenReady, 300); }
  document.addEventListener('game-versions-ready', () => { if (catalog()) populate(); });
  document.addEventListener('tool-tab-leave', event => {
    if (event.detail === 'engine' && catalog())
      sidebarRows.aircraft = entries.map(({id, aircraft_id, version}) => ({id, aircraft_id, ...(version ? {version} : {})}));
  });
  document.addEventListener('tool-tab-change', event => {
    if (event.detail !== 'engine') return;
    if (sidebarRows.aircraft && catalog()) {
      const previous = new Map(entries.map(e => [e.id, e]));
      entries = sidebarRows.aircraft.map(row => {
        const old = previous.get(row.id);
        if (old && old.version === row.version) return old;
        const entry = {...FRESH, ...old, ...row, version: row.version,
          throttle: old?.throttle ?? full(row.aircraft_id, row.version),
          c: massSettings(row.aircraft_id, old?.c, row.version)};
        settlePitch(entry);
        return entry;
      });
      if (!entries.some(e => e.id === editing)) editing = null;
      renderEntries(); filter(); updateForm(); render();
    }
    requestAnimationFrame(() => { if (el('engine-chart').data) Plotly.Plots.resize(el('engine-chart')); });
  });
  new ResizeObserver(() => { if (!root.hidden && el('engine-chart').data) Plotly.Plots.resize(el('engine-chart')); }).observe(el('engine-chart'));
  axisControls(); updateForm(); whenReady();
})();
