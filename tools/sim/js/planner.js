/*
 * SapphireLib simulator: planner.js
 *
 * The path planner page (planner.html): the field with the path being
 * planned on it, pathview.js's panels, the chassis and models the plan is
 * for, and a preview that drives the path in the simulator. Nothing of the
 * localizer is drawn here; index.html (app.js) is the localization
 * simulator.
 *
 * Browser only: window.SIM.planner.
 *
 * Team 96671H: Hitmen
 */
(function () {
  'use strict';

  const root = typeof self !== 'undefined' ? self : this;
  const SIM = root.SIM;
  const L = SIM.mcl;
  const S = SIM.sim;
  const M = root.SA.model;
  const TF = root.SA.tunefile;
  const { TANK_TOUR } = SIM.routines;

  const kTickMs = S.kTickMs;
  const kMaxTicksPerFrame = 400;

  let options;
  let sim;
  let renderer;
  let pathview;
  let playing = true;
  let speed = 1;
  let accumulatorMs = 0;
  let lastFrameMs = null;
  let lastDomMs = 0;
  // the TUNE.CFG opened on the Robot tab, for "TUNE.CFG's" models
  let tuneProfile = null;
  // the running preview: its planned time and end, for how it went
  let preview = null;

  // only the field, the path, the robot and its trail: none of the localizer
  const view = {
    particles: false, weightColor: false, weightSize: false, ellipse: false,
    beams: false, expected: false,
    raw: false, corrected: false, estimate: false, correctionArrow: false, trails: true, target: false,
    mounts: false, grid: true, tape: true, fieldElements: true, objects: true,
    zoom: 1,
    hover: null,
    pathEditor: null,
  };

  const $ = (id) => document.getElementById(id);

  function el(tag, attrs = {}, children = []) {
    const node = document.createElement(tag);
    for (const [key, value] of Object.entries(attrs)) {
      if (key === 'text') node.textContent = value;
      else if (key === 'html') node.innerHTML = value;
      else if (key.startsWith('on')) node.addEventListener(key.slice(2), value);
      else if (value === true) node.setAttribute(key, '');
      else if (value !== false && value != null) node.setAttribute(key, value);
    }
    for (const child of [].concat(children)) {
      if (child == null) continue;
      node.append(child.nodeType ? child : document.createTextNode(child));
    }
    return node;
  }

  function fmt(value, digits = 1) {
    return Number.isFinite(value) ? value.toFixed(digits) : '–';
  }

  function segmented(container, onChange) {
    container.addEventListener('click', (event) => {
      const button = event.target.closest('button[data-value]');
      if (!button) return;
      for (const b of container.querySelectorAll('button')) b.setAttribute('aria-pressed', String(b === button));
      onChange(button.dataset.value);
    });
  }

  function setSegment(container, value) {
    for (const b of container.querySelectorAll('button')) b.setAttribute('aria-pressed', String(b.dataset.value === value));
  }

  // --- setup ---------------------------------------------------------------------------

  function start() {
    options = S.defaultOptions();
    renderer = new SIM.render.FieldRenderer($('field'));
    sim = new S.Simulation(options);
    buildTabs();
    buildTransport();
    buildRobot();
    pathview = SIM.pathview.build({
      $, el, fmt, segmented, setSegment,
      slt: root.SA.slt,
      options,
      renderer,
      // the robot's a tank: a chain it drives facing along
      defaultChain: TANK_TOUR,
      tuneModels,
      openTune,
      pathShown,
      runPath,
    });
    pathview.setActive(true);
    bindField();
    bindKeyboard();

    new ResizeObserver(() => renderer.resize()).observe($('field-wrap'));
    renderer.resize();
    scheduleFrame();
  }

  function buildTabs() {
    const tabs = $('tabs');
    tabs.addEventListener('click', (event) => {
      const button = event.target.closest('button[data-tab]');
      if (!button) return;
      for (const b of tabs.querySelectorAll('button')) b.setAttribute('aria-selected', String(b === button));
      for (const body of document.querySelectorAll('.tab-body')) body.hidden = body.dataset.body !== button.dataset.tab;
    });
  }

  function buildTransport() {
    $('play-btn').addEventListener('click', () => setPlaying(!playing));
    $('speed-select').addEventListener('change', (event) => { speed = +event.target.value; });
    $('theme-btn').addEventListener('click', () => {
      const docEl = document.documentElement;
      const dark = docEl.dataset.theme ? docEl.dataset.theme === 'dark'
        : window.matchMedia('(prefers-color-scheme: dark)').matches;
      docEl.dataset.theme = dark ? 'light' : 'dark';
      renderer.refreshColors();
    });
    window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => renderer.refreshColors());
    $('help-btn').addEventListener('click', () => toggleHelp());
  }

  function setPlaying(value) {
    playing = value;
    $('play-btn').textContent = playing ? 'Pause' : 'Play';
  }

  function toggleHelp(open = $('help').hidden) {
    $('help').hidden = !open;
    $('help-btn').setAttribute('aria-expanded', String(open));
  }

  // --- Robot tab: the chassis and its models -------------------------------------------------------

  function buildRobot() {
    segmented($('drive-seg'), (value) => {
      options.world.drive = value;
      // the sections' Leads with is a tank's: drawn again, enabled or not
      pathview.setActive(true);
    });
    setSegment($('drive-seg'), options.world.drive === 'holonomic' ? 'holonomic' : 'tank');
    const grid = $('model-grid');
    grid.append(el('span'), el('span', { class: 'h', text: 'kS (V)' }),
      el('span', { class: 'h', text: 'kV (V·s/u)', title: 'volts per unit/s: inches, or degrees for Turn' }),
      el('span', { class: 'h', text: 'kA (V·s²/u)', title: 'volts per unit/s²: inches, or degrees for Turn' }));
    for (const [axis, label] of [['forward', 'Forward'], ['strafe', 'Strafe (holonomic)'], ['turn', 'Turn']]) {
      grid.append(el('span', { text: label }));
      for (const term of ['kS', 'kV', 'kA']) {
        const input = el('input', { type: 'number', step: 'any', value: options.world.models[axis][term] });
        input.addEventListener('change', () => {
          const value = +input.value;
          if (!Number.isFinite(value) || value < 0) return;
          options.world.models[axis][term] = value;
          // the preview's chassis too: PlantSim reads its model every step
          const m = options.world.models[axis];
          sim.world.plants[axis].model = M.mechanismModel(M.feedforward(m.kS, m.kV, m.kA));
          pathview.modelsChanged();
        });
        grid.append(input);
      }
    }
  }

  /** The open TUNE.CFG's axis models, as the planner takes them, or null. */
  function tuneModels() {
    const m = tuneProfile && tuneProfile.models;
    if (!m || !m.fwd || !m.turn) return null;
    return { forward: { ...m.fwd }, strafe: m.strafe ? { ...m.strafe } : { kS: 0, kV: 0, kA: 0 }, turn: { ...m.turn } };
  }

  /** A TUNE.CFG dropped or opened with the logs: { ok, text } for under the drop. */
  function openTune(text, name) {
    const parsed = TF.parse(text);
    if (!parsed.ok) return { ok: false, text: `${name}: line ${parsed.errorLine}: ${parsed.error} (the robot would reject it too)` };
    const before = tuneProfile;
    tuneProfile = parsed.profile;
    if (!tuneModels()) {
      tuneProfile = before;
      return { ok: false, text: `${name} has no model.fwd and model.turn lines to plan with.` };
    }
    return { ok: true, text: `Planning with ${name}'s models.` };
  }

  // --- the preview -------------------------------------------------------------------------

  /** A path shown whole: with no preview running, the robot waits at its start. */
  function pathShown(doc) {
    if (sim.program || !doc.waypoints.length) return;
    const first = doc.waypoints[0];
    sim.reset({ xIn: first.xIn, yIn: first.yIn, headingDeg: first.headingDeg || 0 },
      { drive: options.world.drive === 'holonomic' ? 'holonomic' : 'tank' });
  }

  function runPath(routine) {
    preview = { plannedS: routine.plannedS, end: routine.end };
    sim.runRoutine(routine);
    if (!playing) setPlaying(true);
  }

  /** How the preview went: its time against the plan's, and how far from the plan's end it stopped. */
  function showResult() {
    const r = sim.programResult;
    sim.programResult = null;
    if (!preview) return;
    const truth = sim.world.truth;
    const offIn = Math.hypot(truth.xIn - preview.end.xIn, truth.yIn - preview.end.yIn);
    const offDeg = Math.abs(L.wrapDegrees180(truth.headingDeg - preview.end.headingDeg));
    pathview.showRunResult(`Done at ${fmt(r.atMs / 1000, 2)} s (planned ${fmt(preview.plannedS, 2)} s): ` +
      `stopped ${fmt(offIn, 2)} in and ${fmt(offDeg, 1)}° from the plan's end.`);
    preview = null;
  }

  // --- the field and keys -----------------------------------------------------------------------

  function bindField() {
    const canvas = $('field');
    const at = (event) => {
      const rect = canvas.getBoundingClientRect();
      return [event.clientX - rect.left, event.clientY - rect.top];
    };
    let editing = false;
    canvas.addEventListener('contextmenu', (event) => event.preventDefault());
    canvas.addEventListener('pointerdown', (event) => {
      const [px, py] = at(event);
      editing = pathview.pointerDown(px, py, event);
      if (editing) canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener('pointerleave', () => { view.hover = null; });
    canvas.addEventListener('pointermove', (event) => {
      const [px, py] = at(event);
      view.hover = renderer.toField(px, py);
      canvas.style.cursor = pathview.pointerMove(px, py, event);
    });
    const end = () => {
      if (!editing) return;
      editing = false;
      pathview.pointerUp();
    };
    canvas.addEventListener('pointerup', end);
    canvas.addEventListener('pointercancel', end);
  }

  function bindKeyboard() {
    const typing = (event) => /^(INPUT|SELECT|TEXTAREA)$/.test(event.target.tagName) && event.target.type !== 'checkbox';
    window.addEventListener('keydown', (event) => {
      if (typing(event)) return;
      const key = event.key.toLowerCase();
      if (key === ' ') {
        event.preventDefault();
        setPlaying(!playing);
      } else if (key === '?') {
        toggleHelp();
      } else if (key === 'escape') {
        toggleHelp(false);
      } else if (key === 'delete' || key === 'backspace') {
        if (pathview.deleteSelected()) event.preventDefault();
      }
    });
  }

  // --- the loop ---------------------------------------------------------------------------

  function frame(nowMs) {
    const elapsed = lastFrameMs === null ? 0 : Math.min(100, nowMs - lastFrameMs);
    lastFrameMs = nowMs;
    if (playing && sim.program) {
      accumulatorMs += elapsed * speed;
      let ticks = 0;
      while (accumulatorMs >= kTickMs && ticks < kMaxTicksPerFrame && sim.program) {
        sim.tick();
        accumulatorMs -= kTickMs;
        ticks++;
        if (sim.programResult) showResult();
      }
      if (ticks === kMaxTicksPerFrame || !sim.program) accumulatorMs = 0;
    }
    view.pathEditor = pathview.editorView();
    renderer.draw(sim, view);
    if (nowMs - lastDomMs > 120) {
      $('clock').textContent = `${fmt(sim.world.timeMs / 1000, 1)}s`;
      lastDomMs = nowMs;
    }
    scheduleFrame();
  }

  // requestAnimationFrame, with a timer behind it for pages it's starved in (some embedded
  // views never fire it). The token lets whichever fires first run the frame and cancels the other
  let frameToken = 0;

  function scheduleFrame() {
    const token = ++frameToken;
    requestAnimationFrame((nowMs) => {
      if (token === frameToken) frame(nowMs);
    });
    setTimeout(() => {
      if (token === frameToken) frame(performance.now());
    }, 50);
  }

  root.SIM.planner = { start };
})();
