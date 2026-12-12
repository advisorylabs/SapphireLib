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
    // what a zoomed view centers on (frame())
    cameraAt: null,
  };
  // while a point is dragged the view holds still, or it would chase the point it's moving
  let heldCamera = null;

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
    // 96671H's goal aligner: a 5in semicircle in the middle of the front (user, 2026-12-08). The
    // Robot tab changes it, and remembers what it's set to
    Object.assign(options.world, { alignerWidthIn: 5, alignerDepthIn: 2.5 });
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
    segmented($('zoom-seg'), (value) => { view.zoom = +value; });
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
    preview = { plannedS: routine.plannedS, end: routine.end, halfTurns: 0 };
    sim.runRoutine(Object.assign({}, routine, { *run(robot) { yield* runSteps(robot, routine); } }));
    if (!playing) setPlaying(true);
  }

  /**
   * pathview.js's routineSteps(), driven as the C++ Copy C++ writes would drive them: auton.js for
   * the motions, macros.js for the lift and claw, routines.js's scoreOnGoal(). The half-turn motor
   * isn't simulated: its turns are only counted.
   */
  function* runSteps(robot, routine) {
    const a = SIM.auton.create(robot);
    const m = SIM.macros.create(robot, a, { field: SIM.field.override(robot.world.settings.fieldSizeIn) });
    robot.drivetrain.setAxisModels(routine.models);
    // as main.cpp's autonomous() does ahead of the routine
    yield* m.grabPreload();
    // a loop: back to its loopStart until it's been round count times; i counts the times
    const steps = routine.steps;
    let loop = null;
    for (let s = 0; s < steps.length; ++s) {
      const step = steps[s];
      switch (step.op) {
        case 'loopStart': loop = { at: s, i: 0, count: step.count }; break;
        case 'loopEnd':
          if (loop && ++loop.i < loop.count) s = loop.at;
          else loop = null;
          break;
        case 'setPose': a.setPose(step.xIn, step.yIn, step.headingDeg); break;
        case 'claw': m.setClawClosed(step.closed); break;
        case 'autoClaw': m.setAutoClaw(step.on); break;
        case 'lift': m.setLiftLevel(m.Goal[step.goal], step.level + (loop && step.perLoop ? loop.i * step.perLoop : 0)); break;
        case 'liftOnGrab': {
          // one for the next time round: none after the last
          const round = loop ? loop.i + (step.nextLoop ? 1 : 0) : 0;
          if (step.nextLoop && !(loop && round < loop.count)) break;
          m.liftOnGrab(m.Goal[step.goal], step.level + (step.perLoop ? round * step.perLoop : 0), step.clearIn);
          break;
        }
        case 'halfTurn': preview.halfTurns += step.count; break;
        case 'follow': {
          const sections = routine.legs[step.leg];
          const config = Object.assign(step.chain ? { chain: true } : {}, step.stallMs ? { stallMs: step.stallMs } : {},
            step.chainErrorIn ? { chainErrorIn: step.chainErrorIn } : {}, step.fromRobotIn ? { startFromRobotIn: step.fromRobotIn } : {});
          if (step.async) a.runAsync(function* () { yield* a.followTrajectory(sections, config); });
          else yield* a.followTrajectory(sections, config);
          break;
        }
        case 'wait': yield* a.delay(step.ms); break;
        case 'waitPoint': if (!(yield* a.waitUntilWaypoint(step.local))) return; break;
        case 'waitMotion': yield* a.waitForMotion(); break;
        case 'turn': yield* a.turnTo(step.headingDeg, { chain: !!step.chain, minVolts: step.minVolts || 0 }); break;
        case 'waitLift': yield* m.waitForLift(step.timeoutMs); break;
        case 'grab': m.grabNow(); break;
        case 'score': yield* SIM.routines.scoreOnGoal(a, m, step.extraDipDeg || 0, !step.hold); break;
        default: break;
      }
    }
  }

  /** How the preview went: its time against the plan's, and how far from the plan's end it stopped. */
  function showResult() {
    const r = sim.programResult;
    sim.programResult = null;
    if (!preview) return;
    const truth = sim.world.truth;
    const offIn = Math.hypot(truth.xIn - preview.end.xIn, truth.yIn - preview.end.yIn);
    const offDeg = Math.abs(L.wrapDegrees180(truth.headingDeg - preview.end.headingDeg));
    let text = `Done at ${fmt(r.atMs / 1000, 2)} s (planned ${fmt(preview.plannedS, 2)} s of driving): ` +
      `stopped ${fmt(offIn, 2)} in and ${fmt(offDeg, 1)}° from the plan's end.`;
    const macros = sim.robot.macros;
    if (macros) {
      const scored = macros.scored();
      if (scored.length) text += ` Scored ${scored.map((p) => `L${p.level} on the ${p.goal}`).join(', ')}.`;
      text += macros.clawClosed() ? ' The claw ended shut' + (macros.pinInClaw() ? ', on a Pin' : ', empty') : ' The claw ended open';
      text += `, the lift at ${fmt(macros.status().liftDeg, 0)}°.`;
    }
    if (preview.halfTurns) text += ` ${preview.halfTurns} half turn${preview.halfTurns > 1 ? 's' : ''} (not simulated).`;
    pathview.showRunResult(text);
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
      const camera = view.cameraAt;
      editing = pathview.pointerDown(px, py, event);
      if (editing) {
        heldCamera = camera;
        canvas.setPointerCapture(event.pointerId);
      }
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
      heldCamera = null;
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
    // a running route shows the robot and the field, with the plan only as a faint line (render.js)
    view.pathEditor.running = !!sim.program;
    // zoomed: on the robot while a run plays, else the selected point (the first if none is)
    const first = view.pathEditor.doc.waypoints[0];
    view.cameraAt = heldCamera || (sim.program ? null : view.pathEditor.selectedPose || (first && { xIn: first.xIn, yIn: first.yIn }));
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

  // sim(): the running Simulation, for poking at from the console
  root.SIM.planner = { start, sim: () => sim };
})();
