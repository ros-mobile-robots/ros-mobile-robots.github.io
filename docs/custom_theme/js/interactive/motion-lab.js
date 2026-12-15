// "Three views of one drive": the interactive figure on the Simulation Test page.
// The markup, its texts and its numbers (robots, commands, the checks with their texts, the
// model's limits, the examples and the drawing's sizes) come from includes/motion-lab.html, which
// scripts/figures/motion_lab_figures.py writes. This file adds the behavior. The figure shows its
// static version until the first drawing here has succeeded.
//
import { computeDriveViews, relativeMotion, motionQuantityValue, predictChecks, withinCheckTolerance } from './diffdrive.js';

const SVG_NS = 'http://www.w3.org/2000/svg';
const MILLISECONDS_PER_SECOND = 1000;
// A tap lasts less than TAP_MAX_MS and stays within TAP_SLOP_PX of its starting point. Two taps
// reset the slider when their releases are less than DOUBLE_TAP_MS apart and less than
// DOUBLE_TAP_DISTANCE_PX apart on screen.
const DOUBLE_TAP_MS = 350;
const TAP_MAX_MS = 300;
const TAP_SLOP_PX = 10;
const DOUBLE_TAP_DISTANCE_PX = 30;
// The Enlarge button shows from this window width on. bindEnlargedView() alone shows and hides it
const WIDE_MIN_EM = 60;

function svgElement(name, attributes = {}, text) {
  const element = document.createElementNS(SVG_NS, name);
  for (const [key, value] of Object.entries(attributes)) element.setAttribute(key, value);
  if (text !== undefined) element.textContent = text;
  return element;
}

// --- Drawing ---------------------------------------------------------------------------------
// The drawing is in screen pixels: the figure draws it again when its width changes, so lines and
// symbols keep their size on a phone. `sizes` are the drawing's sizes from the include's data:
// lengths on the ground in m, on the screen in px.

/** The point (m) on the ground of a point given in the frame of a robot at a pose. */
function robotPointOnGround(pose, forward, left) {
  const cos = Math.cos(pose.theta), sin = Math.sin(pose.theta);
  return { x: pose.x + forward * cos - left * sin, y: pose.y + forward * sin + left * cos };
}

/**
 * How far (m) the drawing reaches beyond the paths' poses: the wheels' outer edges of both
 * outlines, the robot's arrow, the command's line and base_footprint behind the axle, with the
 * margin.
 */
function outlineReachMetres(inputs, sizes) {
  const outerEdge = Math.max(...[inputs.wheels, inputs.configured].map(
    (wheels) => wheels.separation / 2 + wheels.wheelWidth / 2));
  const front = Math.max(inputs.wheels.radius, sizes.nose + sizes.headLength, sizes.commandHeading,
    inputs.frameOffset);
  return Math.max(outerEdge, front) + sizes.margin;
}

/**
 * The scale that fits every pose of the samples into a drawing of this width, with the reach.
 * The ground's x axis (the robot's forward at the start) points to the right, its y axis up.
 */
function drawingScale(width, samples, reach, sizes) {
  const poses = samples.flatMap((sample) => [sample.command, sample.odometry, sample.axle, sample.frame]);
  const xs = poses.map((pose) => pose.x), ys = poses.map((pose) => pose.y);
  const left = Math.min(...xs) - reach, right = Math.max(...xs) + reach;
  const bottom = Math.min(...ys) - reach, top = Math.max(...ys) + reach;
  const height = Math.round(width * sizes.aspect);
  const pixelsPerMetre = Math.min((width - 2 * sizes.paddingPx) / (right - left),
    (height - 2 * sizes.paddingPx) / (top - bottom));
  const centerX = (left + right) / 2, centerY = (bottom + top) / 2;
  // A point on the ground (m) as the drawing's point (px): x to the right and y down
  const toPixels = (point) => ({
    x: width / 2 + (point.x - centerX) * pixelsPerMetre,
    y: height / 2 - (point.y - centerY) * pixelsPerMetre,
  });
  return { width, height, centerX, centerY, pixelsPerMetre, toPixels };
}

/** The grid's spacing (m): the smallest step whose lines lie far enough apart. */
function gridStep(scale, sizes) {
  return sizes.gridSteps.find((step) => step * scale.pixelsPerMetre >= sizes.gridSpacingPx)
    ?? sizes.gridSteps.at(-1);
}

/** The grid: lines at the multiples of the step across the whole drawing. */
function gridGroup(scale, step) {
  const grid = svgElement('g', { class: 'ix-grid' });
  const halfWidth = scale.width / 2 / scale.pixelsPerMetre, halfHeight = scale.height / 2 / scale.pixelsPerMetre;
  for (let index = Math.ceil((scale.centerX - halfWidth) / step); index * step < scale.centerX + halfWidth; index++) {
    const { x } = scale.toPixels({ x: index * step, y: 0 });
    grid.append(svgElement('line', { x1: x, y1: 0, x2: x, y2: scale.height }));
  }
  for (let index = Math.ceil((scale.centerY - halfHeight) / step); index * step < scale.centerY + halfHeight; index++) {
    const { y } = scale.toPixels({ x: 0, y: index * step });
    grid.append(svgElement('line', { x1: 0, y1: y, x2: scale.width, y2: y }));
  }
  return grid;
}

/** Points of the drawing as an SVG points attribute, to a tenth of a pixel. */
const pointsAttribute = (points) => points.map((point) => `${point.x.toFixed(1)},${point.y.toFixed(1)}`).join(' ');

/** A view's path through its poses, or null before the path has two poses. */
function pathPolyline(scale, poses, cssClass) {
  if (poses.length < 2) return null;
  return svgElement('polyline', { class: `ix-path ${cssClass}`, points: pointsAttribute(poses.map(scale.toPixels)) });
}

/** A robot from above at a pose of its axle's midpoint: two wheels, the axle and an arrow to its front. */
function robotOutlineGroup(scale, pose, wheels, cssClass, title, sizes) {
  // Map robot-frame metres to drawing pixels
  const robotPointInPixels = (forward, left) => scale.toPixels(robotPointOnGround(pose, forward, left));
  const group = svgElement('g', { class: `ix-robot ${cssClass}` });
  group.append(svgElement('title', {}, title));
  for (const side of [1, -1]) {
    const middle = side * wheels.separation / 2, halfWidth = wheels.wheelWidth / 2;
    const corners = [
      robotPointInPixels(wheels.radius, middle + halfWidth), robotPointInPixels(wheels.radius, middle - halfWidth),
      robotPointInPixels(-wheels.radius, middle - halfWidth), robotPointInPixels(-wheels.radius, middle + halfWidth),
    ];
    group.append(svgElement('polygon', { class: 'ix-wheel', points: pointsAttribute(corners) }));
  }
  const leftEnd = robotPointInPixels(0, wheels.separation / 2), rightEnd = robotPointInPixels(0, -wheels.separation / 2);
  group.append(svgElement('line', { x1: leftEnd.x, y1: leftEnd.y, x2: rightEnd.x, y2: rightEnd.y }));
  const middle = robotPointInPixels(0, 0), nose = robotPointInPixels(sizes.nose, 0);
  group.append(svgElement('line', { x1: middle.x, y1: middle.y, x2: nose.x, y2: nose.y }));
  const head = [
    robotPointInPixels(sizes.nose + sizes.headLength, 0),
    robotPointInPixels(sizes.nose, sizes.headHalfWidth), robotPointInPixels(sizes.nose, -sizes.headHalfWidth),
  ];
  group.append(svgElement('polygon', { class: 'ix-head', points: pointsAttribute(head) }));
  return group;
}

/** The model's markers: a dot at base_footprint, and with an offset the axle's midpoint joined to it. */
function appendTruePoseMarkers(group, scale, axle, frameOffset, sizes) {
  const frame = scale.toPixels(robotPointOnGround(axle, -frameOffset, 0));
  if (frameOffset > 0) {
    const middle = scale.toPixels(axle);
    group.append(svgElement('line', { class: 'ix-link', x1: middle.x, y1: middle.y, x2: frame.x, y2: frame.y }));
    const half = sizes.diamondHalfPx;
    const diamond = svgElement('polygon', { class: 'ix-diamond', points: pointsAttribute([
      { x: middle.x, y: middle.y - half }, { x: middle.x + half, y: middle.y },
      { x: middle.x, y: middle.y + half }, { x: middle.x - half, y: middle.y },
    ]) });
    diamond.append(svgElement('title', {}, 'The axle’s midpoint'));
    group.append(diamond);
  }
  const frameDot = svgElement('circle', { class: 'ix-dot', cx: frame.x, cy: frame.y, r: sizes.dotRadiusPx });
  frameDot.append(svgElement('title', {}, 'base_footprint, true'));
  group.append(frameDot);
}

/** The odometry's marker: a ring at its base_footprint. */
function appendOdometryMarker(group, scale, pose, sizes) {
  const ring = scale.toPixels(pose);
  group.append(svgElement('circle', { class: 'ix-ring', cx: ring.x, cy: ring.y, r: sizes.ringRadiusPx }));
}

/** The command's end: a cross where the command alone puts the robot, with a line in its heading. */
function commandMarkerGroup(scale, pose, sizes) {
  const cross = scale.toPixels(pose);
  const heading = scale.toPixels(robotPointOnGround(pose, sizes.commandHeading, 0));
  const half = sizes.crossHalfPx;
  const group = svgElement('g', { class: 'ix-robot ix-command' });
  group.append(svgElement('title', {}, 'Command'));
  group.append(svgElement('line', { x1: cross.x, y1: cross.y, x2: heading.x, y2: heading.y }));
  group.append(svgElement('path', {
    class: 'ix-cross', d: `M${cross.x - half},${cross.y - half} l${2 * half},${2 * half} m0,${-2 * half} l${-2 * half},${2 * half}`,
  }));
  return group;
}

/** Draw the paths and the robots on the grid for this drive and width. */
function drawSample(svg, grid, scale, drive, shownIndex, sizes) {
  const { inputs, samples } = drive;
  const shownSamples = samples.slice(0, shownIndex + 1), shownSample = samples[shownIndex];
  svg.replaceChildren(grid);
  const paths = [
    { view: 'frame', cssClass: 'ix-model' },
    { view: 'odometry', cssClass: 'ix-odometry' },
    { view: 'command', cssClass: 'ix-command' },
  ];
  if (inputs.frameOffset > 0) paths.push({ view: 'axle', cssClass: 'ix-axle' });
  for (const { view, cssClass } of paths) {
    const path = pathPolyline(scale, shownSamples.map((sample) => sample[view]), cssClass);
    if (path) svg.append(path);
  }
  svg.append(robotOutlineGroup(scale, samples[0].axle, inputs.wheels, 'ix-start', 'The robot at the start', sizes));
  const truePose = robotOutlineGroup(scale, shownSample.axle, inputs.wheels, 'ix-model',
    'True pose, in this figure’s model', sizes);
  appendTruePoseMarkers(truePose, scale, shownSample.axle, inputs.frameOffset, sizes);
  svg.append(truePose);
  const odometry = robotOutlineGroup(scale, shownSample.odometry, inputs.configured, 'ix-odometry',
    'Odometry: the controller’s geometry at the pose that it computes', sizes);
  appendOdometryMarker(odometry, scale, shownSample.odometry, sizes);
  svg.append(odometry);
  svg.append(commandMarkerGroup(scale, shownSample.command, sizes));
}

// --- Resetting one slider --------------------------------------------------------------------

/**
 * Bind the gestures that set one slider back to the robot's value: a double click, and on a touch
 * screen a double tap. resetSlider(input) does the reset.
 *
 * A tap is a short touch that hardly moves: two quick drags are no double tap, and any other press
 * in between starts over. Mice and pens use the browser's double click only. The presses' history
 * belongs to these sliders, so each figure has its own.
 */
function bindSliderResets(inputs, resetSlider) {
  let press = null, lastTap = null;
  const isPrimaryTouch = (event) => event.pointerType === 'touch' && event.isPrimary;

  /** The tap that a release on a slider completes, or null if the press was no tap. */
  function tapFromRelease(event, input) {
    const isTap = press && press.input === input && press.id === event.pointerId && !press.moved
      && isPrimaryTouch(event) && event.timeStamp - press.time < TAP_MAX_MS
      && Math.hypot(event.clientX - press.x, event.clientY - press.y) <= TAP_SLOP_PX;
    return isTap ? { input, x: event.clientX, y: event.clientY, time: event.timeStamp } : null;
  }

  /** Whether a tap follows the tap before it on the same slider, soon enough and close enough. */
  function isSecondTap(tap) {
    return Boolean(tap && lastTap && lastTap.input === tap.input && tap.time - lastTap.time < DOUBLE_TAP_MS
      && Math.hypot(tap.x - lastTap.x, tap.y - lastTap.y) < DOUBLE_TAP_DISTANCE_PX);
  }

  function cancelTap() {
    press = null;
    lastTap = null;
  }

  // A press on anything else in between: the next tap is a first tap again
  document.addEventListener('pointerdown', (event) => {
    if (press || (lastTap && event.target !== lastTap.input)) cancelTap();
  }, true);
  document.addEventListener('visibilitychange', () => { if (document.hidden) cancelTap(); });
  for (const input of inputs) {
    // Ignore only a duplicate double click on this slider after a double tap.
    let lastTouchResetTime = -Infinity;
    input.addEventListener('dblclick', (event) => {
      if (event.timeStamp - lastTouchResetTime > DOUBLE_TAP_MS) resetSlider(input);
    });
    input.addEventListener('pointerdown', (event) => {
      if (event.pointerType === 'mouse' || event.pointerType === 'pen') lastTouchResetTime = -Infinity;
      press = isPrimaryTouch(event)
        ? { input, id: event.pointerId, x: event.clientX, y: event.clientY, time: event.timeStamp, moved: false } : null;
      if (!press) lastTap = null;
    });
    input.addEventListener('pointermove', (event) => {
      if (press && Math.hypot(event.clientX - press.x, event.clientY - press.y) > TAP_SLOP_PX) press.moved = true;
    });
    input.addEventListener('pointercancel', cancelTap);
    input.addEventListener('pointerup', (event) => {
      const tap = tapFromRelease(event, input);
      press = null;
      const second = isSecondTap(tap);
      lastTap = second ? null : tap;
      if (second) { lastTouchResetTime = event.timeStamp; resetSlider(input); }
    });
  }
}

// --- The enlarged view -----------------------------------------------------------------------

/**
 * Bind the Enlarge button: the figure over the whole window in a modal dialog, with the drawing
 * and the values next to each other. The rest of the page is out of the keyboard's and the screen
 * reader's reach meanwhile. The button, Esc, printing or a window that gets too narrow bring the
 * figure back to its place on the page.
 */
function bindEnlargedView({ root, find }) {
  const enlarge = find('.ix-enlarge'), settings = find('.ix-settings'), caption = find('figcaption');
  const stage = find('.ix-stage'), side = find('.ix-side'), results = find('.ix-results');
  const wideEnough = matchMedia(`(min-width: ${WIDE_MIN_EM}em)`);
  const placeholder = document.createComment('The enlarged figure returns here');
  let dialog = null, settingsWereOpen = false;

  function enlargeFigure() {
    if (dialog || !wideEnough.matches) return;
    // Enlarged, the values show first in the right-hand column, and the caption ends the left one
    settingsWereOpen = settings.open;
    settings.open = true;
    side.tabIndex = 0;
    stage.append(results, caption);
    dialog = document.createElement('dialog');
    dialog.className = 'md-typeset ix-dialog';
    dialog.setAttribute('aria-label', `Enlarged figure: ${find('.ix-static title').textContent}`);
    dialog.addEventListener('cancel', (event) => { event.preventDefault(); returnToPage(); });
    root.before(placeholder);
    document.body.append(dialog);
    dialog.append(root);
    root.classList.add('ix-wide');
    document.documentElement.classList.add('ix-wide-open');
    enlarge.querySelector('span').textContent = 'Back to the page';
    dialog.showModal();
    enlarge.focus();
  }

  function returnToPage() {
    if (!dialog) return;
    const focused = root.contains(document.activeElement) ? document.activeElement : null;
    dialog.close();
    placeholder.replaceWith(root);
    dialog.remove();
    dialog = null;
    side.removeAttribute('tabindex');
    settings.after(results);
    root.append(caption);
    settings.open = settingsWereOpen;
    root.classList.remove('ix-wide');
    document.documentElement.classList.remove('ix-wide-open');
    enlarge.querySelector('span').textContent = 'Enlarge';
    restoreFocus(focused);
  }

  function restoreFocus(focused) {
    // A control hidden by the closed settings or a narrower window cannot take focus.
    const inClosedSettings = focused && !settings.open && settings.contains(focused);
    for (const element of [focused, inClosedSettings ? settings.querySelector('summary') : null, enlarge, find('.ix-play')]) {
      element?.focus();
      if (element && document.activeElement === element) break;
    }
  }

  enlarge.addEventListener('click', () => (dialog ? returnToPage() : enlargeFigure()));
  // Below the width the button hides, and an enlarged figure returns to the page
  function syncEnlargeAvailability() {
    enlarge.hidden = !wideEnough.matches;
    if (enlarge.hidden) returnToPage();
  }

  syncEnlargeAvailability();
  wideEnough.addEventListener('change', syncEnlargeAvailability);
  addEventListener('beforeprint', returnToPage);
}

/** The model's inputs in SI units, as model_inputs() in the script computes them. */
function modelInputs(robot, command, settings) {
  return {
    robot,
    command,
    wheels: { radius: robot.radius, separation: robot.separation, wheelWidth: robot.wheelWidth },
    configured: {
      radius: robot.radius * settings.radius_percent / 100,
      separation: robot.separation * settings.separation_percent / 100,
      wheelWidth: robot.wheelWidth,
    },
    contactSeparation: robot.separation + robot.wheelWidth * settings.contact_percent / 100,
    frameOffset: settings.offset_mm / 1000,
    tracking: settings.tracking_percent / 100,
  };
}

function motionFromStart(start, end) {
  return {
    command: relativeMotion(start.command, end.command),
    odometry: relativeMotion(start.odometry, end.odometry),
    model: relativeMotion(start.frame, end.frame),
  };
}

/** The drive of the current controls: its inputs, its poses over time, its motions and checks. */
function computeDrive(inputs, kind, data) {
  const { command } = inputs, sizes = data.drawing;
  const { posesAt } = computeDriveViews({
    linearVelocity: command.linearVelocity, angularVelocity: command.angularVelocity,
    radius: inputs.wheels.radius, separation: inputs.wheels.separation,
    configuredRadius: inputs.configured.radius, configuredSeparation: inputs.configured.separation,
    contactSeparation: inputs.contactSeparation, frameOffset: inputs.frameOffset, tracking: inputs.tracking,
    straightAngularVelocity: data.modelLimits.straightAngularVelocity,
  });
  const samples = [];
  for (let sampleIndex = 0; sampleIndex <= sizes.intervals; sampleIndex++) {
    samples.push(posesAt(command.duration * sampleIndex / sizes.intervals));
  }
  const motion = motionFromStart(samples[0], samples[sizes.intervals]);
  const checks = predictChecks(data.checks[kind], motion.odometry, motion.model,
    data.modelLimits.roundingAllowance);
  return { kind, inputs, samples, motion, checks };
}

// --- Display one drive and its current sample ------------------------------------------------

function renderRange(input) {
  const position = (Number(input.value) - Number(input.min)) / (Number(input.max) - Number(input.min));
  const slider = input.closest('.ix-slider');
  slider.style.setProperty('--ix-position', `${position * 100}%`);
}

function createDisplay({ find, findAll }, data) {
  const plot = find('.ix-plot'), sizes = data.drawing;
  const svg = svgElement('svg', {
    class: 'ix-live-plot', role: 'img', 'aria-label': find('.ix-static title').textContent,
    'aria-describedby': find('.ix-now').id,
  });
  let drive, scale, grid, drawnIndex;

  /** A value with `digits` decimals and a true minus sign. A value that rounds to 0 shows as 0. */
  function formatDecimal(value, digits = data.motionDecimals) {
    const rounded = Math.abs(value) < 0.5 * 10 ** -digits ? 0 : value;
    return rounded.toFixed(digits).replace('-', '−');
  }

  /** A motion from the start as a sentence says it: where the pose lies, and how far it has turned. */
  function formatPlace(motion) {
    return `${formatDecimal(motion.forward)} m forward, ${formatDecimal(motion.left)} m left`
      + ` and a turn of ${formatDecimal(motion.turned)} rad`;
  }

  // The text by the drawing, the time slider and the image description use the same sample.
  function renderSampleText(sample, atEnd) {
    const motion = atEnd ? drive.motion : motionFromStart(drive.samples[0], sample);
    const formatSampleValue = (view, quantity) => atEnd ? formatEndValue(view, quantity)
      : formatDecimal(motionQuantityValue(quantity, motion[view]));
    const elapsed = sample.time.toFixed(2), duration = drive.inputs.command.duration.toFixed(2);
    renderReadings(formatSampleValue);
    renderTime(elapsed, duration);
    find('.ix-now').textContent = describeSample(motion, formatSampleValue, `At ${elapsed} s of ${duration} s, `);
  }

  function renderReadings(formatSampleValue) {
    const straight = drive.kind === 'forward';
    const quantity = straight ? 'forward' : 'turned', unit = straight ? 'm' : 'rad';
    find('.ix-readings b').textContent = straight ? 'Forward' : 'Turned';
    find('.ix-readings .ix-odometry').textContent = `Odometry ${formatSampleValue('odometry', quantity)} ${unit}`;
    find('.ix-readings .ix-model').textContent = `True pose ${formatSampleValue('model', quantity)} ${unit}`;
  }

  function renderTime(elapsed, duration) {
    const scrubber = find('.ix-scrub');
    renderRange(scrubber);
    find('.ix-time').textContent = `${elapsed} s of ${duration} s`;
    const readings = find('.ix-readings').textContent;
    scrubber.setAttribute('aria-valuetext', `${elapsed} of ${duration} seconds. ${readings}`);
  }

  function describeSample({ command, odometry, model }, formatSampleValue, timePrefix) {
    const descriptions = {
      forward: () => `${timePrefix}the commanded distance is ${formatDecimal(command.forward)} m. The odometry reports`
        + ` ${formatSampleValue('odometry', 'forward')} m and the robot in the model has travelled`
        + ` ${formatSampleValue('model', 'forward')} m.`,
      turn: () => `${timePrefix}the commanded angle is ${formatDecimal(command.turned)} rad.`
        + ` The odometry reports ${formatSampleValue('odometry', 'turned')} rad`
        + ` and the robot in the model has turned ${formatSampleValue('model', 'turned')} rad.`
        + ` The origin of base_footprint is ${formatSampleValue('model', 'distance')} m from its start.`,
      arc: () => `${timePrefix}the command gives ${formatPlace(command)}. The odometry reports ${formatPlace(odometry)}.`
        + ` The model predicts ${formatPlace(model)}.`,
    };
    return descriptions[drive.kind]();
  }

  // --- Render: the numbers next to the drawing -----------------------------------------------
  /** Keep a rounded value on the same side of the limit as the full-precision result. */
  function decimalPlacesForCheck({ value, expected, tolerance, passes }) {
    let digits = data.motionDecimals;
    let rounded = Number(value.toFixed(digits));
    while (rounded !== value && withinCheckTolerance(rounded, expected, tolerance,
      data.modelLimits.roundingAllowance) !== passes) {
      digits++;
      rounded = Number(value.toFixed(digits));
    }
    return digits;
  }

  /** Show the precision of the agreement check in both values being compared, too. */
  function formatEndValue(view, quantity) {
    const relevant = drive.checks.filter((check) => check.quantity === quantity
      && (check.view === view || (check.view === 'agreement' && view !== 'command')));
    const digits = Math.max(data.motionDecimals, ...relevant.map((check) => check.digits));
    return formatDecimal(motionQuantityValue(quantity, drive.motion[view]), digits);
  }

  function renderMotionTable() {
    const legendGlyphSvg = (view) => find(`.ix-legend [data-view="${view}"] svg`).outerHTML;
    find('.ix-motion-rows').innerHTML = Object.entries(data.viewNames).map(([view, name]) => {
      const formatCellValue = (quantity) => formatEndValue(view, quantity);
      return `<tr><th scope="row">${legendGlyphSvg(view)}${name}</th>`
        + `<td>${formatCellValue('forward')} m</td><td>${formatCellValue('left')} m</td>`
        + `<td>${formatCellValue('turned')} rad</td></tr>`;
    }).join('');
  }

  /** Render one row per check. renderDrive handles the hint for a command without checks. */
  function renderCheckTable({ checks }) {
    find('.ix-check-rows').innerHTML = checks.map((check) => {
      const result = check.passes ? '<span class="ix-pass">✔ passes</span>' : '<span class="ix-fail">✖ fails</span>';
      const value = check.view === 'agreement'
        ? formatDecimal(check.value, check.digits) : formatEndValue(check.view, check.quantity);
      return `<tr><th scope="row">${check.name}</th><td data-label="Allowed">${check.allowed}</td>`
        + `<td data-label="This drive">${value} ${check.unit}</td><td>${result}</td></tr>`;
    }).join('');
  }

  function failureDescriptions(checks) {
    return checks.filter(check => !check.passes).map(check => check.view === 'agreement'
      ? `${check.nameInSentence} (${formatDecimal(check.value, check.digits)} ${check.unit} apart)` : check.nameInSentence);
  }

  function renderSummary({ kind, inputs, motion, checks }) {
    const { odometry, model } = motion;
    const viewSentences = {
      forward: () => `The odometry reports ${formatEndValue('odometry', 'forward')} m. `
        + `In the model, the robot drives ${formatEndValue('model', 'forward')} m. `,
      turn: () => `The odometry reports a turn of ${formatEndValue('odometry', 'turned')} rad. `
        + `In the model, the robot turns ${formatEndValue('model', 'turned')} rad. `
        + `The origin of base_footprint ends ${formatEndValue('model', 'distance')} m from its start. `,
      arc: () => `The odometry reports ${formatPlace(odometry)}. The model predicts ${formatPlace(model)}. `,
    };
    const failing = failureDescriptions(checks);
    let text = `${inputs.robot.name} at ${inputs.command.duration.toFixed(2)} s. `
      + `The command was to ${inputs.command.text}. ${viewSentences[kind]()}`;
    text += checks.length ? `${checks.length - failing.length} of ${checks.length} checks pass.` : data.noChecks;
    // The failing checks' names are for screen readers: the check table shows them, and the box
    // keeps its size when other checks fail
    const summary = find('.ix-summary');
    summary.textContent = text;
    if (failing.length) {
      const names = document.createElement('span');
      names.className = 'ix-sr';
      names.textContent = ` Failing: ${failing.join(', ')}.`;
      summary.append(names);
    }
  }

  /** Each slider's value next to its label, as the eye reads it and as a screen reader hears it. */
  function renderSliderOutputs(inputs, sliders) {
    const sliderValueText = (name) => sliders[name].value;
    const setSliderOutput = (name, shown, spoken) => {
      const input = sliders[name], output = input.closest('.ix-control').querySelector('output');
      renderRange(input);
      output.textContent = shown;
      output.classList.toggle('ix-changed', input.value !== input.defaultValue);
      input.setAttribute('aria-valuetext', spoken);
    };
    const formatMillimetres = (metres, digits) => (metres * 1000).toFixed(digits);
    const radius = formatMillimetres(inputs.configured.radius, 1), separation = formatMillimetres(inputs.configured.separation, 1);
    const contact = formatMillimetres(inputs.contactSeparation, 0);
    setSliderOutput('radius_percent', `${sliderValueText('radius_percent')} % · ${radius} mm`, `${sliderValueText('radius_percent')} percent, ${radius} millimeters`);
    setSliderOutput('separation_percent', `${sliderValueText('separation_percent')} % · ${separation} mm`,
      `${sliderValueText('separation_percent')} percent, ${separation} millimeters`);
    setSliderOutput('offset_mm', `${sliderValueText('offset_mm')} mm`, `${sliderValueText('offset_mm')} millimeters behind the axle`);
    setSliderOutput('contact_percent', `${sliderValueText('contact_percent')} % · contacts ${contact} mm apart`,
      `${sliderValueText('contact_percent')} percent, contacts ${contact} millimeters apart`);
    setSliderOutput('tracking_percent', `${sliderValueText('tracking_percent')} %`, `${sliderValueText('tracking_percent')} percent of the commanded speed`);
  }

  // Keep the entry's space so that the drawing stays still when the offset changes.
  function updateAxleLegend(inputs) {
    const entry = find('.ix-legend [data-view="axle"]');
    entry.hidden = false;
    entry.style.visibility = inputs.frameOffset === 0 ? 'hidden' : '';
  }

  function resizeDrawing(width) {
    scale = drawingScale(width, drive.samples, outlineReachMetres(drive.inputs, sizes), sizes);
    svg.setAttribute('viewBox', `0 0 ${width} ${scale.height}`);
    const spacing = gridStep(scale, sizes);
    grid = gridGroup(scale, spacing);
    find('.ix-gridnote').textContent = `Grid: ${Math.round(spacing * 100)} cm`;
  }

  function renderSample(sampleIndex) {
    const width = Math.max(sizes.minimumWidthPx, Math.round(plot.clientWidth));
    if (scale?.width === width && sampleIndex === drawnIndex) return;
    if (scale?.width !== width) resizeDrawing(width);
    drawnIndex = sampleIndex;
    drawSample(svg, grid, scale, drive, sampleIndex, sizes);
    renderSampleText(drive.samples[sampleIndex], sampleIndex === sizes.intervals);
  }

  function renderDrive(prediction, sliders) {
    const checks = prediction.checks.map((check) => ({ ...check, digits: decimalPlacesForCheck(check) }));
    drive = { ...prediction, checks };
    scale = null;
    renderSliderOutputs(drive.inputs, sliders);
    updateAxleLegend(drive.inputs);
    renderMotionTable();
    renderCheckTable(drive);
    renderSummary(drive);
    find('.ix-no-checks').hidden = checks.length > 0;
    for (const time of findAll('.ix-end-time')) time.textContent = drive.inputs.command.duration.toFixed(2) + ' s';
  }

  plot.append(svg);
  return { renderDrive, renderSample };
}

// --- Playback ---------------------------------------------------------------------------------

function bindPlayback(root, data, command, seek) {
  const button = root.querySelector('.ix-play'), scrub = root.querySelector('.ix-scrub');
  const reduced = matchMedia('(prefers-reduced-motion: reduce)');
  const last = data.drawing.intervals;
  let animationRequest = null;

  function renderButton(playing) {
    const jump = Number(scrub.value) === last ? 'Show the start' : 'Show the end';
    const action = reduced.matches ? jump : playing ? 'Pause' : 'Play';
    button.setAttribute('aria-label', action);
    button.title = action;
    button.classList.toggle('ix-playing', playing);
    button.classList.toggle('ix-jump', reduced.matches);
    button.querySelector('span').textContent = reduced.matches ? jump : '';
  }

  function stop() {
    if (animationRequest !== null) cancelAnimationFrame(animationRequest);
    animationRequest = null;
    renderButton(false);
  }

  function play() {
    if (Number(scrub.value) === last) seek(0);
    const start = Number(scrub.value);
    const durationMs = command().duration * MILLISECONDS_PER_SECOND;
    let firstTimestamp = null;
    function advance(timestamp) {
      firstTimestamp ??= timestamp;
      const elapsed = Math.floor((timestamp - firstTimestamp) * last / durationMs);
      const next = Math.min(last, start + elapsed);
      if (next > Number(scrub.value)) seek(next);
      if (next === last) stop();
      else animationRequest = requestAnimationFrame(advance);
    }
    renderButton(true);
    animationRequest = requestAnimationFrame(advance);
  }

  button.addEventListener('click', () => {
    if (animationRequest !== null) stop();
    else if (reduced.matches) {
      seek(Number(scrub.value) === last ? 0 : last);
      stop();
    } else play();
  });
  scrub.addEventListener('input', () => { stop(); seek(Number(scrub.value)); });
  reduced.addEventListener('change', stop);
  return stop;
}

// --- One session per figure -------------------------------------------------------------------

function createSession(figure, data) {
  const { root, find, findAll } = figure;
  const robots = findAll('[data-robot-key]'), scrub = find('.ix-scrub');
  let robotKey = data.defaultRobot;
  const previous = find('.ix-previous'), next = find('.ix-next');
  const exampleReset = find('.ix-stepper .ix-reset'), robotReset = find('.ix-settings .ix-reset');
  const disclosure = find('.ix-settings'), hint = find('.ix-hint');
  const playHint = hint.textContent, releaseHint = 'Release the slider to see the answer.';
  const savedHint = 'Release the slider to show the saved results.';
  const sliders = Object.fromEntries(findAll('input[data-setting]').map(input => [input.dataset.setting, input]));
  const names = Object.keys(sliders);
  const nominal = Object.fromEntries(names.map(name => [name, Number(sliders[name].defaultValue)]));
  const readSettings = () => Object.fromEntries(names.map(name => [name, Number(sliders[name].value)]));
  const display = createDisplay(figure, data);
  const completed = new Set();
  const ranges = [scrub, ...Object.values(sliders)].map(input => ({
    input, presses: new Map(), trackPress: null, committed: input.value, preview: null,
  }));
  const rangeFor = input => ranges.find(range => range.input === input);
  const pressedRange = pointerId => ranges.find(range => range.presses.has(pointerId));
  const hasPreview = () => ranges.some(range => range.preview);
  const last = data.drawing.intervals;
  let exampleIndex = 0, kind, changes, shownAnswerKey;
  // Restoring an uncertain edit at the end shows the numbers without earning an answer.
  let discardedFinish = false;
  const example = () => data.examples[exampleIndex];
  const command = () => data.commands[kind];
  const completionKey = () => `${robotKey}:${example().key}:${kind}`;
  const atEnd = () => Number(scrub.value) === last;
  const driveName = () => ({ forward: 'straight drive', turn: 'turn', arc: 'arc' })[kind];
  const matchesExample = (differences = changes) => !hasPreview() && !differences.length;
  const answered = (differences = changes) => matchesExample(differences) && completed.has(completionKey());
  const stop = bindPlayback(root, data, command, seek);

  function clearPreview(range) {
    range.preview = null;
    range.trackPress = null;
    for (const press of range.presses.values()) press.moved = false;
  }

  function commitSetting(input, value) {
    const range = rangeFor(input);
    if (value !== undefined) input.value = value;
    range.committed = input.value;
    clearPreview(range);
    discardedFinish = false;
  }

  function applySettings(settings) {
    for (const name of names) commitSetting(sliders[name], settings[name]);
  }

  function describeChange(name, value) {
    const input = sliders[name], unit = input.dataset.unit;
    const description = {
      offset_mm: 'The offset behind the axle is',
      contact_percent: 'Ground contact is at',
      tracking_percent: 'Wheel speed is',
    }[name] ?? `${input.closest('.ix-control').querySelector('label').textContent} is`;
    return `${description} ${value} ${unit} (${example().settings[name]} ${unit} in the example)`;
  }

  function compareSettings(settings) {
    return names.filter(name => settings[name] !== example().settings[name])
      .map(name => describeChange(name, settings[name]));
  }

  function renderResets(settings) {
    exampleReset.setAttribute('aria-disabled', String(!changes.length));
    robotReset.setAttribute('aria-disabled', String(names.every(name => settings[name] === nominal[name])));
  }

  function renderChangeList() {
    const list = find('.ix-changes');
    list.hidden = !changes.length;
    list.textContent = changes.length ? changes.join('. ') + '.' : '';
  }

  function comparisonText() {
    if (changes.length === 1) return changes[0];
    const cue = disclosure.open ? 'Compare the values below the sliders'
      : `Open ‘${disclosure.querySelector('summary').textContent}’ to compare`;
    return `${changes.length} changes from example ${exampleIndex + 1}. ${cue}`;
  }

  function renderQuestion() {
    const custom = changes.length > 0;
    find('.ix-setup').textContent = `${custom ? 'Your values' : 'Example values'} on ${data.robots[robotKey].name}`;
    const question = find('.ix-custom');
    question.hidden = !custom;
    question.textContent = custom ? `${comparisonText()}. How do the three views compare on this ${driveName()}?` : '';
    selectPrompt(custom);
  }

  function selectPrompt(custom) {
    for (const item of findAll('[data-example-item]')) {
      const current = item.dataset.exampleItem === example().key;
      item.classList.toggle('ix-current', current);
      for (const prompt of item.querySelectorAll('.ix-question')) {
        prompt.classList.toggle('ix-drive', current && !custom && prompt.dataset.drive === kind);
      }
    }
  }

  function recordCompletion() {
    if (!discardedFinish && matchesExample() && atEnd()) completed.add(completionKey());
  }

  function answerHtml() {
    const selector = `.ix-current .ix-answer[data-drive="${kind}"]`;
    const source = find(`${selector}[data-robot="${robotKey}"]`) || find(selector);
    const context = `Example ${exampleIndex + 1} on ${data.robots[robotKey].name}, ${driveName()}`;
    return `<b>${context} at ${command().duration.toFixed(2)} s.</b> ${source.innerHTML}`;
  }

  function renderOutcome(show, waiting) {
    const heldAtEnd = waiting && atEnd();
    const results = show || atEnd();
    const answer = find('.ix-shown-answer');
    shownAnswerKey = show ? completionKey() : null;
    answer.hidden = !show;
    answer.innerHTML = show ? answerHtml() : '';
    hint.hidden = show || changes.length > 0;
    const returning = waiting && !heldAtEnd && completed.has(completionKey());
    hint.dataset.alternate = heldAtEnd || returning ? playHint : releaseHint;
    hint.dataset.other = returning ? releaseHint : savedHint;
    hint.firstElementChild.textContent = heldAtEnd ? releaseHint : returning ? savedHint : playHint;
    find('.ix-summary').hidden = !results;
    for (const table of findAll('.ix-table')) {
      table.hidden = !results || (table.classList.contains('ix-checks') && !data.checks[kind].length);
    }
  }

  function announcement(showAnswer) {
    if (!find('.ix-summary').hidden && !showAnswer) return find('.ix-summary').textContent;
    const question = changes.length ? find('.ix-custom') : find('.ix-drive');
    const text = showAnswer ? find('.ix-shown-answer').textContent
      : `${find('.ix-step-count').textContent}. ${find('.ix-setup').textContent}. ${question.textContent}`;
    return find('.ix-no-checks').hidden ? text : `${text} ${find('.ix-no-checks').textContent}`;
  }

  function updateOutcome() {
    recordCompletion();
    const pending = hasPreview();
    const held = ranges.filter(range => range.presses.size);
    // A stationary press leaves the drive committed. Defer only a new answer, even on rewind.
    const waiting = pending || held.some(range => range.input !== scrub);
    const show = answered() && (!waiting || shownAnswerKey === completionKey());
    renderOutcome(show, waiting);
    updateAnnouncement(pending ? '' : announcement(show), held.length > 0);
  }

  function updateAnnouncement(message, held) {
    const region = find('.ix-announce');
    // Clear stale text during a hold, but publish only the final message after all releases.
    if (message !== region.textContent) region.textContent = held ? '' : message;
  }

  function seek(sample) {
    discardedFinish = false;
    scrub.value = sample;
    display.renderSample(sample);
    if (sample === last || hasPreview() || (!shownAnswerKey && !find('.ix-summary').hidden)) updateOutcome();
  }

  function refreshDrive(settings = readSettings(), differences = compareSettings(settings)) {
    changes = differences;
    renderResets(settings);
    renderChangeList();
    renderQuestion();
    const inputs = modelInputs(data.robots[robotKey], command(), settings);
    display.renderDrive(computeDrive(inputs, kind, data), sliders);
    display.renderSample(Number(scrub.value));
    updateOutcome();
  }

  function openCommand(selected) {
    discardedFinish = false;
    kind = selected;
    for (const button of findAll('button[data-drive]')) {
      button.setAttribute('aria-pressed', String(button.dataset.drive === kind));
    }
    // Only opening a command or example moves to a remembered endpoint.
    const settings = readSettings();
    const differences = compareSettings(settings);
    scrub.value = answered(differences) ? last : 0;
    stop();
    refreshDrive(settings, differences);
  }

  function openExample(position) {
    exampleIndex = position;
    previous.disabled = exampleIndex === 0;
    next.disabled = exampleIndex === data.examples.length - 1;
    find('.ix-step-count').textContent = `Example ${exampleIndex + 1} of ${data.examples.length}`;
    applySettings(example().settings);
    openCommand(example().command);
  }

  function selectRobot(key) {
    if (robotKey === key) return;
    discardedFinish = false;
    robotKey = key;
    for (const button of robots) {
      button.setAttribute('aria-pressed', String(button.dataset.robotKey === key));
    }
    refreshDrive();
  }

  function bindNavigation() {
    for (const button of robots) {
      button.addEventListener('click', () => selectRobot(button.dataset.robotKey));
    }
    for (const button of findAll('button[data-drive]')) {
      button.addEventListener('click', () => {
        if (button.dataset.drive !== kind) openCommand(button.dataset.drive);
      });
    }
    previous.addEventListener('click', () => {
      openExample(exampleIndex - 1);
      if (previous.disabled) next.focus();
    });
    next.addEventListener('click', () => {
      openExample(exampleIndex + 1);
      if (next.disabled) previous.focus();
    });
  }

  // Range input has no pointer ID. Use the sole mover, or a fresh press elsewhere on the track.
  function previewSource(range) {
    const held = [...range.presses.keys()];
    if (held.length < 2) return { owner: held[0] ?? null };
    const movers = held.filter(id => range.presses.get(id).moved);
    if (movers.length === 1) return { owner: movers[0] };
    if (!movers.length && range.trackPress !== null) return { owner: range.trackPress };
    return { candidates: new Set(movers.length ? movers : held) };
  }

  function previewSetting(range) {
    range.preview ??= previewSource(range);
    refreshDrive();
  }

  /** End one press and report whether the drive needs recalculating after a rollback. */
  function endPress(range, pointerId, cancelled) {
    range.presses.delete(pointerId);
    if (range.trackPress === pointerId) range.trackPress = null;
    const preview = range.preview;
    if (!preview) return false;
    const changed = range.input.value !== range.committed;
    if (preview.candidates) {
      // Without a clear owner, discard an uncommitted edit when the last candidate ends.
      preview.candidates.delete(pointerId);
      if (preview.candidates.size) return false;
      discardedFinish = atEnd();
    } else {
      if (preview.owner !== pointerId) return false;
      // A different value still needs change, even if the pointer ID is reused.
      if (!cancelled && changed) {
        preview.owner = null;
        return false;
      }
    }
    if (changed) range.input.value = range.committed;
    clearPreview(range);
    return changed;
  }

  function startPress(event) {
    const previousRange = pressedRange(event.pointerId);
    if (previousRange) endPress(previousRange, event.pointerId, true);
    const range = rangeFor(event.target);
    if (range) {
      const samePosition = [...range.presses.values()].some(press => press.x === event.clientX);
      range.trackPress = samePosition ? null : event.pointerId;
      range.presses.set(event.pointerId, { x: event.clientX, moved: false });
    }
    if (previousRange) refreshDrive();
  }

  function movePress(event) {
    const press = pressedRange(event.pointerId)?.presses.get(event.pointerId);
    if (!press || press.x === event.clientX) return;
    press.x = event.clientX;
    press.moved = true;
  }

  function finishPress(event) {
    const range = pressedRange(event.pointerId);
    if (!range) return;
    if (endPress(range, event.pointerId, event.type === 'pointercancel')) refreshDrive();
    else updateOutcome();
  }

  function interruptSession() {
    if (!document.hidden) return;
    stop();
    if (!ranges.some(range => range.presses.size)) return;
    for (const range of ranges) {
      for (const pointerId of range.presses.keys()) endPress(range, pointerId, true);
    }
    refreshDrive();
  }

  function bindRangePointers() {
    document.addEventListener('pointerdown', startPress);
    document.addEventListener('pointermove', movePress);
    // A drag can finish outside the input. Let the input's tap handler run first.
    document.addEventListener('pointerup', finishPress);
    document.addEventListener('pointercancel', finishPress);
    document.addEventListener('visibilitychange', interruptSession);
  }

  function bindSettings() {
    bindRangePointers();
    disclosure.addEventListener('toggle', () => {
      if (changes.length < 2) return;
      renderQuestion();
      updateOutcome();
    });
    for (const input of Object.values(sliders)) {
      const range = rangeFor(input);
      input.addEventListener('input', () => previewSetting(range));
      input.addEventListener('change', () => {
        // Chromium can commit on a second finger's release while the first is still down.
        if (!range.preview && input.value === range.committed) return;
        commitSetting(input);
        refreshDrive();
      });
    }
    bindSliderResets(Object.values(sliders), input => {
      commitSetting(input, input.defaultValue);
      refreshDrive();
    });
    for (const button of [exampleReset, robotReset]) {
      button.addEventListener('click', () => {
        if (button.getAttribute('aria-disabled') === 'true') return;
        applySettings(button === exampleReset ? example().settings : nominal);
        refreshDrive();
      });
    }
  }

  function start() {
    openExample(0);
    new ResizeObserver(() => display.renderSample(Number(scrub.value))).observe(find('.ix-plot'));
  }

  return { bindNavigation, bindSettings, start };
}

function mountMotionLab(root) {
  if (!getComputedStyle(root).getPropertyValue('--ix-ready')) return;
  const figure = {
    root,
    find: selector => root.querySelector(selector),
    findAll: selector => [...root.querySelectorAll(selector)],
  };
  const session = createSession(figure, JSON.parse(figure.find('.ix-data').textContent));
  session.bindNavigation();
  session.bindSettings();
  bindEnlargedView(figure);
  for (const element of root.querySelectorAll('[data-live]')) element.hidden = false;
  session.start();
  root.classList.add('ix-is-live');
}

function restoreStaticFigure(root) {
  root.classList.remove('ix-is-live');
  for (const element of root.querySelectorAll('[data-live]')) element.hidden = true;
  for (const drawing of root.querySelectorAll('.ix-live-plot')) drawing.remove();
  for (const entry of root.querySelectorAll('[data-static-unused]')) entry.hidden = true;
  root.querySelector('.ix-announce').textContent = '';
}

function mountMotionLabs() {
  for (const root of document.querySelectorAll('[data-ix="motion-lab"]:not(.ix-is-live)')) {
    try {
      mountMotionLab(root);
    } catch (error) {
      restoreStaticFigure(root);
      console.error('The interactive figure could not start:', error);
    }
  }
}

if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', mountMotionLabs);
else mountMotionLabs();
