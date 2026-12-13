// The 3D view of the URDF explorer. urdf-explorer.js imports this file when the reader opens the
// view. three.js draws, urdf-loader reads the URDF (links, joints, visual and collision shapes,
// inertial values). This file adds what is specific to the lesson: the layers and the four
// steps, the inertia boxes, the frames, the list of links and the selected link's values.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import URDFLoader from 'urdf-loader';

const COLORS = { collision: 0xe8590c, inertia: 0x7048e8, com: 0x0f8a5f, standIn: 0x9aa0a6, selected: 0x1f6fd0 };
const AXIS_LENGTH = 0.03;  // Metres from the link origin to each labelled end

const millimetres = (metres) => `${+(metres * 1000).toFixed(1)}`;
const reducedMotion = () => matchMedia('(prefers-reduced-motion: reduce)').matches;

/** Describe the link's axes in the footprint frame, including intermediate wheel angles. */
function orientation(link, axes) {
  const descriptions = axes.map(({ name }, index) => {
    const vector = new THREE.Vector3().setComponent(index, 1).transformDirection(link.matrixWorld);
    const components = vector.toArray();
    const aligned = components.findIndex((value) => Math.abs(value) > 1 - 1e-9);
    if (aligned >= 0) {
      const direction = components[aligned] > 0 ? axes[aligned].positive : axes[aligned].negative;
      return `${name} points ${direction}`;
    }
    return `${name} points along (${components.map((value) => +value.toFixed(3)).join(', ')})`;
  });
  return descriptions.join('. ') + '.';
}

/** Move both labels the same distance away from their midpoint. */
function separatePair(first, second, spacing) {
  const offset = first.clone().sub(second);
  const distance = offset.length();
  if (distance >= spacing) return false;
  if (distance === 0) offset.set(1, 0);
  offset.setLength((spacing - distance) / 2);
  first.add(offset);
  second.sub(offset);
  return true;
}

/** Recheck all three pairs because moving a label can close a gap opened earlier. */
function separateLabels(points, spacing) {
  const maxPasses = 8;
  for (let pass = 0; pass < maxPasses; pass++) {
    let moved = false;
    for (const [index, point] of points.entries()) {
      for (const other of points.slice(index + 1)) {
        if (separatePair(point, other, spacing)) moved = true;
      }
    }
    if (!moved) break;
  }
}

/** Share the part downloads between links and robots. A failed transfer can be retried. */
function partLoader(dataUrl) {
  const loader = new GLTFLoader();
  const parts = new Map();
  return function loadPart(file) {
    if (!parts.has(file)) {
      const url = new URL(`meshes/${file}`, dataUrl);
      const loading = loader.loadAsync(url.href).then((result) => result.scene);
      parts.set(file, loading);
      loading.catch(() => parts.delete(file));
    }
    return parts.get(file);
  };
}

/** Keep the glTF axis conversion inside the group whose transform URDFLoader sets. */
function visualModel(part) {
  const copy = part.clone(true);
  copy.rotation.x = Math.PI / 2;  // glTF has y up, the robot's frames z up
  copy.traverse((mesh) => { if (mesh.isMesh) mesh.material = mesh.material.clone(); });
  const holder = new THREE.Group();
  holder.userData.isModel = true;
  holder.add(copy);
  return holder;
}

/** Load all of a robot's files without changing the displayed scene. */
async function loadRobotModel(spec, dataUrl, loadPart) {
  const response = await fetch(new URL(spec.urdf, dataUrl));
  if (!response.ok) throw new Error(`${spec.urdf}: ${response.status}`);
  const loader = new URDFLoader();
  loader.parseCollision = true;
  loader.packages = (name) => `package://${name}`;
  const waiting = [];
  loader.loadMeshCb = (path, manager, material, done) => {
    // Normalize . and .. in the package URI before looking up the replacement.
    const file = spec.visuals[new URL(path).href];
    if (!file) { done(null); return; }
    waiting.push(loadPart(file).then((part) => done(visualModel(part))));
  };
  const model = loader.parse(await response.text());
  await Promise.all(waiting);
  return model;
}

/** Draw the link's collision shape in gray at the collision origin. */
function standInFor(collider) {
  const standIn = new THREE.Group();
  standIn.position.copy(collider.position);
  standIn.quaternion.copy(collider.quaternion);
  for (const mesh of collider.children) {
    const copy = mesh.clone();
    copy.material = new THREE.MeshStandardMaterial({ color: COLORS.standIn, roughness: 0.85 });
    standIn.add(copy);
  }
  return standIn;
}

function addShapes(link, content, parts) {
  const colliders = link.children.filter((child) => child.isURDFCollider);
  for (const collider of colliders) {
    collider.traverse((mesh) => {
      if (mesh.isMesh) mesh.material = new THREE.MeshStandardMaterial({
        color: COLORS.collision, transparent: true, opacity: 0.55, depthWrite: false, roughness: 0.6,
      });
    });
    content.collision.push(collider);
    parts.push(collider);
  }
  for (const visual of link.children.filter((child) => child.isURDFVisual)) {
    if (visual.children.some((child) => child.userData.isModel)) {
      // The parts' models are in metres. Only the original mesh needs the URDF scale.
      visual.scale.set(1, 1, 1);
    }
    if (visual.children.length) {
      content.visual.push(visual);
      parts.push(visual);
    } else {
      for (const collider of colliders) {
        const standIn = standInFor(collider);
        link.add(standIn);
        content.visual.push(standIn);
        parts.push(standIn);
      }
    }
  }
}

function addInertia(link, size, content, parts) {
  const { xyz, rpy } = link.inertial.origin;
  const frame = new THREE.Group();
  frame.position.set(...xyz);
  frame.rotation.set(...rpy, 'ZYX');  // URDF roll, pitch and yaw about fixed axes
  link.add(frame);
  const box = new THREE.Mesh(new THREE.BoxGeometry(...size), new THREE.MeshStandardMaterial({
    color: COLORS.inertia, transparent: true, opacity: 0.45, depthWrite: false,
  }));
  box.add(new THREE.LineSegments(
    new THREE.EdgesGeometry(box.geometry), new THREE.LineBasicMaterial({ color: COLORS.inertia }),
  ));
  frame.add(box);
  content.inertia.push(box);
  parts.push(box);
  const dot = new THREE.Mesh(new THREE.SphereGeometry(0.004, 16, 12),
    new THREE.MeshBasicMaterial({ color: COLORS.com, transparent: true, depthTest: false }));
  dot.renderOrder = 10;
  frame.add(dot);
  content.com.push(dot);
  parts.push(dot);
}

function buildLayers(model, spec, layers) {
  const content = Object.fromEntries(layers.map(({ id }) => [id, []]));
  const linkParts = new Map();
  for (const link of Object.values(model.links)) {
    const parts = [];
    linkParts.set(link.name, parts);
    addShapes(link, content, parts);
    const size = spec.links[link.name].box;
    if (size) addInertia(link, size, content, parts);
    const axes = new THREE.AxesHelper(AXIS_LENGTH);
    axes.material.depthTest = false;
    axes.renderOrder = 15;
    link.add(axes);  // On the link itself, so the axes turn with the link
    content.frames.push(axes);
  }
  return { content, linkParts };
}

export async function openExplorer(root, data, dataUrl, firstRobotKey) {
  const find = (selector) => root.querySelector(selector);
  const findAll = (selector) => [...root.querySelectorAll(selector)];
  const stage = find('.ix-stage'), view = find('.ix-view3d'), explorer = find('.ix-explorer');
  const robotSelect = find('.ix-robot-select'), wheels = find('.ix-wheels');
  const state = { step: data.steps[0], layers: new Set(), selected: null, enlarged: false };
  let animationRequest = 0;

  // --- Scene ---------------------------------------------------------------------------------
  const canvas = document.createElement('canvas');
  canvas.className = 'ix-canvas';
  canvas.setAttribute('role', 'img');
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(35, 1.5, 0.01, 10);
  camera.up.set(0, 0, 1);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x777777, 2.2));
  const sun = new THREE.DirectionalLight(0xffffff, 1.6);
  sun.position.set(0.6, -0.8, 1.2);
  scene.add(sun);
  const grid = new THREE.GridHelper(1, 20, 0x888888, 0x888888);  // 5 cm squares on the ground
  grid.rotation.x = Math.PI / 2;
  grid.material.transparent = true;
  grid.material.opacity = 0.35;
  scene.add(grid);

  const controls = new OrbitControls(camera, canvas);
  controls.enableDamping = !reducedMotion();
  // One finger up or down scrolls the page, one finger sideways turns the view
  canvas.style.touchAction = 'pan-y';
  controls.touches = { ONE: THREE.TOUCH.ROTATE, TWO: THREE.TOUCH.DOLLY_PAN };

  const label = document.createElement('div');
  label.className = 'ix-frame-label';
  label.hidden = true;
  const axisLabels = data.axes.map(({ name }) => {
    const marker = document.createElement('span');
    marker.className = 'ix-axis-label';
    marker.textContent = name;
    marker.hidden = true;
    return marker;
  });
  const hint = document.createElement('div');
  hint.className = 'ix-zoom-hint';
  hint.textContent = 'Hold Ctrl and scroll to zoom';
  hint.hidden = true;

  // Draw only when something changed. With damping, the camera keeps moving for a few frames
  function render() {
    animationRequest = 0;
    const moving = controls.update();
    renderer.render(scene, camera);
    placeLabels();
    if (moving && controls.enableDamping) requestRender();
  }
  function requestRender() {
    if (!animationRequest) animationRequest = requestAnimationFrame(render);
  }
  controls.addEventListener('change', requestRender);

  // --- The robot -----------------------------------------------------------------------------
  const loadPart = partLoader(dataUrl);
  let active;
  const selectionBox = new THREE.Box3Helper(new THREE.Box3(), COLORS.selected);
  selectionBox.material.depthTest = false;
  selectionBox.renderOrder = 20;
  selectionBox.visible = false;
  scene.add(selectionBox);

  async function prepareRobot(robotKey) {
    const spec = data.robots[robotKey];
    const model = await loadRobotModel(spec, dataUrl, loadPart);
    return { robotKey, spec, model, ...buildLayers(model, spec, data.layers) };
  }

  // Keep the two graphs with their layer and selection objects, including in-flight loads.
  const robots = new Map();
  function loadRobot(robotKey) {
    if (!robots.has(robotKey)) {
      const loading = prepareRobot(robotKey);
      robots.set(robotKey, loading);
      loading.catch(() => robots.delete(robotKey));
    }
    return robots.get(robotKey);
  }

  function showRobot(prepared) {
    if (active) scene.remove(active.model);
    active = prepared;
    scene.add(active.model);
    robotSelect.title = active.spec.source;
    find('.ix-derived').textContent = active.spec.derived;
    buildTree();
    state.selected = null;
    wheels.value = wheels.defaultValue;
    turnWheels();
    showStep(state.step ?? data.steps[0]);
  }

  // --- Layers --------------------------------------------------------------------------------
  function applyLayers() {
    const { content } = active;
    const others = [...state.layers].some((layer) => layer !== 'visual');
    for (const [layer, objects] of Object.entries(content)) {
      for (const object of objects) object.visible = state.layers.has(layer);
    }
    // The visual shapes become see-through when another layer is shown inside them
    for (const object of content.visual) {
      object.traverse((mesh) => {
        if (!mesh.isMesh) return;
        const material = mesh.material;
        if (material.transparent !== others) { material.transparent = others; material.needsUpdate = true; }
        material.opacity = others ? 0.16 : 1;
        material.depthWrite = !others;
      });
    }
    for (const box of findAll('[data-layer]')) box.checked = state.layers.has(box.dataset.layer);
    updateSelection();
  }

  function showExplanation(step) {
    state.step = step;
    for (const button of findAll('[data-step]')) {
      button.setAttribute('aria-pressed', String(button.dataset.step === step?.id));
    }
    for (const text of findAll('[data-step-text]')) text.hidden = text.dataset.stepText !== step?.id;
  }

  function showStep(step) {
    showExplanation(step);
    state.layers = new Set(step.layers);
    state.selected = step.select;
    applyLayers();
    showInfo();
  }

  // --- Selection -----------------------------------------------------------------------------
  function updateSelection() {
    const link = state.selected && active.model.links[state.selected];
    selectionBox.visible = false;
    label.hidden = true;
    for (const marker of axisLabels) marker.hidden = true;
    for (const button of findAll('.ix-tree button')) button.setAttribute('aria-pressed', String(button.dataset.link === state.selected));
    if (link) {
      scene.updateMatrixWorld(true);
      const box = new THREE.Box3();
      for (const part of active.linkParts.get(link.name)) if (part.visible) box.expandByObject(part);
      if (box.isEmpty()) box.setFromCenterAndSize(link.getWorldPosition(new THREE.Vector3()), new THREE.Vector3(0.01, 0.01, 0.01));
      selectionBox.box.copy(box);
      selectionBox.visible = true;
      label.textContent = link.name;
      label.hidden = false;
    }
    requestRender();
  }

  function project(point) {
    point.project(camera);
    return new THREE.Vector2((point.x + 1) * view.clientWidth / 2, (1 - point.y) * view.clientHeight / 2);
  }

  function placeAxisLabels(link, origin) {
    for (const marker of axisLabels) marker.hidden = false;
    const bounds = axisLabels[0].getBoundingClientRect();
    const diameter = Math.max(bounds.width, bounds.height);
    const points = axisLabels.map((marker, index) => {
      const tip = new THREE.Vector3().setComponent(index, AXIS_LENGTH);
      const end = project(link.localToWorld(tip));
      return end.add(end.clone().sub(origin).setLength(diameter / 2));
    });
    const gap = 2.1;  // Leave 2 px after the browser rounds the label positions.
    separateLabels(points, diameter + gap);
    axisLabels.forEach((marker, index) => {
      marker.style.left = `${points[index].x}px`;
      marker.style.top = `${points[index].y}px`;
    });
  }

  function placeLabels() {
    const link = state.selected && active && active.model.links[state.selected];
    if (!link || label.hidden) return;
    const origin = project(link.getWorldPosition(new THREE.Vector3()));
    if (state.layers.has('frames')) {
      // Keep the link name clear of the three moving labels around the origin.
      label.style.left = label.style.top = '4px';
      placeAxisLabels(link, origin);
      return;
    }
    label.style.left = `${Math.min(Math.max(origin.x + 8, 4), view.clientWidth - label.offsetWidth - 4)}px`;
    label.style.top = `${Math.min(Math.max(origin.y - label.offsetHeight - 6, 4), view.clientHeight - label.offsetHeight - 4)}px`;
  }

  function select(name) {
    state.selected = name;
    updateSelection();
    showInfo();
  }

  function showInfo() {
    const info = find('.ix-info');
    const link = state.selected && active.model.links[state.selected];
    if (!link) {
      info.innerHTML = '<p>Choose a link in the list, or click a part in the 3D view.</p>';
      canvas.setAttribute('aria-label', `${active.spec.name}'s robot model in 3D. The tables list each link’s parent, joint type, mass and shapes.`);
      return;
    }
    const rows = [];
    const labels = data.linkLabels;
    const position = link.getWorldPosition(new THREE.Vector3());
    rows.push([labels.frame, `x ${millimetres(position.x)}, y ${millimetres(position.y)}, z ${millimetres(position.z)} mm from <code>${active.model.name}</code>`]);
    rows.push([labels.axes, `${orientation(link, data.axes)} Directions use x, y, z in <code>${active.model.name}</code>.`]);
    const joint = link.parent && link.parent.isURDFJoint ? link.parent : null;
    if (joint) {
      const axis = joint.jointType === 'fixed' ? '' : `, turns about ${joint.axis.toArray().map((value) => +value.toFixed(2)).join(' ')}`;
      rows.push([labels.joint, `<code>${joint.name}</code>, ${joint.jointType}${axis}, on <code>${joint.parent.name}</code>`]);
    } else {
      rows.push([labels.joint, 'none (root link)']);
    }
    const details = active.spec.links[link.name];
    rows.push([labels.visual, details.visual], [labels.collision, details.collision]);
    if (details.box) {
      const { inertia, origin } = link.inertial;
      const offset = origin.xyz.some((value) => Math.abs(value) > 1e-9) ? `x ${millimetres(origin.xyz[0])}, y ${millimetres(origin.xyz[1])}, z ${millimetres(origin.xyz[2])} mm from the link's frame` : 'at the link’s frame';
      rows.push([labels.mass, details.mass], [labels.center, offset]);
      const moments = [inertia.ixx, inertia.iyy, inertia.izz].map((value) => value.toExponential(2)).join(', ');
      const size = details.box.map(millimetres).join(' × ');
      rows.push([labels.inertia, `${labels.moments}: ${moments}. ${labels.sides}: ${size} mm.`]);
    } else {
      rows.push([labels.mass, 'none (a frame without a body)']);
    }
    info.innerHTML = `<p class="ix-link-name"><code>${link.name}</code></p><dl>${rows.map(([term, text]) => `<dt>${term}</dt><dd>${text}</dd>`).join('')}</dl>`;
    canvas.setAttribute('aria-label', `${active.spec.name}'s robot model in 3D, link ${link.name} selected. Its values are in the text next to the view.`);
  }

  // The links as a nested list, in the order of the URDF's tree
  function buildTree() {
    const list = (link) => {
      const children = link.children.filter((child) => child.isURDFJoint).flatMap((joint) => joint.children.filter((child) => child.isURDFLink));
      const inner = children.length ? `<ul>${children.map(list).join('')}</ul>` : '';
      // In a narrow list, a long name goes on at the next line after one of its underscores
      const name = link.name.replaceAll('_', '_<wbr>');
      return `<li><button type="button" data-link="${link.name}" aria-pressed="false">${name}</button>${inner}</li>`;
    };
    find('.ix-tree').innerHTML = `<ul>${list(active.model)}</ul>`;
    for (const button of findAll('.ix-tree button')) button.addEventListener('click', () => select(button.dataset.link));
  }

  // Leave the poster and form intact if loading fails.
  let initial;
  try {
    initial = await loadRobot(firstRobotKey);
  } catch (error) {
    controls.dispose();
    renderer.dispose();
    throw error;
  }

  // --- Controls ------------------------------------------------------------------------------
  // Inside the page the mouse wheel keeps scrolling the page. With Ctrl it zooms the view
  let hintTimer = null;
  view.addEventListener('wheel', (event) => {
    if (state.enlarged || event.ctrlKey || event.metaKey) return;
    event.stopPropagation();
    hint.hidden = false;
    clearTimeout(hintTimer);
    hintTimer = setTimeout(() => { hint.hidden = true; }, 1500);
  }, { capture: true });

  function setView(preset = data.views[0]) {
    // Apply what is left of a drag's damped motion first, so it doesn't move the camera afterwards
    const damping = controls.enableDamping;
    controls.enableDamping = false; controls.update(); controls.enableDamping = damping;
    camera.position.fromArray(preset.position);
    controls.target.fromArray(data.cameraTarget);
    controls.update();
    for (const button of findAll('[data-view]')) {
      button.setAttribute('aria-pressed', String(button.dataset.view === preset.id));
    }
    requestRender();
  }
  function connectCameraButtons() {
    for (const preset of data.views) {
      find(`[data-view="${preset.id}"]`).addEventListener('click', () => setView(preset));
    }
    const unpressViews = () => { for (const button of findAll('[data-view]')) button.setAttribute('aria-pressed', 'false'); };
    for (const button of findAll('[data-zoom]')) {
      button.addEventListener('click', () => {
        const factor = button.dataset.zoom === '1' ? 0.8 : 1.25;
        camera.position.sub(controls.target).multiplyScalar(factor).add(controls.target);
        controls.update(); requestRender();
      });
    }
    for (const button of findAll('[data-turn]')) {
      button.addEventListener('click', () => {
        const angle = Number(button.dataset.turn) * Math.PI / 8;
        camera.position.sub(controls.target).applyAxisAngle(new THREE.Vector3(0, 0, 1), angle).add(controls.target);
        controls.update(); unpressViews(); requestRender();
      });
    }
    controls.addEventListener('start', unpressViews);
  }

  function connectLayerControls() {
    for (const step of data.steps) {
      find(`[data-step="${step.id}"]`).addEventListener('click', () => showStep(step));
    }
    for (const box of findAll('[data-layer]')) {
      box.addEventListener('change', () => {
        showExplanation(null);
        if (box.checked) state.layers.add(box.dataset.layer); else state.layers.delete(box.dataset.layer);
        applyLayers();
      });
    }
  }

  function turnWheels() {
    const angle = Number(wheels.value);
    for (const name of active.spec.wheelJoints) active.model.joints[name].setJointValue(THREE.MathUtils.degToRad(angle));
    wheels.closest('.ix-control').querySelector('output').textContent = `${angle}°`;
    wheels.setAttribute('aria-valuetext', `${angle} degrees`);
    updateSelection();
    if (state.selected) showInfo();
  }
  function connectWheelControls() {
    wheels.addEventListener('input', turnWheels);
    wheels.addEventListener('dblclick', () => { wheels.value = wheels.defaultValue; turnWheels(); });
    find('.ix-reset').addEventListener('click', () => {
      wheels.value = wheels.defaultValue;
      turnWheels();
      setView();
      showStep(data.steps[0]);
    });
  }

  function connectPicking() {
    // A click that isn't a drag selects the link of the part under the pointer
    const ray = new THREE.Raycaster();
    let pressed = null;
    canvas.addEventListener('pointerdown', (event) => { pressed = [event.clientX, event.clientY]; });
    canvas.addEventListener('pointerup', (event) => {
      if (!pressed || Math.hypot(event.clientX - pressed[0], event.clientY - pressed[1]) > 5) return;
      const box = canvas.getBoundingClientRect();
      const pointer = new THREE.Vector2((event.clientX - box.left) / box.width * 2 - 1, -(event.clientY - box.top) / box.height * 2 + 1);
      ray.setFromCamera(pointer, camera);
      // Dots draw over the other shapes, so a visible dot gets the first chance at a hit.
      const dots = active.content.com.filter((dot) => dot.visible);
      const hit = ray.intersectObjects(dots, false)[0] ?? pickShape(ray);
      let link = hit ? hit.object : null;
      while (link && !link.isURDFLink) link = link.parent;
      select(link ? link.name : null);
    });
  }

  function pickShape(ray) {
    const visible = [];
    for (const layer of ['visual', 'collision', 'inertia']) {
      for (const object of active.content[layer]) {
        object.traverseVisible((mesh) => { if (mesh.isMesh) visible.push(mesh); });
      }
    }
    return ray.intersectObjects(visible, false)[0];
  }

  // The robot select moves from the start box to the camera buttons
  find('.ix-viewbar').prepend(robotSelect.closest('label'));
  // A robot's files take a moment to load, and the reader may choose again meanwhile. Only the
  // latest choice changes the view. An earlier choice whose files arrive later, or fail, is dropped
  let choices = 0;
  async function switchRobot() {
    const choice = ++choices;
    const robotKey = robotSelect.value;
    const status = find('.ix-status');
    if (robotKey === active.robotKey) { status.hidden = true; return; }
    status.hidden = false;
    status.textContent = `Loading ${data.robots[robotKey].name} …`;
    try {
      const prepared = await loadRobot(robotKey);
      if (choice !== choices) return;
      showRobot(prepared);
      status.hidden = true;
    } catch (error) {
      if (choice !== choices) return;
      console.error(error);
      robotSelect.value = active.robotKey;
      status.textContent = 'This robot’s files couldn’t be loaded. The other robot is still shown.';
    }
  }
  robotSelect.addEventListener('change', switchRobot);

  // Enlarge: the whole stage in a dialog that fills the window, where the wheel zooms directly
  const dialog = document.createElement('dialog');
  dialog.className = 'ix-dialog';
  dialog.setAttribute('aria-label', 'URDF explorer');
  root.append(dialog);
  const home = document.createComment('stage');
  const enlarge = find('.ix-enlarge');
  function enlargeView() {
    stage.before(home);
    dialog.append(stage);
    state.enlarged = true;
    enlarge.textContent = 'Close';
    dialog.showModal();
    enlarge.focus();
    resize();
  }

  function returnToPage() {
    if (!state.enlarged) return;
    const focused = stage.contains(document.activeElement) ? document.activeElement : enlarge;
    dialog.close();
    home.replaceWith(stage);
    state.enlarged = false;
    enlarge.textContent = 'Enlarge';
    resize();
    focused.focus();
    if (document.activeElement !== focused) enlarge.focus();
  }

  enlarge.addEventListener('click', () => state.enlarged ? returnToPage() : enlargeView());
  dialog.addEventListener('cancel', (event) => { event.preventDefault(); returnToPage(); });
  window.addEventListener('beforeprint', returnToPage);

  function resize() {
    const width = view.clientWidth, height = view.clientHeight;
    if (!width || !height) return;
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    requestRender();
  }
  const observer = new ResizeObserver(resize);

  canvas.addEventListener('webglcontextlost', (event) => {
    event.preventDefault();
    const status = find('.ix-status');
    status.hidden = false;
    status.textContent = 'The browser stopped the 3D view. Reload the page to open it again.';
  });

  // --- Start ---------------------------------------------------------------------------------
  find('.ix-render').append(canvas, label, ...axisLabels, hint);
  // The controls listen for the Ctrl key on the canvas's document, which they only find now
  // that the canvas is in the page. Connecting again also resets the touch behavior
  controls.disconnect();
  controls.connect();
  canvas.style.touchAction = 'pan-y';
  connectCameraButtons();
  connectLayerControls();
  connectWheelControls();
  connectPicking();
  explorer.hidden = false;
  find('.ix-view3d-start').hidden = true;
  observer.observe(view);
  resize();
  setView();
  showRobot(initial);
  cancelAnimationFrame(animationRequest);
  render();
  find('.ix-poster').hidden = true;
  find('.ix-view-hint').hidden = false;  // The caption's sentence on how to turn and zoom

  return {
    close() {
      window.removeEventListener('beforeprint', returnToPage);
      returnToPage();
      observer.disconnect();
      cancelAnimationFrame(animationRequest);
      controls.dispose();
      renderer.dispose();
      find('.ix-render').replaceChildren();
      dialog.remove();
    },
    debug: () => ({ ...active, state, camera, renderer, robots, selectionBox }),
  };
}
