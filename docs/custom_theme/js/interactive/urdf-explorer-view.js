// The 3D view of the URDF explorer. urdf-explorer.js imports this file when the reader opens the
// view. three.js draws, urdf-loader reads the URDF (links, joints, visual and collision shapes,
// inertial values). This file adds what is specific to the lesson: the layers and the four
// steps, the inertia boxes, the frames, the list of links and the selected link's values.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import URDFLoader from 'urdf-loader';

// Camera positions in metres, in the robot's frame: x forward, y left, z up. 3D looks from the
// front left, Side from the right, so the robot's front points to the right. Top: the small
// offset behind the target keeps the robot's front up and its left on the left of the screen
const TARGET = new THREE.Vector3(-0.02, 0, 0.065);
const VIEWS = {
  '3d': [0.26, 0.28, 0.21],
  front: [0.46, 0, 0.09],
  side: [0, -0.46, 0.09],
  top: [TARGET.x - 0.0001, TARGET.y, 0.52],
};
const COLORS = { collision: 0xe8590c, inertia: 0x7048e8, com: 0x0f8a5f, standIn: 0x9aa0a6, selected: 0x1f6fd0 };

const millimetres = (metres) => `${+(metres * 1000).toFixed(1)}`;
const reducedMotion = () => matchMedia('(prefers-reduced-motion: reduce)').matches;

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
    new THREE.MeshBasicMaterial({ color: COLORS.com, depthTest: false }));
  dot.renderOrder = 10;
  frame.add(dot);
  content.com.push(dot);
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
    const axes = new THREE.AxesHelper(0.03);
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
  controls.target.copy(TARGET);
  // One finger up or down scrolls the page, one finger sideways turns the view
  canvas.style.touchAction = 'pan-y';
  controls.touches = { ONE: THREE.TOUCH.ROTATE, TWO: THREE.TOUCH.DOLLY_PAN };

  const label = document.createElement('div');
  label.className = 'ix-frame-label';
  label.hidden = true;
  const hint = document.createElement('div');
  hint.className = 'ix-zoom-hint';
  hint.textContent = 'Hold Ctrl and scroll to zoom';
  hint.hidden = true;

  // Draw only when something changed. With damping, the camera keeps moving for a few frames
  function render() {
    animationRequest = 0;
    const moving = controls.update();
    renderer.render(scene, camera);
    placeLabel();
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

  function showStep(step) {
    state.step = step;
    state.layers = new Set(step.layers);
    for (const button of findAll('[data-step]')) {
      button.setAttribute('aria-pressed', String(button.dataset.step === step.id));
    }
    for (const text of findAll('[data-step-text]')) text.hidden = text.dataset.stepText !== step.id;
    state.selected = step.select;
    applyLayers();
    showInfo();
  }

  // --- Selection -----------------------------------------------------------------------------
  function updateSelection() {
    const link = state.selected && active.model.links[state.selected];
    selectionBox.visible = false;
    label.hidden = true;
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

  function placeLabel() {
    const link = state.selected && active && active.model.links[state.selected];
    if (!link || label.hidden) return;
    const point = link.getWorldPosition(new THREE.Vector3()).project(camera);
    const x = (point.x + 1) / 2 * view.clientWidth, y = (1 - point.y) / 2 * view.clientHeight;
    label.style.left = `${Math.min(Math.max(x + 8, 4), view.clientWidth - label.offsetWidth - 4)}px`;
    label.style.top = `${Math.min(Math.max(y - label.offsetHeight - 6, 4), view.clientHeight - label.offsetHeight - 4)}px`;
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
      canvas.setAttribute('aria-label', `${active.spec.name}'s robot model in 3D. The list of links and the tables below give the same values as text.`);
      return;
    }
    const rows = [];
    const position = link.getWorldPosition(new THREE.Vector3());
    rows.push(['Frame', `x ${millimetres(position.x)}, y ${millimetres(position.y)}, z ${millimetres(position.z)} mm from <code>${active.model.name}</code>`]);
    const joint = link.parent && link.parent.isURDFJoint ? link.parent : null;
    if (joint) {
      const axis = joint.jointType === 'fixed' ? '' : `, turns about ${joint.axis.toArray().map((value) => +value.toFixed(2)).join(' ')}`;
      rows.push(['Joint', `<code>${joint.name}</code>, ${joint.jointType}${axis}, on <code>${joint.parent.name}</code>`]);
    } else {
      rows.push(['Joint', 'none: this is the root link']);
    }
    const details = active.spec.links[link.name];
    rows.push(['Visual', details.visual], ['Collision', details.collision]);
    if (details.box) {
      const { inertia, origin } = link.inertial;
      const offset = origin.xyz.some((value) => Math.abs(value) > 1e-9) ? `x ${millimetres(origin.xyz[0])}, y ${millimetres(origin.xyz[1])}, z ${millimetres(origin.xyz[2])} mm from the link's frame` : 'at the link’s frame';
      rows.push(['Mass', details.mass], ['Center of mass', offset]);
      const moments = [inertia.ixx, inertia.iyy, inertia.izz].map((value) => value.toExponential(2)).join(', ');
      const size = details.box.map(millimetres).join(' × ');
      rows.push(['Inertia', `ixx, iyy, izz: ${moments} kg m². Box: ${size} mm`]);
    } else {
      rows.push(['Mass', 'none: a frame without a body']);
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

  function setView(name) {
    // Apply what is left of a drag's damped motion first, so it doesn't move the camera afterwards
    const damping = controls.enableDamping;
    controls.enableDamping = false; controls.update(); controls.enableDamping = damping;
    camera.position.set(...VIEWS[name]);
    controls.target.copy(TARGET);
    controls.update();
    for (const button of findAll('[data-view]')) button.setAttribute('aria-pressed', String(button.dataset.view === name));
    requestRender();
  }
  function connectCameraButtons() {
    for (const button of findAll('[data-view]')) button.addEventListener('click', () => setView(button.dataset.view));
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
        state.step = null;
        if (box.checked) state.layers.add(box.dataset.layer); else state.layers.delete(box.dataset.layer);
        for (const button of findAll('[data-step]')) button.setAttribute('aria-pressed', 'false');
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
  }
  function connectWheelControls() {
    wheels.addEventListener('input', turnWheels);
    wheels.addEventListener('dblclick', () => { wheels.value = wheels.defaultValue; turnWheels(); });
    find('.ix-reset').addEventListener('click', () => {
      wheels.value = wheels.defaultValue;
      turnWheels();
      setView('3d');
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
      const visible = [];
      for (const layer of ['visual', 'collision', 'inertia']) {
        for (const object of active.content[layer]) if (object.visible) object.traverse((mesh) => { if (mesh.isMesh) visible.push(mesh); });
      }
      const hit = ray.intersectObjects(visible, false)[0];
      let link = hit ? hit.object : null;
      while (link && !link.isURDFLink) link = link.parent;
      select(link ? link.name : null);
    });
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
  enlarge.addEventListener('click', () => {
    if (state.enlarged) { dialog.close(); return; }
    stage.before(home);
    dialog.append(stage);
    dialog.showModal();
    state.enlarged = true;
    enlarge.textContent = 'Close';
    resize();
  });
  dialog.addEventListener('close', () => {
    home.replaceWith(stage);
    state.enlarged = false;
    enlarge.textContent = 'Enlarge';
    resize();
  });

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
  view.append(canvas, label, hint);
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
  setView('3d');
  showRobot(initial);
  cancelAnimationFrame(animationRequest);
  render();
  find('.ix-poster').hidden = true;
  find('.ix-view-hint').hidden = false;  // The caption's sentence on how to turn and zoom

  return {
    close() {
      observer.disconnect();
      cancelAnimationFrame(animationRequest);
      controls.dispose();
      renderer.dispose();
      canvas.remove(); label.remove(); hint.remove(); dialog.remove();
    },
    debug: () => ({ ...active, state, camera, renderer, robots }),
  };
}
