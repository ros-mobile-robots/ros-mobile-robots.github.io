// The 3D view of the URDF explorer. urdf-explorer.js imports this file when the reader opens the
// view. three.js draws, urdf-loader reads the URDF (links, joints, visual and collision shapes,
// inertial values). This file adds what is specific to the lesson: the layers and the four
// steps, the inertia boxes, the frames, the list of links and the selected link's values.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import URDFLoader from 'urdf-loader';

const COLORS = { collision: 0xe8590c, inertia: 0x7048e8, com: 0x0f8a5f, selected: 0x1f6fd0 };
const AXIS_LENGTH = 0.03;  // Metres from the link origin to each labelled end
const PICK_TOLERANCE = 5;  // CSS pixels from the press
const CUBE_HALF_SIDE = 31;  // SVG units from the center to each face
const CUBE_LABEL_GAP = 4;  // CSS pixels between a displaced label and the cube

const millimetres = (metres) => `${+(metres * 1000).toFixed(1)}`;
const reducedMotion = () => matchMedia('(prefers-reduced-motion: reduce)').matches;
const pointerDistance = (first, last) =>
  Math.hypot(first.clientX - last.clientX, first.clientY - last.clientY);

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

/** Join two semicircular ends with straight sides. */
function roundSlot([start, end, diameter]) {
  const angle = Math.atan2(end[1] - start[1], end[0] - start[0]);
  const normal = angle + Math.PI / 2;
  const slot = new THREE.Path();
  slot.absarc(...start, diameter / 2, normal, normal + Math.PI);
  slot.absarc(...end, diameter / 2, normal - Math.PI, normal);
  slot.closePath();
  return slot;
}

/** Share one material per opacity across the plate and its brackets. */
function acrylicMaterials() {
  const line = (opacity) => new THREE.LineBasicMaterial({
    color: 0x2f7482, transparent: true, opacity, depthWrite: false,
  });
  return {
    surface: new THREE.MeshStandardMaterial({
      color: 0xa9d8e2, roughness: 0.24, transparent: true, opacity: 0.3, depthWrite: false,
    }),
    top: line(0.95),
    bottom: line(0.6),
    opening: line(0.55),
  };
}

/** Cut round holes, polygonal openings and rounded slots out of the outline. */
function acrylicShape(profile) {
  const points = (path) => path.map(([x, y]) => new THREE.Vector2(x, y));
  const shape = new THREE.Shape(points(profile.outline));
  for (const [x, y, diameter] of profile.holes) {
    const hole = new THREE.Path();
    hole.absarc(x, y, diameter / 2, 0, 2 * Math.PI);
    shape.holes.push(hole);
  }
  for (const path of profile.cutouts ?? []) shape.holes.push(new THREE.Path(points(path)));
  for (const slot of profile.slots) shape.holes.push(roundSlot(slot));
  return shape;
}

/** Trace both outer rims but only the top rim of each opening. */
function acrylicSheet(profile, thickness, materials) {
  const shape = acrylicShape(profile);
  const curveSegments = 12;
  const geometry = new THREE.ExtrudeGeometry(shape, {
    depth: thickness, bevelEnabled: false, curveSegments,
  });
  const sheet = new THREE.Mesh(geometry, materials.surface);
  sheet.userData.acrylic = true;
  function addRim(path, height, material) {
    const points = path.getPoints(curveSegments);
    const rim = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(points), material);
    rim.position.z = height;
    sheet.add(rim);
  }
  addRim(shape, thickness, materials.top);
  addRim(shape, 0, materials.bottom);
  for (const hole of shape.holes) addRim(hole, thickness, materials.opening);
  return sheet;
}

/** Stand the four brackets on edge, then convert the assembly from mm to metres. */
function acrylicPlate(profile) {
  const { bracket, thickness } = profile;
  const materials = acrylicMaterials();
  const plate = acrylicSheet(profile, thickness, materials);
  plate.position.set(profile.rearX, 0, profile.bottomZ);
  const support = acrylicSheet(bracket, thickness, materials);
  support.rotation.x = Math.PI / 2;
  for (const center of bracket.centers) {
    const copy = support.clone();
    copy.position.set(bracket.x, center + thickness / 2, 0);
    plate.add(copy);
  }
  const assembly = new THREE.Group();
  assembly.scale.setScalar(0.001);
  assembly.add(plate);
  return assembly;
}

async function fetchFile(url) {
  const response = await fetch(url);
  if (!response.ok) throw new Error(`${url}: ${response.status}`);
  return response;
}

/** Share each part download between links. A failed transfer can be retried. */
function partLoader(dataUrl, partCache) {
  const loader = new GLTFLoader();
  return function loadPart(file) {
    if (!partCache.has(file)) {
      const url = new URL(`meshes/${file}`, dataUrl);
      const loading = file.endsWith('.json')
        ? fetchFile(url).then((response) => response.json()).then(acrylicPlate)
        : loader.loadAsync(url.href).then((result) => visualModel(result.scene));
      partCache.set(file, loading);
      loading.catch(() => partCache.delete(file));
    }
    return partCache.get(file);
  };
}

/** Keep the glTF axis conversion inside the group whose transform URDFLoader sets. */
function visualModel(part) {
  // With no environment to reflect, metals look black. Let the lights show their base colors.
  part.traverse(({ material }) => {
    if (material?.isMeshStandardMaterial) material.metalness = 0;
  });
  part.rotation.x = Math.PI / 2;  // glTF has y up, the robot's frames z up
  const holder = new THREE.Group();
  holder.add(part);
  return holder;
}

/** Build a detached graph. Only a complete load reaches the scene. */
async function loadRobotModel(data, dataUrl, partCache) {
  const response = await fetchFile(new URL(data.urdf, dataUrl));
  const loadPart = partLoader(dataUrl, partCache);
  const loader = new URDFLoader();
  loader.parseCollision = true;
  loader.packages = (name) => `package://${name}`;
  const waiting = [];
  loader.loadMeshCb = (path, manager, material, done) => {
    // Normalize . and .. in the package URI before looking up the replacement.
    const file = data.visuals[new URL(path).href];
    if (!file) throw new Error(`Unmapped visual mesh: ${path}`);
    waiting.push(loadPart(file).then((part) => done(part.clone())));
  };
  const model = loader.parse(await response.text());
  await Promise.all(waiting);
  return model;
}

function addShapes(link, offset, content, selectionParts) {
  for (const collider of link.children.filter((child) => child.isURDFCollider)) {
    collider.traverse((mesh) => {
      if (mesh.isMesh) mesh.material = new THREE.MeshStandardMaterial({
        color: COLORS.collision, transparent: true, opacity: 0.55, depthWrite: false, roughness: 0.6,
      });
    });
    content.collision.push(collider);
    selectionParts.push(collider);
  }
  for (const visual of link.children.filter((child) => child.isURDFVisual)) {
    visual.scale.set(1, 1, 1);  // Replacement visuals use metres.
    visual.position.x += offset;
    content.visual.push(visual);
    selectionParts.push(visual);
  }
}

/** Fade edges as well as surfaces. The plate is already translucent in the first step. */
function fadeVisuals(visuals, fade) {
  for (const visual of visuals) {
    visual.traverse(({ material }) => {
      if (!material) return;
      const opacity = material.userData.originalOpacity ??= material.opacity;
      const transparent = fade || opacity < 1;
      if (material.transparent !== transparent) {
        material.transparent = transparent;
        material.needsUpdate = true;
      }
      material.opacity = fade ? opacity * 0.16 : opacity;
      material.depthWrite = !transparent;
    });
  }
}

function addInertia(link, size, content, selectionParts) {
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
  selectionParts.push(box);
  const dot = new THREE.Mesh(new THREE.SphereGeometry(0.004, 16, 12),
    new THREE.MeshBasicMaterial({ color: COLORS.com, transparent: true, depthTest: false }));
  dot.renderOrder = 10;
  frame.add(dot);
  content.com.push(dot);
  selectionParts.push(dot);
}

function buildLayers(model, data) {
  const content = Object.fromEntries(data.layers.map(({ id }) => [id, []]));
  const linkParts = new Map();
  for (const link of Object.values(model.links)) {
    const selectionParts = [];
    linkParts.set(link.name, selectionParts);
    addShapes(link, data.visualOffsets[link.name] ?? 0, content, selectionParts);
    const size = data.links[link.name].box;
    if (size) addInertia(link, size, content, selectionParts);
    const axes = new THREE.AxesHelper(AXIS_LENGTH);
    axes.material.depthTest = false;
    axes.renderOrder = 15;
    link.add(axes);  // On the link itself, so the axes turn with the link
    content.frames.push(axes);
  }
  return { content, linkParts };
}

/** Set up the canvas, lighting, ground grid and camera for one view. */
function createScene() {
  const canvas = document.createElement('canvas');
  canvas.className = 'ix-canvas';
  canvas.setAttribute('role', 'img');
  canvas.tabIndex = 0;
  canvas.setAttribute('aria-describedby', 'urdf-camera-help');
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
  controls.mouseButtons.MIDDLE = THREE.MOUSE.PAN;
  controls.minDistance = 0.06;
  controls.maxDistance = 3;
  controls.touches = { ONE: THREE.TOUCH.ROTATE, TWO: THREE.TOUCH.DOLLY_PAN };
  return { canvas, renderer, scene, camera, controls };
}

/** Keep the small offsets that give the two pole views their forward-up heading. */
function faceDirection({ normal, label }, data) {
  if (!normal.z) return normal;
  const view = data.views.find((preset) => preset.label === label);
  const target = new THREE.Vector3().fromArray(data.cameraTarget);
  return new THREE.Vector3().fromArray(view.position).sub(target);
}

/** Check the horizontal word against both pairs of projected edges. */
function cubeLabelFits(text, square) {
  const box = text.getBBox();
  const toSquare = square.transform.baseVal.getItem(0).matrix.inverse();
  for (const horizontal of [box.x, box.x + box.width]) {
    for (const vertical of [box.y, box.y + box.height]) {
      const corner = new DOMPoint(horizontal, vertical).matrixTransform(toSquare);
      if (!square.isPointInFill(corner)) return false;
    }
  }
  return true;
}

/** Project the square around its horizontal name. SVG's vertical axis points down. */
function drawCubeFace(face, inverse) {
  const { group, square, text, normal, up, right } = face;
  const center = normal.clone().applyQuaternion(inverse).multiplyScalar(CUBE_HALF_SIDE);
  // The narrowest projected diameter is twice the center's depth in SVG units.
  const edgeOn = center.z < 0.5;
  group.style.display = edgeOn ? 'none' : '';
  if (edgeOn) return;
  const across = right.clone().applyQuaternion(inverse);
  const above = up.clone().applyQuaternion(inverse);
  group.setAttribute('transform', `translate(${center.x} ${-center.y})`);
  square.setAttribute('transform', `matrix(${across.x} ${-across.y} ${-above.x} ${above.y} 0 0)`);
  // Keep the word measurable while hidden. The title still names a thin face on hover.
  text.style.visibility = cubeLabelFits(text, square) ? '' : 'hidden';
}

/** Use the painted squares themselves as the pointer targets. */
function createViewCube(data) {
  const element = (name) => document.createElementNS('http://www.w3.org/2000/svg', name);
  const svg = element('svg');
  svg.setAttribute('class', 'ix-view-cube');
  svg.setAttribute('viewBox', '-56 -56 112 112');
  svg.setAttribute('aria-hidden', 'true');
  svg.setAttribute('focusable', 'false');
  const faces = new Map();
  for (const [label, axis] of Object.entries(data.cubeNormals)) {
    const normal = new THREE.Vector3().fromArray(axis);
    const up = normal.z ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 0, 1);
    const right = up.clone().cross(normal);
    const group = element('g');
    const square = element('rect');
    const text = element('text');
    const title = element('title');
    title.textContent = text.textContent = label;
    // Leave a gap between adjacent targets at edges and corners.
    const halfWidth = CUBE_HALF_SIDE - 1;
    square.setAttribute('x', -halfWidth);
    square.setAttribute('y', -halfWidth);
    square.setAttribute('width', 2 * halfWidth);
    square.setAttribute('height', 2 * halfWidth);
    group.append(title, square, text);
    svg.append(group);
    faces.set(square, { label, normal, up, right, group, square, text });
  }
  function draw(camera) {
    if (!svg.clientWidth) return;
    const inverse = camera.quaternion.clone().invert();
    for (const face of faces.values()) drawCubeFace(face, inverse);
  }
  return { svg, faces, draw };
}

/** Orbit around the target even between opposite views. A straight line would cross the robot. */
function cameraMotion(camera, controls, model, requestRender) {
  const bounds = new THREE.Box3().setFromObject(model).expandByScalar(camera.near);
  const xAxis = new THREE.Vector3(1, 0, 0);
  const halfHeightAtUnitDistance = Math.tan(THREE.MathUtils.degToRad(camera.fov / 2));
  const durationMs = 260;
  let motion = null;
  let updating = false;

  // THREE.Spherical uses y up. DiffBot uses z up.
  function orbit(offset) {
    return new THREE.Spherical().setFromCartesianCoords(offset.x, offset.z, -offset.y);
  }
  function currentOrbit() {
    return orbit(camera.position.clone().sub(controls.target));
  }
  function place(target, angles) {
    controls.target.copy(target);
    camera.position.setFromSpherical(angles).applyAxisAngle(xAxis, Math.PI / 2).add(target);
  }
  function move(target, angles, { immediate, framesRobot, turning }) {
    const start = currentOrbit();
    const turn = angles.theta - start.theta;
    start.theta = angles.theta - Math.atan2(Math.sin(turn), Math.cos(turn));
    // At an exact pole the Cartesian offset loses the horizontal heading.
    angles.makeSafe();
    angles.radius = THREE.MathUtils.clamp(angles.radius, controls.minDistance, controls.maxDistance);
    motion = {
      start, origin: controls.target.clone(), target, angles, framesRobot, turning,
      time: performance.now(),
    };
    if (immediate || reducedMotion()) {
      advance(1);
      update();
    }
    requestRender();
  }
  function advance(progress) {
    const { start, origin, target, angles } = motion;
    const eased = THREE.MathUtils.smoothstep(progress, 0, 1);
    const angle = (key) => THREE.MathUtils.lerp(start[key], angles[key], eased);
    const center = origin.clone().lerp(target, eased);
    if (!origin.equals(target)) controls.cursor.copy(center);
    place(center, new THREE.Spherical(angle('radius'), angle('phi'), angle('theta')));
    if (progress >= 1) motion = null;
  }

  // Allow a close look from the outside, including when orbiting around an off-center link.
  function update() {
    if (motion) advance(reducedMotion() ? 1 : (performance.now() - motion.time) / durationMs);
    const halfHeight = controls.getDistance() * halfHeightAtUnitDistance;
    controls.maxTargetRadius = Math.min(0.1, halfHeight * 0.8);
    updating = true;
    controls.update();
    updating = false;
    if (bounds.containsPoint(camera.position)) {
      const direction = camera.position.clone().sub(controls.target).normalize();
      const outward = new THREE.Ray(camera.position.clone(), direction);
      outward.intersectBox(bounds, camera.position);
    }
    if (motion) requestRender();
  }
  function stop() {
    motion = null;
  }
  function pause() {
    const pending = motion;
    stop();
    return function resume() {
      motion = pending;
      requestRender();
    };
  }
  controls.addEventListener('start', stop);
  // OrbitControls can emit change on every clamp at the zoom limit.
  controls.addEventListener('change', () => {
    if (!updating) requestRender();
  });

  function preset(position, target, immediate) {
    const center = new THREE.Vector3().fromArray(target);
    const angles = orbit(new THREE.Vector3().fromArray(position).sub(center));
    move(center, angles, { immediate, framesRobot: true, turning: true });
  }
  function turnToDirection(direction) {
    const angles = orbit(direction);
    angles.radius = currentOrbit().radius;
    move(controls.target.clone(), angles, { turning: true });
  }
  function drag(deltaX, deltaY) {
    const angles = currentOrbit();
    const radiansPerPixel = 2 * Math.PI * controls.rotateSpeed / controls.domElement.clientHeight;
    angles.theta -= deltaX * radiansPerPixel;
    angles.phi -= deltaY * radiansPerPixel;
    move(controls.target.clone(), angles, { immediate: true, turning: true });
  }
  function adjust(key) {
    const angles = motion ? motion.angles.clone() : currentOrbit();
    // Turn from the displayed heading. A held key can push a queued turn past 180°.
    if (motion && (key === 'ArrowLeft' || key === 'ArrowRight')) angles.theta = currentOrbit().theta;
    const turn = Math.PI / 8;
    switch (key) {
      case 'ArrowLeft': angles.theta -= turn; break;
      case 'ArrowRight': angles.theta += turn; break;
      case 'ArrowUp': angles.phi -= turn; break;
      case 'ArrowDown': angles.phi += turn; break;
      // On some keyboards + shares its key with = and needs Shift.
      case '+': case '=': angles.radius *= 0.8; break;
      case '-': angles.radius *= 1.25; break;
    }
    // A zoom during a turn inherits the destination heading.
    const turning = key.startsWith('Arrow') || motion?.turning;
    move((motion?.target ?? controls.target).clone(), angles, { turning });
  }
  function fit(box = bounds) {
    const sphere = box.getBoundingSphere(new THREE.Sphere());
    const halfAngle = Math.atan(halfHeightAtUnitDistance);
    const angles = currentOrbit();
    angles.radius = 1.08 * sphere.radius / Math.sin(halfAngle);
    move(sphere.center, angles, { framesRobot: box === bounds });
  }
  return {
    update, preset, turnToDirection, drag, adjust, fit, stop, pause,
    get framesRobot() { return motion?.framesRobot; },
    get turning() { return motion?.turning; },
  };
}

export async function openExplorer(root, data, dataUrl, partCache) {
  const find = (selector) => root.querySelector(selector);
  const findAll = (selector) => [...root.querySelectorAll(selector)];
  const stage = find('.ix-stage'), view = find('.ix-view3d'), explorer = find('.ix-explorer');
  const wheels = find('.ix-wheels');
  const state = { layers: new Set(), selected: null, enlarged: false };
  let focusedLink = null;
  let animationRequest = 0;

  const { canvas, renderer, scene, camera, controls } = createScene();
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

  // Draw only when something changed or a camera move is in progress.
  function render() {
    animationRequest = 0;
    motion.update();
    renderer.render(scene, camera);
    cube.draw(camera);
    placeLabels();
  }
  function requestRender() {
    if (!animationRequest) animationRequest = requestAnimationFrame(render);
  }

  // --- The robot -----------------------------------------------------------------------------
  const selectionBox = new THREE.Box3Helper(new THREE.Box3(), COLORS.selected);
  selectionBox.material.depthTest = false;
  selectionBox.renderOrder = 20;
  selectionBox.visible = false;
  scene.add(selectionBox);

  let model;
  try {
    model = await loadRobotModel(data, dataUrl, partCache);
  } catch (error) {
    controls.dispose();
    renderer.dispose();
    throw error;
  }
  const { content, linkParts } = buildLayers(model, data);
  scene.add(model);
  const motion = cameraMotion(camera, controls, model, requestRender);
  const cube = createViewCube(data);

  // --- Layers --------------------------------------------------------------------------------
  function applyLayers() {
    const overlay = [...state.layers].some((layer) => layer !== 'visual');
    for (const [layer, objects] of Object.entries(content)) {
      for (const object of objects) object.visible = state.layers.has(layer);
    }
    fadeVisuals(content.visual, overlay);
    for (const box of findAll('[data-layer]')) box.checked = state.layers.has(box.dataset.layer);
    updateSelection();
    if (focusedLink) focusLink();
  }

  function showExplanation(step) {
    for (const button of findAll('[data-step]')) {
      button.setAttribute('aria-pressed', String(button.dataset.step === step?.id));
    }
    for (const text of findAll('[data-step-text]')) text.hidden = text.dataset.stepText !== step?.id;
  }

  function showStep(step) {
    cancelGestures();
    showExplanation(step);
    state.layers = new Set(step.layers);
    changeSubject(step.select);
    applyLayers();
    frameLesson();
    showInfo();
  }

  function frameLesson() {
    // A link fit already follows the layers. A whole-robot move will show the new subject.
    if (!state.selected || focusedLink || motion.framesRobot) return;
    // A zoom can still crop the same link after the lesson starts.
    if (motion.turning) markView(null);
    motion.stop();
    if (!inView(linkBounds())) focusLink();
  }

  // --- Selection -----------------------------------------------------------------------------
  function changeSubject(name) {
    if (name === state.selected) return;
    if (focusedLink) motion.stop();
    focusedLink = null;
    state.selected = name;
    cancelGestures();
  }

  function updateSelection() {
    const link = state.selected && model.links[state.selected];
    nameCanvas();
    find('.ix-focus').disabled = !link;
    const explainCaster = state.layers.size > 1 || data.casterLinks.includes(state.selected);
    find('.ix-caster-note').hidden = !state.layers.has('visual') || !explainCaster;
    selectionBox.visible = false;
    label.hidden = true;
    for (const marker of axisLabels) marker.hidden = true;
    for (const button of findAll('.ix-tree button')) button.setAttribute('aria-pressed', String(button.dataset.link === state.selected));
    if (link) {
      scene.updateMatrixWorld(true);
      const box = new THREE.Box3();
      for (const part of linkParts.get(link.name)) if (part.visible) box.expandByObject(part);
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

  // Measure the cube in the same canvas coordinates as the projected labels.
  function cubeBounds() {
    const corner = cube.svg.getBoundingClientRect();
    if (!corner.width) return new THREE.Box2();
    const drawing = canvas.getBoundingClientRect();
    return new THREE.Box2(
      new THREE.Vector2(corner.left - drawing.left, corner.top - drawing.top),
      new THREE.Vector2(corner.right - drawing.left, corner.bottom - drawing.top),
    );
  }

  function moveLabelsClearOfCube(labels, diameter, spacing) {
    const corner = cubeBounds();
    const size = new THREE.Vector2(diameter, diameter);
    const inset = CUBE_LABEL_GAP + diameter / 2;
    for (const { center, tip, marker } of labels) {
      if (!corner.intersectsBox(new THREE.Box2().setFromCenterAndSize(center, size))) continue;
      // Try the closer edge first. Keep the letter within one diameter of its own tip.
      const options = [
        new THREE.Vector2(corner.min.x - inset, center.y),
        new THREE.Vector2(center.x, corner.max.y + inset),
      ];
      options.sort((first, second) => first.distanceTo(tip) - second.distanceTo(tip));
      const besideTip = options.find((point) => point.distanceTo(tip) <= diameter && labels.every(
        (other) => other.marker === marker || other.marker.hidden || point.distanceTo(other.center) >= spacing,
      ));
      if (besideTip) center.copy(besideTip);
      else marker.hidden = true;
    }
  }

  function placeAxisLabels(link, origin) {
    for (const marker of axisLabels) marker.hidden = false;
    const bounds = axisLabels[0].getBoundingClientRect();
    const diameter = Math.max(bounds.width, bounds.height);
    const labels = [];
    axisLabels.forEach((marker, index) => {
      const end = new THREE.Vector3().setComponent(index, AXIS_LENGTH);
      const tip = project(link.localToWorld(end));
      // project leaves the normalized depth in end.z, including points behind the camera.
      marker.hidden = Math.abs(end.z) > 1 || tip.x < 0 || tip.x > view.clientWidth ||
        tip.y < 0 || tip.y > view.clientHeight;
      if (marker.hidden) return;
      const center = tip.clone().sub(origin).setLength(diameter / 2).add(tip);
      labels.push({ marker, tip, center });
    });
    const gap = 2.1;  // Leave 2 px after the browser rounds the label positions.
    const spacing = diameter + gap;
    separateLabels(labels.map(({ center }) => center), spacing);
    moveLabelsClearOfCube(labels, diameter, spacing);
    for (const { marker, center } of labels) {
      marker.style.left = `${center.x}px`;
      marker.style.top = `${center.y}px`;
    }
  }

  function placeLabels() {
    const link = state.selected && model.links[state.selected];
    if (!link || label.hidden) return;
    // The caster mesh can sit entirely behind its frame. Keep the name by the selection.
    const showFrames = state.layers.has('frames');
    const followCaster = !showFrames && state.layers.has('visual') && data.casterLinks.includes(link.name);
    const point = new THREE.Vector3();
    const origin = project(followCaster ? selectionBox.box.getCenter(point) : link.getWorldPosition(point));
    if (showFrames) {
      // Keep the link name clear of the three moving labels around the origin.
      label.style.left = label.style.top = '4px';
      placeAxisLabels(link, origin);
      return;
    }
    const width = label.offsetWidth, height = label.offsetHeight;
    const center = new THREE.Vector2(
      THREE.MathUtils.clamp(origin.x + 8, 4, view.clientWidth - width - 4) + width / 2,
      THREE.MathUtils.clamp(origin.y - height - 6, 4, view.clientHeight - height - 4) + height / 2,
    );
    const corner = cubeBounds();
    const name = new THREE.Box2().setFromCenterAndSize(center, new THREE.Vector2(width, height));
    if (corner.intersectsBox(name)) center.x = corner.min.x - width / 2 - CUBE_LABEL_GAP;
    label.style.left = `${center.x - width / 2}px`;
    label.style.top = `${center.y - height / 2}px`;
  }

  function select(name) {
    changeSubject(name);
    updateSelection();
    showInfo();
  }

  function nameCanvas() {
    const help = state.enlarged
      ? 'Choose a link under Links to hear its values.'
      : 'The table lists each link’s parent, joint type, mass and shapes.';
    const subject = state.selected
      ? `, link ${state.selected} selected. Its values are under Selected link.`
      : `. ${help}`;
    canvas.setAttribute('aria-label', `DiffBot's URDF in 3D${subject}`);
  }

  function showInfo() {
    const info = find('.ix-info');
    const link = state.selected && model.links[state.selected];
    if (!link) {
      info.innerHTML = '<p>Choose a link in the list, or click a part in the 3D view.</p>';
      return;
    }
    const rows = [];
    const labels = data.linkLabels;
    const position = link.getWorldPosition(new THREE.Vector3());
    rows.push([labels.frame, `x ${millimetres(position.x)}, y ${millimetres(position.y)}, z ${millimetres(position.z)} mm from <code>${model.name}</code>`]);
    rows.push([labels.axes, `${orientation(link, data.axes)} Directions use x, y, z in <code>${model.name}</code>.`]);
    const joint = link.parent && link.parent.isURDFJoint ? link.parent : null;
    if (joint) {
      const axis = joint.jointType === 'fixed' ? '' : `, turns about ${joint.axis.toArray().map((value) => +value.toFixed(2)).join(' ')}`;
      rows.push([labels.joint, `<code>${joint.name}</code>, ${joint.jointType}${axis}, on <code>${joint.parent.name}</code>`]);
    } else {
      rows.push([labels.joint, 'none (root link)']);
    }
    const details = data.links[link.name];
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
    find('.ix-tree').innerHTML = `<ul>${list(model)}</ul>`;
    for (const button of findAll('.ix-tree button')) {
      button.addEventListener('click', () => {
        select(button.dataset.link);
        // The caster note can push a focused tree button below the fold.
        if (state.enlarged) button.scrollIntoView({ block: 'nearest' });
      });
    }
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

  function markView(id) {
    for (const button of findAll('[data-view]')) {
      button.setAttribute('aria-pressed', String(button.dataset.view === id));
    }
  }
  function setView(preset = data.views[0], immediate = false) {
    cancelGestures();
    focusedLink = null;
    motion.preset(preset.position, data.cameraTarget, immediate);
    markView(preset.id);
  }
  function linkBounds() {
    const box = selectionBox.box.clone();
    if (state.layers.has('frames')) {
      const axes = content.frames.find((frame) => frame.parent === model.links[state.selected]);
      box.expandByObject(axes);
    }
    return box;
  }
  function inView(box) {
    camera.updateMatrixWorld();
    const projection = camera.projectionMatrix.clone().multiply(camera.matrixWorldInverse);
    const { min, max } = box.applyMatrix4(projection);
    return min.x >= -1 && min.y >= -1 && min.z >= -1 && max.x <= 1 && max.y <= 1 && max.z <= 1;
  }
  function fitView(box) {
    cancelGestures();
    // A fit keeps the present direction, even halfway to a named view.
    if (motion.turning) markView(null);
    focusedLink = box ? state.selected : null;
    motion.fit(box);
  }
  function focusLink() {
    if (state.selected) fitView(linkBounds());
  }
  function showWholeRobot() {
    fitView();
    find('.ix-announce').textContent = 'Fitting the whole robot.';
  }
  function zoomToLink() {
    focusLink();
    find('.ix-announce').textContent = `Zoom to ${state.selected}.`;
  }
  function cameraKey(key) {
    if (key === '0') showWholeRobot();
    else {
      cancelGestures();
      focusedLink = null;
      if (key.startsWith('Arrow')) markView(null);
      motion.adjust(key);
    }
  }
  function connectCameraButtons() {
    for (const preset of data.views) {
      find(`[data-view="${preset.id}"]`).addEventListener('click', () => {
        setView(preset);
        find('.ix-announce').textContent = `${preset.label} view.`;
      });
    }
    for (const button of findAll('[data-turn], [data-zoom]')) {
      const key = button.dataset.turn ?? (button.dataset.zoom === '1' ? '+' : '-');
      button.addEventListener('click', () => cameraKey(key));
    }
    find('.ix-whole').addEventListener('click', showWholeRobot);
    find('.ix-focus').addEventListener('click', () => {
      zoomToLink();
      if (!state.enlarged) {
        canvas.focus({ preventScroll: true });
        find('.ix-drawing').scrollIntoView({ block: 'center' });
      }
    });
    canvas.addEventListener('keydown', (event) => {
      if (event.ctrlKey || event.metaKey || event.altKey) return;
      if (!['ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown', '+', '=', '-', '0'].includes(event.key)) return;
      event.preventDefault();
      cameraKey(event.key);
    });
    controls.addEventListener('start', () => {
      cancelCubePress();
      focusedLink = null;
      markView(null);
    });
  }

  function cancelGestures() {
    cancelCubePress();
    cancelInlineTouch();
  }

  function connectViewCube() {
    const { svg, faces } = cube;
    let press = null;
    let hovered = null;

    function highlight(square) {
      if (hovered === square) return;
      hovered?.classList.remove('ix-hover');
      hovered = square;
      hovered?.classList.add('ix-hover');
    }
    function cancelCubePress() {
      highlight(null);
      if (!press) return;
      const { pointerId } = press.start;
      press = null;
      if (svg.hasPointerCapture(pointerId)) svg.releasePointerCapture(pointerId);
    }
    function startPress(event) {
      const face = faces.get(event.target);
      if (!face || press || !event.isPrimary || event.button !== 0) return;
      event.preventDefault();
      cancelInlineTouch();
      motion.stop();
      svg.setPointerCapture(event.pointerId);
      press = { face, start: event, lastDrag: null };
      focusedLink = null;
      markView(null);
    }
    function dragCube(event) {
      if (!press.lastDrag && pointerDistance(press.start, event) <= PICK_TOLERANCE) return;
      const last = press.lastDrag ?? press.start;
      if (!pointerDistance(last, event)) return;
      press.lastDrag = event;
      highlight(null);
      motion.drag(event.clientX - last.clientX, event.clientY - last.clientY);
    }
    function chooseFace(face) {
      motion.turnToDirection(faceDirection(face, data));
      find('.ix-announce').textContent = `${face.label} view.`;
    }
    function releasePress(event) {
      if (event.pointerId !== press?.start.pointerId) return;
      if (event.type === 'pointerup' && svg.clientWidth) {
        dragCube(event);
        if (!press.lastDrag) chooseFace(press.face);
      }
      cancelCubePress();
    }
    svg.addEventListener('pointerdown', startPress);
    svg.addEventListener('pointermove', (event) => {
      if (!press) highlight(faces.get(event.target)?.square);
      else if (event.pointerId === press.start.pointerId) dragCube(event);
    });
    svg.addEventListener('pointerleave', () => highlight(null));
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      svg.addEventListener(type, releasePress);
    }
    return cancelCubePress;
  }

  function updateCameraHelp() {
    const touch = matchMedia('(pointer: coarse)').matches;
    const zoom = state.enlarged ? 'Scroll' : 'Ctrl + scroll';
    const turn = state.enlarged ? 'Drag' : 'Swipe sideways';
    const fingers = state.enlarged ? 'Use two fingers to zoom or pan.' : 'Swipe vertically to scroll.';
    const cubeHelp = cube.svg.clientWidth
      ? ' Click a cube face to look from that side. Drag the cube to turn.' : '';
    const mouse = 'Drag to turn. Right-drag or middle-drag to pan. Shift+middle-drag to turn. '
      + `${zoom} to zoom. Double-click a part to zoom in.${cubeHelp}`;
    const gestures = `${turn} to turn. ${fingers} Double-tap a part to zoom in.`;
    find('.ix-gestures').textContent = touch ? gestures : mouse;
  }

  function connectLayerControls() {
    for (const step of data.steps) {
      find(`[data-step="${step.id}"]`).addEventListener('click', () => showStep(step));
    }
    for (const box of findAll('[data-layer]')) {
      box.addEventListener('change', () => {
        cancelGestures();
        showExplanation(null);
        if (box.checked) state.layers.add(box.dataset.layer); else state.layers.delete(box.dataset.layer);
        applyLayers();
      });
    }
  }

  function turnWheels() {
    const angle = Number(wheels.value);
    for (const name of data.wheelJoints) model.joints[name].setJointValue(THREE.MathUtils.degToRad(angle));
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

  function linkAt(event) {
    const box = canvas.getBoundingClientRect();
    const pointer = new THREE.Vector2(
      (event.clientX - box.left) / box.width * 2 - 1,
      1 - (event.clientY - box.top) / box.height * 2,
    );
    const ray = new THREE.Raycaster();
    ray.setFromCamera(pointer, camera);
    // Dots draw over the other shapes, so a visible dot gets the first chance at a hit.
    const dots = content.com.filter((dot) => dot.visible);
    const hit = ray.intersectObjects(dots, false)[0] ?? pickShape(ray);
    let link = hit?.object;
    while (link && !link.isURDFLink) link = link.parent;
    return link?.name ?? null;
  }

  function connectPicking() {
    let pressed = null;
    let previousTap = null;
    let beforeTouch = null;
    const inlineTouch = (event) => !state.enlarged && event.isPrimary && event.pointerType === 'touch';

    function saveInlineView() {
      controls.saveState();
      const preset = find('[data-view][aria-pressed="true"]');
      beforeTouch = {
        selected: state.selected, focusedLink, view: preset?.dataset.view, resume: motion.pause(),
      };
    }

    // End the tentative drag before a new command reads the camera or the page takes the swipe.
    function cancelInlineTouch() {
      if (!beforeTouch) return;
      const saved = beforeTouch;
      beforeTouch = null;
      pressed = previousTap = null;
      // OrbitControls.reset also ends rotation, so later moves of this finger cannot tilt the view.
      controls.reset();
      if (saved.selected !== state.selected) return;
      focusedLink = saved.focusedLink;
      markView(saved.view);
      saved.resume();
    }

    // Capture the view before OrbitControls starts a possible drag.
    canvas.addEventListener('pointerdown', (event) => {
      if (inlineTouch(event)) saveInlineView();
      // A second finger cancels picking for the entire pinch or pan.
      pressed = event.isPrimary && event.button === 0 ? event : null;
      if (!pressed) previousTap = null;
    }, { capture: true });
    canvas.addEventListener('pointercancel', (event) => {
      // The finger can move the camera a little before the page takes over scrolling.
      if (inlineTouch(event)) cancelInlineTouch();
      if (event.isPrimary) beforeTouch = null;
      pressed = previousTap = null;
    });
    canvas.addEventListener('pointermove', (event) => {
      if (pressed && pointerDistance(pressed, event) > PICK_TOLERANCE) pressed = previousTap = null;
    });
    canvas.addEventListener('pointerup', (event) => {
      if (event.isPrimary) beforeTouch = null;
      if (!pressed || pressed.pointerId !== event.pointerId) return;
      pressed = null;
      const name = linkAt(event);
      const repeat = name && name === state.selected && previousTap
        && previousTap.pointerType === event.pointerType
        && event.timeStamp - previousTap.timeStamp < 400 && pointerDistance(previousTap, event) < 20;
      select(name);
      if (repeat) zoomToLink();
      previousTap = repeat ? null : event;
    });
    return cancelInlineTouch;
  }

  function pickShape(ray) {
    const visible = [];
    for (const layer of ['visual', 'collision', 'inertia']) {
      for (const object of content[layer]) {
        object.traverseVisible((mesh) => { if (mesh.isMesh) visible.push(mesh); });
      }
    }
    // A motor visible through the plate should be selectable from above.
    const hits = ray.intersectObjects(visible, false);
    return hits.find((hit) => !hit.object.userData.acrylic) ?? hits[0];
  }

  // Enlarge: the whole stage in a dialog that fills the window, where the wheel zooms directly
  const dialog = document.createElement('dialog');
  dialog.className = 'ix-dialog';
  dialog.setAttribute('aria-label', 'URDF explorer');
  root.append(dialog);
  const home = document.createComment('stage');
  const enlarge = find('.ix-enlarge');
  const settings = find('.ix-settings');
  let pageLayersOpen = false;
  function enlargeView() {
    cancelCubePress();
    pageLayersOpen = settings.open;
    settings.open = true;
    stage.before(home);
    dialog.append(stage);
    state.enlarged = true;
    nameCanvas();
    canvas.style.touchAction = 'none';
    explorer.tabIndex = 0;
    explorer.setAttribute('role', 'region');
    explorer.setAttribute('aria-label', 'Steps, layers and links');
    enlarge.textContent = 'Close';
    dialog.showModal();
    explorer.scrollTop = 0;
    enlarge.focus({ preventScroll: true });
    resize();
  }

  function returnToPage() {
    if (!state.enlarged) return;
    cancelCubePress();
    const focused = stage.contains(document.activeElement) ? document.activeElement : enlarge;
    dialog.close();
    home.replaceWith(stage);
    state.enlarged = false;
    nameCanvas();
    canvas.style.touchAction = 'pan-y';
    settings.open = pageLayersOpen;
    explorer.removeAttribute('tabindex');
    explorer.removeAttribute('role');
    explorer.removeAttribute('aria-label');
    enlarge.textContent = 'Enlarge';
    resize();
    // A layer checkbox can be hidden again when the page's disclosure closes.
    if (!settings.open && settings.contains(focused)) settings.querySelector('summary').focus();
    else if (focused === explorer) enlarge.focus();
    else focused.focus();
  }

  enlarge.addEventListener('click', () => state.enlarged ? returnToPage() : enlargeView());
  dialog.addEventListener('keydown', (event) => {
    if (event.ctrlKey || event.metaKey || event.altKey || event.shiftKey) return;
    if (event.target.matches('input, select, textarea') || event.target.isContentEditable) return;
    // Keep the theme's page navigation and search shortcuts inside the dialog.
    if (['p', ',', 'n', '.', 'f', 's', '/'].includes(event.key)) event.stopPropagation();
  });
  dialog.addEventListener('cancel', (event) => { event.preventDefault(); returnToPage(); });
  window.addEventListener('beforeprint', returnToPage);

  function resize() {
    if (!cube.svg.clientWidth) cancelCubePress();
    updateCameraHelp();
    const width = view.clientWidth, height = view.clientHeight;
    if (!width || !height) return;
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    // Keep the poster framing at 3:2 and both wheels in sight on a tall canvas.
    camera.zoom = Math.min(1, camera.aspect / 1.15);
    camera.updateProjectionMatrix();
    requestRender();
  }
  const observer = new ResizeObserver(resize);

  canvas.addEventListener('webglcontextlost', (event) => {
    event.preventDefault();
    const status = find('.ix-status');
    status.hidden = false;
    status.textContent = 'The 3D view stopped. Reload the page to try again or open "All DiffBot links".';
  });

  // --- Start ---------------------------------------------------------------------------------
  find('.ix-render').append(canvas, label, ...axisLabels, hint, cube.svg);
  // The controls listen for the Ctrl key on the canvas's document, which they only find now
  // that the canvas is in the page. Connecting again also resets the touch behavior
  controls.disconnect();
  controls.connect();
  canvas.style.touchAction = 'pan-y';
  connectCameraButtons();
  connectLayerControls();
  connectWheelControls();
  const cancelInlineTouch = connectPicking();
  const cancelCubePress = connectViewCube();
  find('.ix-camera').hidden = false;
  explorer.hidden = false;
  find('.ix-view3d-start').hidden = true;
  observer.observe(view);
  observer.observe(cube.svg);
  resize();
  setView(data.views[0], true);
  buildTree();
  wheels.value = wheels.defaultValue;
  turnWheels();
  showStep(data.steps[0]);
  cancelAnimationFrame(animationRequest);
  render();
  find('.ix-poster').hidden = true;

  return {
    debug: () => ({ model, content, state, camera, target: controls.target, selectionBox }),
  };
}
