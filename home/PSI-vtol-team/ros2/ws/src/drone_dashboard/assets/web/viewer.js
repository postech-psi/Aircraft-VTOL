import * as THREE from './three.module.min.js';
import { ColladaLoader } from './ColladaLoader.js';

const container = document.getElementById('scene');
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xf7f9fc);
scene.fog = new THREE.Fog(0xf7f9fc, 14, 38);

const camera = new THREE.PerspectiveCamera(43, 1, 0.01, 500);
camera.up.set(0, 0, 1);

const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: 'high-performance' });
renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
if ('outputColorSpace' in renderer) renderer.outputColorSpace = THREE.SRGBColorSpace;
container.appendChild(renderer.domElement);

scene.add(new THREE.HemisphereLight(0xf8fbff, 0x475569, 1.45));
const keyLight = new THREE.DirectionalLight(0xffffff, 2.1);
keyLight.position.set(4, -5, 8);
keyLight.castShadow = true;
scene.add(keyLight);

const grid = new THREE.GridHelper(30, 60, 0x94a3b8, 0xd7dde6);
grid.rotation.x = Math.PI / 2;
grid.material.transparent = true;
grid.material.opacity = 0.68;
scene.add(grid);

const worldAxes = new THREE.AxesHelper(1.35);
scene.add(worldAxes);

function axisLabel(text, color, position) {
  const canvas = document.createElement('canvas');
  canvas.width = 128;
  canvas.height = 64;
  const ctx = canvas.getContext('2d');
  ctx.font = '700 42px Segoe UI';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillStyle = color;
  ctx.fillText(text, 64, 32);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({ map: texture, transparent: true, depthTest: false }));
  sprite.position.copy(position);
  sprite.scale.set(0.32, 0.16, 1);
  scene.add(sprite);
}

axisLabel('X', '#dc2626', new THREE.Vector3(1.55, 0, 0));
axisLabel('Y', '#15803d', new THREE.Vector3(0, 1.55, 0));
axisLabel('Z', '#2563eb', new THREE.Vector3(0, 0, 1.55));

const vehicleRoot = new THREE.Group();
const modelRoot = new THREE.Group();
vehicleRoot.add(modelRoot);
scene.add(vehicleRoot);

const bodyAxes = new THREE.AxesHelper(0.65);
vehicleRoot.add(bodyAxes);

const rateGroup = new THREE.Group();
vehicleRoot.add(rateGroup);
const rateArrows = [
  new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.4, 0xdc2626, 0.11, 0.07),
  new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), 0.4, 0x16a34a, 0.11, 0.07),
  new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.4, 0x2563eb, 0.11, 0.07),
];
rateArrows.forEach((arrow) => rateGroup.add(arrow));

const trailMaterial = new THREE.LineBasicMaterial({ color: 0x0891b2, transparent: true, opacity: 0.72 });
let trailPoints = [];
let trail = new THREE.Line(new THREE.BufferGeometry(), trailMaterial);
scene.add(trail);
let modelRevision = 0;

function applyPose(object, pose) {
  if (!pose) return;
  const p = pose.position || [0, 0, 0];
  const r = pose.rotation || [0, 0, 0];
  object.position.set(Number(p[0]) || 0, Number(p[1]) || 0, Number(p[2]) || 0);
  object.rotation.order = 'ZYX';
  object.rotation.set(Number(r[0]) || 0, Number(r[1]) || 0, Number(r[2]) || 0);
}

function geometryFor(item) {
  const geometry = item.geometry || {};
  if (geometry.type === 'box' || geometry.type === 'mesh_fallback') {
    const size = geometry.size || [0.2, 0.2, 0.1];
    return new THREE.BoxGeometry(Math.max(size[0], 0.005), Math.max(size[1], 0.005), Math.max(size[2], 0.005));
  }
  if (geometry.type === 'cylinder') {
    const shape = new THREE.CylinderGeometry(geometry.radius || 0.1, geometry.radius || 0.1, geometry.length || 0.05, 32);
    shape.rotateX(Math.PI / 2);
    return shape;
  }
  if (geometry.type === 'sphere') return new THREE.SphereGeometry(geometry.radius || 0.1, 28, 18);
  return new THREE.BoxGeometry(0.2, 0.2, 0.1);
}

function disposeChildren(root) {
  root.traverse((node) => {
    if (node.geometry) node.geometry.dispose();
    if (node.material) {
      const materials = Array.isArray(node.material) ? node.material : [node.material];
      materials.forEach((material) => material.dispose());
    }
  });
  while (root.children.length) root.remove(root.children[0]);
}

function loadSdfModel(data) {
  modelRevision += 1;
  const revision = modelRevision;
  disposeChildren(modelRoot);
  const links = new Map();
  (data.visuals || []).forEach((item) => {
    if (!links.has(item.link)) {
      const link = new THREE.Group();
      applyPose(link, item.linkPose);
      links.set(item.link, link);
      modelRoot.add(link);
    }
    const geometry = geometryFor(item);
    const color = (item.material && item.material.color) || [0.18, 0.35, 0.58];
    const opacity = (item.material && item.material.opacity) || 1;
    const material = new THREE.MeshStandardMaterial({
      color: new THREE.Color(color[0], color[1], color[2]),
      roughness: 0.54,
      metalness: 0.18,
      transparent: opacity < 0.99,
      opacity,
      side: THREE.DoubleSide,
    });
    if (item.geometry && item.geometry.type === 'mesh_fallback') material.color.set(0xd97706);
    const mesh = new THREE.Mesh(geometry, material);
    mesh.name = item.name || 'visual';
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    applyPose(mesh, item.pose);
    links.get(item.link).add(mesh);

    const edges = new THREE.LineSegments(
      new THREE.EdgesGeometry(geometry, 28),
      new THREE.LineBasicMaterial({ color: 0x111827, transparent: true, opacity: 0.28 }),
    );
    mesh.add(edges);

    const resolvedUri = item.geometry && item.geometry.resolvedUri;
    if (item.geometry && item.geometry.type === 'mesh_fallback' && resolvedUri && resolvedUri.toLowerCase().endsWith('.dae')) {
      const loader = new ColladaLoader();
      loader.load(resolvedUri, (collada) => {
        if (revision !== modelRevision) return;
        const object = collada.scene;
        const scale = item.geometry.scale || [1, 1, 1];
        object.scale.set(Number(scale[0]) || 1, Number(scale[1]) || 1, Number(scale[2]) || 1);
        applyPose(object, item.pose);
        object.traverse((node) => {
          if (node.isMesh) {
            node.castShadow = true;
            node.receiveShadow = true;
            if (node.material) node.material.side = THREE.DoubleSide;
          }
        });
        const parent = links.get(item.link);
        parent.add(object);
        parent.remove(mesh);
        mesh.traverse((node) => {
          if (node.geometry) node.geometry.dispose();
          if (node.material) node.material.dispose();
        });
      }, undefined, (error) => {
        console.warn(`Could not load Collada mesh ${resolvedUri}; using collision-box fallback.`, error);
      });
    }
  });
  applyPose(modelRoot, data.modelPose);
  document.getElementById('model-name').textContent = `${data.name} | ${data.path}`;

  const bounds = new THREE.Box3().setFromObject(modelRoot);
  const size = bounds.getSize(new THREE.Vector3());
  orbit.defaultDistance = Math.min(12, Math.max(1.8, Math.max(size.x, size.y, size.z) * 3.0));
  orbit.distance = orbit.defaultDistance;
}

function format(values, digits) {
  return values.map((value) => Number(value || 0).toFixed(digits)).join(', ');
}

function updateRateArrows(rates) {
  const bases = [new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1)];
  rates.forEach((rate, index) => {
    const numeric = Number(rate || 0);
    const direction = bases[index].clone().multiplyScalar(numeric < 0 ? -1 : 1);
    const length = 0.16 + Math.min(Math.abs(numeric) / 120, 1) * 0.5;
    rateArrows[index].setDirection(direction);
    rateArrows[index].setLength(length, Math.min(0.13, length * 0.32), Math.min(0.09, length * 0.22));
    rateArrows[index].visible = Math.abs(numeric) > 0.05;
  });
}

function updateTrail(position) {
  const point = new THREE.Vector3(position[0], position[1], position[2]);
  const previous = trailPoints[trailPoints.length - 1];
  if (previous && previous.distanceToSquared(point) < 0.0025) return;
  trailPoints.push(point);
  if (trailPoints.length > 400) trailPoints.shift();
  trail.geometry.dispose();
  trail.geometry = new THREE.BufferGeometry().setFromPoints(trailPoints);
}

function updateVehicleState(data) {
  const position = data.position || [0, 0, 0];
  const rpy = data.rpy || [0, 0, 0];
  const rates = data.rates || [0, 0, 0];
  const acceleration = data.acceleration || [0, 0, 0];
  vehicleRoot.position.set(position[0], position[1], position[2]);
  vehicleRoot.rotation.order = 'ZYX';
  vehicleRoot.rotation.set(
    THREE.MathUtils.degToRad(rpy[0]),
    THREE.MathUtils.degToRad(rpy[1]),
    THREE.MathUtils.degToRad(rpy[2]),
  );
  updateRateArrows(rates);
  updateTrail(position);
  document.getElementById('position').textContent = `${format(position, 2)} m`;
  document.getElementById('attitude').textContent = `${format(rpy, 1)} deg`;
  document.getElementById('rates').textContent = `${format(rates, 1)} deg/s`;
  document.getElementById('acceleration').textContent = `${format(acceleration, 2)} m/s2`;
  const connection = document.getElementById('connection');
  connection.classList.toggle('waiting', !data.connected);
  connection.textContent = data.connected ? `${data.source} | ${data.mode} | ${data.armed ? 'ARMED' : 'DISARMED'}` : 'WAITING FOR PX4';
}

const orbit = { azimuth: -0.78, elevation: 0.58, distance: 3.8, defaultDistance: 3.8, target: new THREE.Vector3() };
function resetView() {
  orbit.azimuth = -0.78;
  orbit.elevation = 0.58;
  orbit.distance = orbit.defaultDistance;
}
document.getElementById('reset-view').addEventListener('click', resetView);

let dragging = false;
let pointerX = 0;
let pointerY = 0;
renderer.domElement.addEventListener('pointerdown', (event) => {
  dragging = true;
  pointerX = event.clientX;
  pointerY = event.clientY;
  renderer.domElement.setPointerCapture(event.pointerId);
});
renderer.domElement.addEventListener('pointermove', (event) => {
  if (!dragging) return;
  orbit.azimuth -= (event.clientX - pointerX) * 0.006;
  orbit.elevation = THREE.MathUtils.clamp(orbit.elevation + (event.clientY - pointerY) * 0.006, -0.05, 1.48);
  pointerX = event.clientX;
  pointerY = event.clientY;
});
renderer.domElement.addEventListener('pointerup', () => { dragging = false; });
renderer.domElement.addEventListener('wheel', (event) => {
  event.preventDefault();
  orbit.distance = THREE.MathUtils.clamp(orbit.distance * Math.exp(event.deltaY * 0.001), 0.8, 60);
}, { passive: false });
renderer.domElement.addEventListener('dblclick', resetView);

function resize() {
  const width = Math.max(1, container.clientWidth);
  const height = Math.max(1, container.clientHeight);
  renderer.setSize(width, height, false);
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(container);
resize();

function animate() {
  requestAnimationFrame(animate);
  orbit.target.lerp(vehicleRoot.position, 0.12);
  const horizontal = Math.cos(orbit.elevation) * orbit.distance;
  camera.position.set(
    orbit.target.x + Math.cos(orbit.azimuth) * horizontal,
    orbit.target.y + Math.sin(orbit.azimuth) * horizontal,
    orbit.target.z + Math.sin(orbit.elevation) * orbit.distance,
  );
  camera.lookAt(orbit.target);
  renderer.render(scene, camera);
}
animate();

window.droneDashboard = { loadSdfModel, updateVehicleState, resetView };
