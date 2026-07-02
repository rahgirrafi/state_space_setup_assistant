/* Three.js viewport: renders the URDF and mirrors slider poses live. */

import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import { ColladaLoader } from 'three/examples/jsm/loaders/ColladaLoader.js';
import URDFLoader from 'urdf-loader';

let scene, camera, renderer, controls, robot = null;
let container, statusEl;

export function initViewer(containerEl, statusElement) {
  container = containerEl;
  statusEl = statusElement;

  scene = new THREE.Scene();
  scene.background = new THREE.Color(0xdde4ea);

  camera = new THREE.PerspectiveCamera(50, 1, 0.01, 100);
  camera.position.set(1.2, 0.9, 1.2);

  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  container.appendChild(renderer.domElement);

  controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 0.2, 0);

  const hemi = new THREE.HemisphereLight(0xffffff, 0x445566, 1.1);
  scene.add(hemi);
  const dir = new THREE.DirectionalLight(0xffffff, 1.4);
  dir.position.set(3, 6, 4);
  scene.add(dir);
  scene.add(new THREE.GridHelper(2, 20, 0x99a6b3, 0xb8c2cc));
  scene.add(new THREE.AxesHelper(0.4));

  const resize = () => {
    const w = container.clientWidth, h = container.clientHeight;
    if (!w || !h) return;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  };
  new ResizeObserver(resize).observe(container);
  resize();

  renderer.setAnimationLoop(() => {
    controls.update();
    renderer.render(scene, camera);
  });
}

function setStatus(text) {
  if (statusEl) statusEl.textContent = text;
}

export async function loadRobot() {
  if (robot) {
    scene.remove(robot);
    robot = null;
  }
  setStatus('loading robot…');

  const urdfText = await (await fetch('/api/robot/urdf')).text();
  const manager = new THREE.LoadingManager();
  const loader = new URDFLoader(manager);
  loader.packages = (pkg) => `/pkg/${pkg}`;

  const stl = new STLLoader(manager);
  const dae = new ColladaLoader(manager);
  let meshFailures = 0;
  loader.loadMeshCb = (path, mgr, done) => {
    const ext = path.split('.').pop().toLowerCase();
    if (ext === 'stl') {
      stl.load(path, (geom) => {
        const mat = new THREE.MeshStandardMaterial({
          color: 0x8899aa, metalness: 0.4, roughness: 0.55 });
        done(new THREE.Mesh(geom, mat));
      }, undefined, (err) => { meshFailures++; done(null, err); });
    } else if (ext === 'dae') {
      dae.load(path, (result) => done(result.scene),
        undefined, (err) => { meshFailures++; done(null, err); });
    } else {
      meshFailures++;
      done(null, new Error(`unsupported mesh type .${ext}`));
    }
  };

  robot = loader.parse(urdfText);
  robot.rotation.x = -Math.PI / 2;   // URDF Z-up -> three.js Y-up
  scene.add(robot);

  await new Promise((resolve) => {
    manager.onLoad = resolve;
    // If there were no meshes to load, onLoad may never fire.
    setTimeout(resolve, 4000);
  });

  // Fit camera to the robot.
  const box = new THREE.Box3().setFromObject(robot);
  if (!box.isEmpty()) {
    const size = box.getSize(new THREE.Vector3()).length() || 1;
    const center = box.getCenter(new THREE.Vector3());
    controls.target.copy(center);
    camera.position.copy(center.clone().add(
      new THREE.Vector3(size * 0.9, size * 0.7, size * 0.9)));
    camera.near = size / 100;
    camera.far = size * 20;
    camera.updateProjectionMatrix();
  }
  setStatus(meshFailures
    ? `robot loaded (${meshFailures} mesh(es) failed — showing frames only)`
    : 'robot loaded');
  return robot;
}

export function setJointValue(name, value) {
  if (robot && robot.setJointValue) robot.setJointValue(name, value);
}
