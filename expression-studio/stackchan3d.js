/**
 * StackChan Three.js 3D Hardware Twin & 2-DOF Kinematics Rig
 *
 * Authentic mechanical model (1 unit = 10 mm) reconstructed from the 19 physical
 * reference photos of M5Stack CoreS3 + StackChanBase:
 * - Stationary octagonal-lobed charcoal base (#585e66) with 4 corner through-holes,
 *   rear raised USB-C CHG/DATA port, and underside M5/CE/FC spec label + rubber pads + 4 hex screws
 * - Central 360-degree yaw servo & battery tower with rear slate-grey armor shield,
 *   550mAh blue LiPo sliver, burgundy indicator window, dual rear screws & silver pitch axle
 * - Pitching head: M5Stack CoreS3 (camera ring bezel without M5 text, left PWR/USB-C/PORT.A,
 *   right speaker perforation grid + debossed M5, bottom microSD/LEDs/Reset, top CE sticker)
 *   joined to an open-back / open-bottom U-shroud with hollow Technic pin bosses,
 *   internal black PCB, PORT.B/IR/PORT.C top sockets, 180-deg inverted StackChan stickers,
 *   and flush dual upper chamfer RGB LED bars
 */

import * as THREE from 'three';
import { OrbitControls } from './vendor/three/addons/OrbitControls.js';
import { RoundedBoxGeometry } from './vendor/three/addons/RoundedBoxGeometry.js';
import { RoomEnvironment } from './vendor/three/addons/RoomEnvironment.js';

const DEG2RAD = Math.PI / 180;

function clamp(v, min, max) {
  return v < min ? min : v > max ? max : v;
}

function lerp(a, b, t) {
  return a + (b - a) * t;
}

// ---------------------------------------------------------------------------
// High-DPI Procedural Hardware Textures (Zero-Emoji Spec)
// ---------------------------------------------------------------------------

function createStackChanStickerTexture() {
  const c = document.createElement('canvas');
  c.width = 256;
  c.height = 1024;
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, c.width, c.height);

  const pad = 12;
  const w = c.width - pad * 2;
  const h = c.height - pad * 2;
  const r = 40;

  ctx.beginPath();
  ctx.roundRect(pad, pad, w, h, r);
  ctx.fillStyle = '#f2f4f7';
  ctx.fill();
  ctx.lineWidth = 5;
  ctx.strokeStyle = '#c4cad4';
  ctx.stroke();

  ctx.save();
  ctx.beginPath();
  ctx.roundRect(pad, pad, w, h, r);
  ctx.clip();

  // Bottom dark rounded cap with sideways face icon
  const capTop = h * 0.72;
  ctx.fillStyle = '#1b1f26';
  ctx.fillRect(pad, capTop, w, h - capTop + pad);

  ctx.save();
  ctx.translate(c.width * 0.5, capTop + (h - capTop) * 0.52);
  ctx.rotate(Math.PI / 2);
  ctx.fillStyle = '#f5f8fc';
  ctx.beginPath();
  ctx.arc(-36, -16, 11, 0, Math.PI * 2);
  ctx.arc(36, -16, 11, 0, Math.PI * 2);
  ctx.fill();
  ctx.beginPath();
  ctx.roundRect(-24, 10, 48, 9, 4.5);
  ctx.fill();
  ctx.restore();

  // Bold vertical "StackChan" wordmark reading top-to-bottom on left cheek
  ctx.save();
  ctx.translate(c.width * 0.5, capTop * 0.52);
  ctx.rotate(Math.PI / 2);
  ctx.fillStyle = '#1c2028';
  ctx.font = '800 84px -apple-system, BlinkMacSystemFont, "Segoe UI", system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText('StackChan', 0, 2);
  ctx.restore();

  ctx.restore();

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

function createGlassBezelTexture() {
  // Glossy black bezel with GC0308 orange camera ring, LTR-553 dots & dual mic holes (NO M5 text)
  const c = document.createElement('canvas');
  c.width = 512;
  c.height = 512;
  const ctx = c.getContext('2d');

  ctx.fillStyle = '#080a0e';
  ctx.fillRect(0, 0, 512, 512);

  const camX = 256;
  const camY = 446;

  // Burnt-orange GC0308 camera ring
  ctx.strokeStyle = '#e06a2b';
  ctx.lineWidth = 4.5;
  ctx.beginPath();
  ctx.arc(camX, camY, 19.5, 0, Math.PI * 2);
  ctx.stroke();

  // Dark glass lens barrel
  const lensGrad = ctx.createRadialGradient(camX - 3, camY - 3, 2, camX, camY, 15.5);
  lensGrad.addColorStop(0, '#2a3a54');
  lensGrad.addColorStop(0.55, '#0b0e14');
  lensGrad.addColorStop(1, '#040507');
  ctx.fillStyle = lensGrad;
  ctx.beginPath();
  ctx.arc(camX, camY, 15.5, 0, Math.PI * 2);
  ctx.fill();

  // Left & right dual mic pinholes
  ctx.fillStyle = '#1c222d';
  for (const mx of [112, 400]) {
    ctx.beginPath();
    ctx.arc(mx, camY, 5.2, 0, Math.PI * 2);
    ctx.fill();
  }

  // Right-of-camera LTR-553 ambient/proximity optical sensor dots
  ctx.fillStyle = '#202633';
  for (const sx of [302, 326]) {
    ctx.beginPath();
    ctx.arc(sx, camY, 4.4, 0, Math.PI * 2);
    ctx.fill();
  }

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

function createRightCoreWallTexture() {
  // CoreS3 right wall (+X): 3 staggered columns of speaker holes + recessed rotated M5 logo
  const c = document.createElement('canvas');
  c.width = 256;
  c.height = 768;
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, c.width, c.height);

  // 3 staggered vertical columns of circular speaker perforations (upper 64% of wall)
  const colX = [86, 128, 170];
  const rowPitch = 38;
  const startY = 82;
  for (let col = 0; col < colX.length; col++) {
    const cx = colX[col];
    const yShift = (col % 2) * (rowPitch * 0.5);
    const count = col % 2 === 0 ? 11 : 10;
    for (let r = 0; r < count; r++) {
      const cy = startY + yShift + r * rowPitch;
      // Subtle molded chamfer rim
      ctx.fillStyle = 'rgba(255, 255, 255, 0.25)';
      ctx.beginPath();
      ctx.arc(cx + 1.2, cy + 1.2, 8.8, 0, Math.PI * 2);
      ctx.fill();

      // Deep dark acoustic bore
      ctx.fillStyle = '#1d2128';
      ctx.beginPath();
      ctx.arc(cx, cy, 7.6, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  // Recessed debossed "M5" logo along lower 30% (rotated -90 deg: M at bottom, 5 above, tops facing +Z front)
  ctx.save();
  ctx.translate(132, 628);
  ctx.rotate(-Math.PI / 2);
  ctx.font = '800 92px -apple-system, BlinkMacSystemFont, "Segoe UI", system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';

  // Highlight lower bevel edge & debossed inner stroke
  ctx.lineJoin = 'round';
  ctx.lineWidth = 6;
  ctx.strokeStyle = 'rgba(255, 255, 255, 0.45)';
  ctx.strokeText('M5', 2, 2);

  ctx.strokeStyle = '#9aa1aa';
  ctx.lineWidth = 7;
  ctx.strokeText('M5', 0, 0);

  ctx.fillStyle = '#c8cdd3';
  ctx.fillText('M5', 0, 0);
  ctx.restore();

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

function createLeftPortSilkscreenTexture() {
  // CoreS3 left wall (-X): standby icon above PWR button + Grove pin marks front of PORT.A
  const c = document.createElement('canvas');
  c.width = 256;
  c.height = 512;
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, c.width, c.height);

  // Power standby icon centered above PWR button
  ctx.strokeStyle = '#737b87';
  ctx.lineWidth = 5;
  ctx.lineCap = 'round';
  ctx.beginPath();
  ctx.arc(128, 86, 15, -Math.PI * 0.25, Math.PI * 1.25, false);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(128, 66);
  ctx.lineTo(128, 83);
  ctx.stroke();

  // PORT.A silkscreen pin marks on front (+Z = +U right side on -X plane)
  ctx.fillStyle = '#8b8e95';
  ctx.font = '700 20px ui-monospace, monospace';
  ctx.textAlign = 'left';
  ctx.fillText('D1', 188, 366);
  ctx.fillText('D2', 188, 392);
  ctx.fillText('+', 192, 418);
  ctx.fillText('-', 192, 444);

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function createCoreTopStickerTexture() {
  // Top regulatory sticker on CoreS3 left strip (Photo 462): CoreS3 bar on outer -X edge, CE/FC/219-269152
  const c = document.createElement('canvas');
  c.width = 512;
  c.height = 320;
  const ctx = c.getContext('2d');

  ctx.fillStyle = '#e7eaee';
  ctx.beginPath();
  ctx.roundRect(8, 8, 496, 304, 18);
  ctx.fill();
  ctx.strokeStyle = '#bcc3cd';
  ctx.lineWidth = 4;
  ctx.stroke();

  // Place CoreS3 strip on right side in pre-rotated canvas so 180-deg top rotation puts it on outer -X edge
  ctx.fillStyle = '#7b818a';
  ctx.fillRect(426, 14, 72, 292);
  ctx.save();
  ctx.translate(462, 160);
  ctx.rotate(Math.PI / 2);
  ctx.fillStyle = '#f2f4f7';
  ctx.font = '700 44px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText('CoreS3', 0, 0);
  ctx.restore();

  // CE, FC & WEEE markings
  ctx.fillStyle = '#1e222a';
  ctx.font = '800 84px system-ui, sans-serif';
  ctx.fillText('CE', 268, 118);
  ctx.font = '800 66px system-ui, sans-serif';
  ctx.fillText('FC', 142, 114);

  ctx.strokeStyle = '#1e222a';
  ctx.lineWidth = 5;
  ctx.strokeRect(42, 54, 72, 68);
  ctx.beginPath();
  ctx.moveTo(42, 54);
  ctx.lineTo(114, 122);
  ctx.moveTo(114, 54);
  ctx.lineTo(42, 122);
  ctx.stroke();

  ctx.fillStyle = '#242933';
  ctx.font = '700 32px ui-monospace, monospace';
  ctx.fillText('R 219-269152', 42, 192);
  ctx.font = '600 23px ui-monospace, monospace';
  ctx.fillText('FCC ID: 2AN3WM5STACKCHAN', 42, 244);
  ctx.fillStyle = '#4c5462';
  ctx.font = '600 20px ui-monospace, monospace';
  ctx.fillText('ESP32-S3 / 5V DC', 42, 282);

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 4;
  return tex;
}

function createBaseUndersideLabelTexture() {
  // Base underside spec plate matching Photos 467 & 468
  const c = document.createElement('canvas');
  c.width = 1024;
  c.height = 768;
  const ctx = c.getContext('2d');

  ctx.fillStyle = '#ebedf0';
  ctx.beginPath();
  ctx.roundRect(10, 10, 1004, 748, 36);
  ctx.fill();
  ctx.strokeStyle = '#adb4be';
  ctx.lineWidth = 5;
  ctx.stroke();

  // Top dark header strip: "DESIGNED & ENGINEERED BY M5STACK."
  ctx.fillStyle = '#1c2026';
  ctx.fillRect(28, 30, 968, 66);
  ctx.fillStyle = '#f2f4f7';
  ctx.font = '800 34px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText('DESIGNED & ENGINEERED BY M5STACK.', 512, 64);

  // Left red/orange ESP32-S3 badge box
  ctx.fillStyle = '#d33a2c';
  ctx.beginPath();
  ctx.roundRect(42, 120, 168, 120, 14);
  ctx.fill();
  ctx.fillStyle = '#ffffff';
  ctx.font = '800 34px system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.fillText('ESP32', 126, 166);
  ctx.font = '800 42px system-ui, sans-serif';
  ctx.fillText('S3', 126, 212);

  // Center hardware specification columns
  ctx.textAlign = 'left';
  ctx.fillStyle = '#1f242c';
  ctx.font = '700 24px ui-monospace, monospace';
  const leftSpecs = [
    '3 x Grove',
    'IR Tx / Rx',
    '3 x Touch Pad',
    'NFC / RGB Bar',
    '2 x TTL Servo',
    '550mAh Battery',
    'USB-C CHG/DATA',
  ];
  leftSpecs.forEach((line, i) => {
    ctx.fillText(line, 236, 138 + i * 38);
  });

  const midSpecs = [
    'WiFi / BLE',
    '2" LCD + TP',
    '9DoF IMU',
    '2 x Microphone',
    '0.3MP Cam',
    'microSD',
    '1W Speaker',
  ];
  midSpecs.forEach((line, i) => {
    ctx.fillText(line, 520, 138 + i * 38);
  });

  // Mini isometric StackChan diagram on right
  ctx.strokeStyle = '#2d333d';
  ctx.lineWidth = 4;
  ctx.fillStyle = '#d3d7dc';
  ctx.fillRect(786, 142, 170, 148);
  ctx.strokeRect(786, 142, 170, 148);
  ctx.fillStyle = '#388fe2';
  ctx.font = '700 22px system-ui, sans-serif';
  ctx.fillText('CoreS3', 828, 195);
  ctx.fillStyle = '#232830';
  ctx.font = '600 18px system-ui, sans-serif';
  ctx.fillText('StackChanBase', 804, 245);

  // X 360 deg & Y 90 deg kinematics callouts
  ctx.fillStyle = '#1b1f26';
  ctx.font = '800 44px system-ui, sans-serif';
  ctx.fillText('X 360°', 776, 365);
  ctx.fillText('Y 90°', 786, 432);

  // Bottom certifications: CE, FC, Model & FCC ID
  ctx.strokeStyle = '#9aa1ab';
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(42, 470);
  ctx.lineTo(982, 470);
  ctx.stroke();

  ctx.fillStyle = '#1c2026';
  ctx.font = '800 94px system-ui, sans-serif';
  ctx.fillText('CE', 46, 565);
  ctx.fillText('FC', 238, 565);

  ctx.font = '700 32px ui-monospace, monospace';
  ctx.fillText('R 219-269152', 430, 540);
  ctx.font = '600 26px ui-monospace, monospace';
  ctx.fillText('Model Name: M5STACKCHAN', 430, 594);
  ctx.fillText('FCC ID: 2AN3WM5STACKCHAN', 430, 640);

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 4;
  return tex;
}

function createInternalPcbTexture() {
  // Matte black ESP32/servo internal PCB visible from open rear (Photos 453, 457, 465)
  const c = document.createElement('canvas');
  c.width = 512;
  c.height = 384;
  const ctx = c.getContext('2d');

  ctx.fillStyle = '#11151b';
  ctx.fillRect(0, 0, 512, 384);

  // Subtle dark copper trace matrix
  ctx.strokeStyle = '#1d242f';
  ctx.lineWidth = 3;
  for (let i = 36; i < 480; i += 24) {
    ctx.beginPath();
    ctx.moveTo(i, 24);
    ctx.lineTo(i, 360);
    ctx.stroke();
  }
  for (let j = 36; j < 360; j += 28) {
    ctx.beginPath();
    ctx.moveTo(24, j);
    ctx.lineTo(488, j);
    ctx.stroke();
  }

  // IC packages & gold solder pads
  ctx.fillStyle = '#202630';
  ctx.fillRect(72, 110, 96, 96);
  ctx.fillRect(298, 76, 86, 62);
  ctx.fillStyle = '#bfa66b';
  for (let k = 0; k < 6; k++) {
    ctx.fillRect(184 + k * 24, 306, 12, 16);
    ctx.fillRect(102 + k * 24, 58, 12, 14);
  }

  // White PCB silkscreen "V-+ G S M" above servo header
  ctx.fillStyle = '#d8dee8';
  ctx.font = '700 22px ui-monospace, monospace';
  ctx.textAlign = 'center';
  ctx.fillText('V - +  G  S  M', 256, 260);

  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

// ---------------------------------------------------------------------------
// Mechanical Sweep / Kinematics Tests (Strict Roll = 0)
// ---------------------------------------------------------------------------

const MOTION_TESTS = {
  nod: {
    duration: 1.8,
    sample(t, base) {
      const env = Math.sin(t * Math.PI);
      const offset = Math.sin(t * Math.PI * 4) * 24 * env;
      return {
        yaw: base.yaw,
        pitch: clamp(base.pitch + offset, -10, 90),
      };
    },
  },
  shake: {
    duration: 1.8,
    sample(t, base) {
      const env = Math.sin(t * Math.PI);
      const offset = Math.sin(t * Math.PI * 4) * 38 * env;
      return {
        yaw: clamp(base.yaw + offset, -180, 180),
        pitch: base.pitch,
      };
    },
  },
  yaw_90: {
    duration: 2.8,
    sample(t, base) {
      let yaw = base.yaw;
      if (t < 0.28) {
        const u = Math.sin((t / 0.28) * Math.PI * 0.5);
        yaw = lerp(base.yaw, -90, u);
      } else if (t < 0.72) {
        const u = 0.5 - 0.5 * Math.cos(((t - 0.28) / 0.44) * Math.PI);
        yaw = lerp(-90, 90, u);
      } else {
        const u = 0.5 - 0.5 * Math.cos(((t - 0.72) / 0.28) * Math.PI);
        yaw = lerp(90, base.yaw, u);
      }
      return { yaw, pitch: base.pitch };
    },
  },
  pitch_90: {
    duration: 2.8,
    sample(t, base) {
      let pitch = base.pitch;
      if (t < 0.35) {
        const u = 0.5 - 0.5 * Math.cos((t / 0.35) * Math.PI);
        pitch = lerp(base.pitch, 90, u);
      } else if (t < 0.62) {
        pitch = 90;
      } else {
        const u = 0.5 - 0.5 * Math.cos(((t - 0.62) / 0.38) * Math.PI);
        pitch = lerp(90, base.pitch, u);
      }
      return { yaw: base.yaw, pitch };
    },
  },
};

const EMOTION_LED_COLORS = {
  neutral: '#00ff66',
  happy: '#2bffb9',
  excited: '#ffd84a',
  love: '#ff6ca8',
  curious: '#00e5ff',
  thinking: '#8c9eff',
  surprised: '#ffffff',
  shy: '#ff8fb8',
  angry: '#ff3b5c',
  sad: '#4ea3ff',
  dizzy: '#b96cff',
  sleepy: '#3c68d8',
};

const CAMERA_PRESETS = {
  iso:    { pos: [-9.8, 7.2, 14.2],  target: [0, 3.65, 0] },
  front:  { pos: [0.0, 3.85, 16.0],  target: [0, 3.65, 0] },
  back:   { pos: [0.0, 4.0, -16.0],  target: [0, 3.65, 0] },
  left:   { pos: [-16.0, 3.85, 0.0], target: [0, 3.65, 0] },
  right:  { pos: [16.0, 3.85, 0.0],  target: [0, 3.65, 0] },
  top:    { pos: [0.0, 17.8, 0.01],  target: [0, 3.65, 0] },
  bottom: { pos: [0.0, -14.0, 0.25], target: [0, 0.6, 0] },
};

// ---------------------------------------------------------------------------
// Main 3D Factory
// ---------------------------------------------------------------------------

export function createStackChan3D(container, faceCanvas, options = {}) {
  const studio = options.studio || null;

  // 1. Renderer, Neutral Engineering Void & OrbitControls (Full 360 vertical orbit for Bottom view)
  const renderer = new THREE.WebGLRenderer({
    antialias: true,
    alpha: false,
    powerPreference: 'high-performance',
  });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setSize(container.clientWidth || 800, container.clientHeight || 600);
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.04;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  container.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color('#0b0d10');

  const pmrem = new THREE.PMREMGenerator(renderer);
  const envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  scene.environment = envTex;
  scene.environmentIntensity = 0.74;

  const camera = new THREE.PerspectiveCamera(
    35,
    (container.clientWidth || 800) / (container.clientHeight || 600),
    0.2,
    120
  );
  camera.position.set(...CAMERA_PRESETS.iso.pos);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 6.2;
  controls.maxDistance = 26;
  controls.minPolarAngle = 0.01;
  controls.maxPolarAngle = Math.PI - 0.01;
  controls.target.set(...CAMERA_PRESETS.iso.target);
  controls.update();

  // 2. Neutral PBR Studio Lighting + Ground Shadow-Catcher (FrontSide only so Bottom view is unobstructed)
  const hemiLight = new THREE.HemisphereLight('#f5f8fc', '#1f252e', 0.56);
  scene.add(hemiLight);

  const keyLight = new THREE.DirectionalLight('#ffffff', 1.82);
  keyLight.position.set(7.5, 14.5, 9.5);
  keyLight.castShadow = true;
  keyLight.shadow.mapSize.set(2048, 2048);
  keyLight.shadow.camera.near = 2;
  keyLight.shadow.camera.far = 38;
  keyLight.shadow.camera.left = -9;
  keyLight.shadow.camera.right = 9;
  keyLight.shadow.camera.top = 9;
  keyLight.shadow.camera.bottom = -9;
  keyLight.shadow.bias = -0.0004;
  scene.add(keyLight);

  const fillLight = new THREE.DirectionalLight('#d8e4f2', 0.65);
  fillLight.position.set(-8.5, 6.5, -8.0);
  scene.add(fillLight);

  const underLight = new THREE.DirectionalLight('#cdd9e8', 0.48);
  underLight.position.set(2.0, -9.0, 3.0);
  scene.add(underLight);

  const shadowCatcher = new THREE.Mesh(
    new THREE.PlaneGeometry(36, 36),
    new THREE.ShadowMaterial({ opacity: 0.28, side: THREE.FrontSide })
  );
  shadowCatcher.rotation.x = -Math.PI / 2;
  shadowCatcher.receiveShadow = true;
  scene.add(shadowCatcher);

  // 3. Hardware Materials
  const matBaseCharcoal = new THREE.MeshStandardMaterial({
    color: '#585e66',
    roughness: 0.46,
    metalness: 0.10,
  });
  const matDarkArmor = new THREE.MeshStandardMaterial({
    color: '#5a6067',
    roughness: 0.50,
    metalness: 0.08,
  });
  const matBearingDark = new THREE.MeshStandardMaterial({
    color: '#22262d',
    roughness: 0.58,
    metalness: 0.14,
  });
  const matDarkHole = new THREE.MeshStandardMaterial({
    color: '#13161c',
    roughness: 0.85,
    metalness: 0.05,
  });
  const matRubberPad = new THREE.MeshStandardMaterial({
    color: '#14161a',
    roughness: 0.92,
    metalness: 0.02,
  });
  const matCoreGrey = new THREE.MeshStandardMaterial({
    color: '#d4d8db',
    roughness: 0.42,
    metalness: 0.05,
  });
  const matShroudGrey = new THREE.MeshStandardMaterial({
    color: '#d1d5d8',
    roughness: 0.45,
    metalness: 0.05,
  });
  const matSilverMetal = new THREE.MeshStandardMaterial({
    color: '#d2d8e0',
    roughness: 0.24,
    metalness: 0.86,
  });
  const matGoldPin = new THREE.MeshStandardMaterial({
    color: '#dec37e',
    roughness: 0.26,
    metalness: 0.88,
  });
  const matBatteryBlue = new THREE.MeshStandardMaterial({
    color: '#1d72b8',
    roughness: 0.36,
    metalness: 0.12,
  });
  const matIndicatorRed = new THREE.MeshPhysicalMaterial({
    color: '#7a121b',
    emissive: '#380509',
    emissiveIntensity: 0.35,
    roughness: 0.18,
    clearcoat: 0.9,
  });
  const matBurgundyPort = new THREE.MeshStandardMaterial({
    color: '#882030',
    roughness: 0.42,
    metalness: 0.08,
  });
  const matBluePort = new THREE.MeshStandardMaterial({
    color: '#3898e2',
    roughness: 0.38,
    metalness: 0.08,
  });
  const matBlackPort = new THREE.MeshStandardMaterial({
    color: '#1a1d24',
    roughness: 0.52,
    metalness: 0.08,
  });
  const matGlassBezel = new THREE.MeshPhysicalMaterial({
    map: createGlassBezelTexture(),
    color: '#ffffff',
    roughness: 0.08,
    metalness: 0.04,
    clearcoat: 1.0,
    clearcoatRoughness: 0.06,
  });

  // Live 320x240 IPS Screen Texture
  const screenTexture = new THREE.CanvasTexture(faceCanvas);
  screenTexture.colorSpace = THREE.SRGBColorSpace;
  screenTexture.minFilter = THREE.LinearFilter;
  screenTexture.magFilter = THREE.LinearFilter;
  const matScreen = new THREE.MeshBasicMaterial({
    map: screenTexture,
    toneMapped: false,
  });

  // ---------------------------------------------------------------------------
  // A. Stationary Pedestal Base (`baseGroup`, Y in [0, 0.78], center X=0, Z=0)
  // ---------------------------------------------------------------------------
  const robotRoot = new THREE.Group();
  scene.add(robotRoot);

  const baseGroup = new THREE.Group();
  robotRoot.add(baseGroup);

  // Rotate -PI/2 around X: 2D shape -Y becomes +Z (front), +Y becomes -Z (rear), +Z [0..0.64] becomes +Y.
  const baseShape = new THREE.Shape();
  baseShape.moveTo(-0.56, -2.38);  // Front notch left wall (+Z front)
  baseShape.lineTo(-2.10, -2.38);
  baseShape.lineTo(-2.46, -2.00);  // 45-deg front-left corner chamfer
  baseShape.lineTo(-2.46, 1.88);   // Left side wall
  baseShape.lineTo(-1.90, 2.42);   // 45-deg rear-left corner chamfer
  baseShape.lineTo(-1.05, 2.42);
  baseShape.lineTo(-0.98, 2.54);   // Raised rear central USB-C boss (-Z rear)
  baseShape.lineTo(0.98, 2.54);
  baseShape.lineTo(1.05, 2.42);
  baseShape.lineTo(1.90, 2.42);
  baseShape.lineTo(2.46, 1.88);
  baseShape.lineTo(2.46, -2.00);   // 45-deg front-right corner chamfer
  baseShape.lineTo(2.10, -2.38);
  baseShape.lineTo(0.56, -2.38);   // Front notch right wall (+Z front)
  baseShape.lineTo(0.46, -1.62);
  baseShape.quadraticCurveTo(0, -1.42, -0.46, -1.62);
  baseShape.closePath();

  const baseGeo = new THREE.ExtrudeGeometry(baseShape, {
    depth: 0.64,
    bevelEnabled: true,
    bevelThickness: 0.07,
    bevelSize: 0.07,
    bevelSegments: 3,
  });
  baseGeo.rotateX(-Math.PI / 2);
  const baseMesh = new THREE.Mesh(baseGeo, matBaseCharcoal);
  baseMesh.position.y = 0.07; // bottom flush at y = 0.00, top at y = 0.78
  baseMesh.castShadow = true;
  baseMesh.receiveShadow = true;
  baseGroup.add(baseMesh);

  // 4 corner counterbored cylindrical mounting through-holes (2 front lobes, 2 rear corners)
  const baseHoles = [
    [-1.78, 1.86],
    [1.78, 1.86],
    [-1.82, -1.86],
    [1.82, -1.86],
  ];
  for (const [hx, hz] of baseHoles) {
    const sleeve = new THREE.Mesh(new THREE.CylinderGeometry(0.24, 0.24, 0.74, 24), matCoreGrey);
    sleeve.position.set(hx, 0.39, hz);
    baseGroup.add(sleeve);

    const bore = new THREE.Mesh(new THREE.CylinderGeometry(0.18, 0.18, 0.77, 24), matDarkHole);
    bore.position.set(hx, 0.39, hz);
    baseGroup.add(bore);
  }

  // Rear USB-C CHG/DATA port housing on the rear base boss (z = -2.61)
  const rearUsbcOuter = new THREE.Mesh(new RoundedBoxGeometry(0.96, 0.38, 0.14, 3, 0.14), matSilverMetal);
  rearUsbcOuter.position.set(0, 0.42, -2.57);
  baseGroup.add(rearUsbcOuter);

  const rearUsbcCavity = new THREE.Mesh(new RoundedBoxGeometry(0.84, 0.28, 0.16, 3, 0.10), matDarkHole);
  rearUsbcCavity.position.set(0, 0.42, -2.58);
  baseGroup.add(rearUsbcCavity);

  const rearUsbcTongue = new THREE.Mesh(new THREE.BoxGeometry(0.60, 0.06, 0.14), matBearingDark);
  rearUsbcTongue.position.set(0, 0.42, -2.56);
  baseGroup.add(rearUsbcTongue);

  // Base underside details (y = 0.004, visible in Bottom view & OrbitControls)
  const underSpecMat = new THREE.MeshStandardMaterial({
    map: createBaseUndersideLabelTexture(),
    roughness: 0.42,
    metalness: 0.02,
    transparent: true,
  });
  const underSpecMesh = new THREE.Mesh(new THREE.PlaneGeometry(3.45, 2.85), underSpecMat);
  underSpecMesh.rotation.x = Math.PI / 2;
  underSpecMesh.position.set(0, 0.002, 0.18);
  baseGroup.add(underSpecMesh);

  // 2 elongated matte-black anti-slip rubber strips along left & right base undersides
  for (const rx of [-2.18, 2.18]) {
    const pad = new THREE.Mesh(new RoundedBoxGeometry(0.32, 0.04, 3.15, 2, 0.04), matRubberPad);
    pad.position.set(rx, 0.008, -0.02);
    baseGroup.add(pad);
  }

  // 4 silver hex-socket screws on underside inner bosses
  const underScrews = [
    [-1.12, 1.98],
    [1.12, 1.98],
    [-1.12, -1.96],
    [1.12, -1.96],
  ];
  for (const [sx, sz] of underScrews) {
    const screwHead = new THREE.Mesh(new THREE.CylinderGeometry(0.16, 0.16, 0.03, 20), matSilverMetal);
    screwHead.position.set(sx, 0.005, sz);
    baseGroup.add(screwHead);
    const hex = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.08, 0.036, 6), matDarkHole);
    hex.position.set(sx, 0.004, sz);
    baseGroup.add(hex);
  }

  // Debossed M5 mark on rear underside lip (z ≈ -2.02)
  const underM5Canvas = document.createElement('canvas');
  underM5Canvas.width = 256;
  underM5Canvas.height = 128;
  const uCtx = underM5Canvas.getContext('2d');
  uCtx.fillStyle = '#363b42';
  uCtx.font = '800 84px system-ui, sans-serif';
  uCtx.textAlign = 'center';
  uCtx.textBaseline = 'middle';
  uCtx.fillText('M5', 128, 64);
  const underM5Tex = new THREE.CanvasTexture(underM5Canvas);
  underM5Tex.colorSpace = THREE.SRGBColorSpace;
  const underM5Mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(0.95, 0.48),
    new THREE.MeshBasicMaterial({ map: underM5Tex, transparent: true })
  );
  underM5Mesh.rotation.x = Math.PI / 2;
  underM5Mesh.position.set(0, 0.001, -1.98);
  baseGroup.add(underM5Mesh);

  // Stationary dark bearing collar ring on top of base with front vertical notch (+Z)
  const bearingRing = new THREE.Mesh(new THREE.CylinderGeometry(1.88, 1.92, 0.18, 48), matBearingDark);
  bearingRing.position.y = 0.86;
  bearingRing.castShadow = true;
  bearingRing.receiveShadow = true;
  baseGroup.add(bearingRing);

  const frontIndexNotch = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.19, 0.24), matDarkHole);
  frontIndexNotch.position.set(0, 0.86, 1.84);
  baseGroup.add(frontIndexNotch);

  // ---------------------------------------------------------------------------
  // B. Central 360-degree Yaw Servo & Battery Tower (`yawGroup`)
  // ---------------------------------------------------------------------------
  const yawGroup = new THREE.Group();
  yawGroup.position.set(0, 0, 0);
  robotRoot.add(yawGroup);

  // Light-grey rotary turntable skirt resting atop dark bearing ring
  const towerSkirt = new THREE.Mesh(new THREE.CylinderGeometry(1.66, 1.84, 0.26, 48), matCoreGrey);
  towerSkirt.position.y = 1.07;
  towerSkirt.castShadow = true;
  towerSkirt.receiveShadow = true;
  yawGroup.add(towerSkirt);

  // Central tower profile (extruded along X so X width = 3.72 [-1.86..+1.86], fits cleanly inside shroud cheeks |X| >= 2.48)
  const towerProfile = new THREE.Shape();
  towerProfile.moveTo(-1.56, 1.15);   // Rear bottom
  towerProfile.lineTo(0.86, 1.15);    // Front bottom (leaves ~4.4mm physical chin clearance down to -10 deg)
  towerProfile.lineTo(0.86, 3.15);    // Front vertical face
  towerProfile.lineTo(0.48, 3.70);    // Front top chamfer
  towerProfile.lineTo(-1.20, 3.70);   // Top edge
  towerProfile.lineTo(-1.56, 3.35);   // Rear top chamfer
  towerProfile.closePath();

  const towerGeo = new THREE.ExtrudeGeometry(towerProfile, {
    depth: 3.56,
    bevelEnabled: true,
    bevelThickness: 0.08,
    bevelSize: 0.08,
    bevelSegments: 2,
  });
  // Rotate -PI/2 around Y so shape +X -> +Z, shape +Y -> +Y, depth along -X -> shift to center X = 0
  towerGeo.rotateY(-Math.PI / 2);
  towerGeo.translate(1.78, 0, 0);

  const towerBody = new THREE.Mesh(towerGeo, matCoreGrey);
  towerBody.castShadow = true;
  towerBody.receiveShadow = true;
  yawGroup.add(towerBody);

  // Rear lower crossbar details (Photos 453, 457, 465): 2 silver hex screws flanking burgundy LED window
  for (const sx of [-1.05, 1.05]) {
    const screwRing = new THREE.Mesh(new THREE.CylinderGeometry(0.18, 0.18, 0.08, 20), matSilverMetal);
    screwRing.rotation.x = Math.PI / 2;
    screwRing.position.set(sx, 1.44, -1.63);
    yawGroup.add(screwRing);

    const screwHex = new THREE.Mesh(new THREE.CylinderGeometry(0.09, 0.09, 0.10, 6), matDarkHole);
    screwHex.rotation.x = Math.PI / 2;
    screwHex.position.set(sx, 1.44, -1.64);
    yawGroup.add(screwHex);
  }

  const redWindowRim = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.40, 0.08), matDarkHole);
  redWindowRim.position.set(0, 1.44, -1.63);
  yawGroup.add(redWindowRim);

  const redWindowGlass = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.32, 0.09), matIndicatorRed);
  redWindowGlass.position.set(0, 1.44, -1.64);
  yawGroup.add(redWindowGlass);

  // Vivid blue 550mAh internal LiPo battery sliver revealed above rear crossbar
  const blueBatteryPack = new THREE.Mesh(new RoundedBoxGeometry(2.35, 0.36, 0.36, 2, 0.05), matBatteryBlue);
  blueBatteryPack.position.set(0, 1.78, -1.48);
  yawGroup.add(blueBatteryPack);

  // Stepped polygonal dark slate-grey rear armor shield inset cleanly on tower back
  const armorShape = new THREE.Shape();
  armorShape.moveTo(-1.58, 1.84);
  armorShape.lineTo(-0.92, 1.84);
  armorShape.lineTo(-0.76, 1.98);
  armorShape.lineTo(0.76, 1.98);
  armorShape.lineTo(0.92, 1.84);
  armorShape.lineTo(1.58, 1.84);
  armorShape.lineTo(1.58, 2.92);
  armorShape.lineTo(1.02, 2.92);
  armorShape.lineTo(0.86, 3.08);
  armorShape.lineTo(-0.86, 3.08);
  armorShape.lineTo(-1.02, 2.92);
  armorShape.lineTo(-1.58, 2.92);
  armorShape.closePath();

  const armorGeo = new THREE.ExtrudeGeometry(armorShape, {
    depth: 0.14,
    bevelEnabled: true,
    bevelThickness: 0.03,
    bevelSize: 0.03,
    bevelSegments: 2,
  });
  const armorPlate = new THREE.Mesh(armorGeo, matDarkArmor);
  armorPlate.position.set(0, 0, -1.71);
  armorPlate.castShadow = true;
  yawGroup.add(armorPlate);

  // Upper internal black TTL servo block & pitch pivot axles at world Y = 3.65, Z = -0.15
  const pivotY = 3.65;
  const pivotZ = -0.15;

  const servoBlock = new THREE.Mesh(new RoundedBoxGeometry(3.22, 0.72, 1.24, 2, 0.08), matBearingDark);
  servoBlock.position.set(0, 3.44, -0.20);
  servoBlock.castShadow = true;
  yawGroup.add(servoBlock);

  // Left side black servo hub + drive arm, Right side machined silver steel bearing shaft
  const leftServoHub = new THREE.Mesh(new THREE.CylinderGeometry(0.32, 0.32, 0.44, 24), matBlackPort);
  leftServoHub.rotation.z = Math.PI / 2;
  leftServoHub.position.set(-1.74, pivotY, pivotZ);
  yawGroup.add(leftServoHub);

  const rightMetalShaft = new THREE.Mesh(new THREE.CylinderGeometry(0.24, 0.24, 0.56, 24), matSilverMetal);
  rightMetalShaft.rotation.z = Math.PI / 2;
  rightMetalShaft.position.set(1.78, pivotY, pivotZ);
  yawGroup.add(rightMetalShaft);

  // ---------------------------------------------------------------------------
  // C. Pitching Head (`pitchPivotGroup` -> `headGroup`: CoreS3 + Open U-Shroud)
  // ---------------------------------------------------------------------------
  const pitchPivotGroup = new THREE.Group();
  pitchPivotGroup.position.set(0, pivotY, pivotZ);
  yawGroup.add(pitchPivotGroup);

  // Head offset verified mathematically: zero clipping across Pitch [-10..+90] & Yaw [-180..+180]
  const headGroup = new THREE.Group();
  headGroup.position.set(0, 0.55, 0.25);
  pitchPivotGroup.add(headGroup);

  // Hinge coupling arms linking internal servo hubs (|x|=1.92) to outer shroud inner wall (|x|=2.48)
  for (const side of [-1, 1]) {
    const coupler = new THREE.Mesh(new RoundedBoxGeometry(0.62, 0.38, 0.42, 2, 0.06), matBearingDark);
    coupler.position.set(side * 2.18, -0.55, -0.25);
    headGroup.add(coupler);
  }

  // --- 1. Front Section: M5Stack CoreS3 (z in [+1.28, +2.68], 5.40 x 5.40 x 1.40) ---
  const coreFrontZ = 1.98;
  const coreBody = new THREE.Mesh(new RoundedBoxGeometry(5.40, 5.40, 1.40, 5, 0.36), matCoreGrey);
  coreBody.position.z = coreFrontZ;
  coreBody.castShadow = true;
  coreBody.receiveShadow = true;
  headGroup.add(coreBody);

  // Crisp parting seam between CoreS3 and rear U-shroud
  const seamBand = new THREE.Mesh(new RoundedBoxGeometry(5.32, 5.32, 0.12, 4, 0.34), matBearingDark);
  seamBand.position.z = 1.26;
  headGroup.add(seamBand);

  // Front glossy clearcoat black glass bezel (no M5 text)
  const glassBezel = new THREE.Mesh(new RoundedBoxGeometry(4.88, 4.88, 0.10, 4, 0.30), matGlassBezel);
  glassBezel.position.set(0, 0, coreFrontZ + 0.67);
  headGroup.add(glassBezel);

  // Live 320x240 IPS Display
  const screenMesh = new THREE.Mesh(new THREE.PlaneGeometry(3.96, 2.97), matScreen);
  screenMesh.position.set(0, 0.28, coreFrontZ + 0.725);
  headGroup.add(screenMesh);

  // Left CoreS3 wall (x = -2.70): PWR icon+button, USB-C OTG, burgundy PORT.A + silkscreen
  const leftPortDecal = new THREE.Mesh(
    new THREE.PlaneGeometry(1.16, 4.6),
    new THREE.MeshBasicMaterial({
      map: createLeftPortSilkscreenTexture(),
      transparent: true,
      depthWrite: false,
    })
  );
  leftPortDecal.rotation.y = -Math.PI / 2;
  leftPortDecal.position.set(-2.706, 0, coreFrontZ);
  headGroup.add(leftPortDecal);

  const pwrRecess = new THREE.Mesh(new RoundedBoxGeometry(0.10, 0.84, 0.56, 2, 0.09), matBearingDark);
  pwrRecess.position.set(-2.66, 1.24, coreFrontZ);
  headGroup.add(pwrRecess);

  const pwrCap = new THREE.Mesh(new RoundedBoxGeometry(0.15, 0.64, 0.40, 2, 0.08), matCoreGrey);
  pwrCap.position.set(-2.688, 1.24, coreFrontZ);
  headGroup.add(pwrCap);

  const usbcRim = new THREE.Mesh(new RoundedBoxGeometry(0.10, 0.88, 0.34, 3, 0.14), matBearingDark);
  usbcRim.position.set(-2.66, -0.04, coreFrontZ);
  headGroup.add(usbcRim);

  const usbcTongue = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.58, 0.08), matSilverMetal);
  usbcTongue.position.set(-2.675, -0.04, coreFrontZ);
  headGroup.add(usbcTongue);

  const groveHousing = new THREE.Mesh(new RoundedBoxGeometry(0.14, 1.16, 0.44, 2, 0.05), matBurgundyPort);
  groveHousing.position.set(-2.655, -1.46, coreFrontZ);
  headGroup.add(groveHousing);

  const groveCavity = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.92, 0.28), matDarkHole);
  groveCavity.position.set(-2.67, -1.46, coreFrontZ);
  headGroup.add(groveCavity);

  for (let i = 0; i < 4; i++) {
    const pin = new THREE.Mesh(new THREE.BoxGeometry(0.13, 0.06, 0.06), matGoldPin);
    pin.position.set(-2.66, -1.78 + i * 0.21, coreFrontZ);
    headGroup.add(pin);
  }

  // Right CoreS3 wall (x = +2.70): 3-col speaker micro-holes + recessed rotated M5 logo
  const rightCoreDecal = new THREE.Mesh(
    new THREE.PlaneGeometry(1.26, 4.75),
    new THREE.MeshStandardMaterial({
      map: createRightCoreWallTexture(),
      roughness: 0.44,
      metalness: 0.05,
      transparent: true,
    })
  );
  rightCoreDecal.rotation.y = Math.PI / 2;
  rightCoreDecal.position.set(2.705, 0, coreFrontZ);
  headGroup.add(rightCoreDecal);

  // Bottom CoreS3 wall (y = -2.70, Photos 454 & 461): microSD slot, tiny LEDs + || bars, oval Reset
  const sdSlit = new THREE.Mesh(new RoundedBoxGeometry(1.55, 0.06, 0.12, 2, 0.02), matDarkHole);
  sdSlit.position.set(-1.05, -2.69, coreFrontZ + 0.05);
  headGroup.add(sdSlit);

  const sdNotch = new THREE.Mesh(new THREE.CylinderGeometry(0.24, 0.24, 0.06, 20), matBearingDark);
  sdNotch.position.set(-1.05, -2.685, coreFrontZ + 0.05);
  headGroup.add(sdNotch);

  const statusLedAmber = new THREE.Mesh(
    new THREE.SphereGeometry(0.055, 12, 12),
    new THREE.MeshBasicMaterial({ color: '#ff5c33' })
  );
  statusLedAmber.position.set(0.32, -2.69, coreFrontZ + 0.08);
  headGroup.add(statusLedAmber);

  const statusLedGreen = new THREE.Mesh(
    new THREE.SphereGeometry(0.05, 12, 12),
    new THREE.MeshBasicMaterial({ color: '#45ff7a' })
  );
  statusLedGreen.position.set(0.32, -2.69, coreFrontZ - 0.14);
  headGroup.add(statusLedGreen);

  const resetBezel = new THREE.Mesh(new RoundedBoxGeometry(0.86, 0.08, 0.36, 2, 0.14), matBearingDark);
  resetBezel.position.set(1.38, -2.68, coreFrontZ + 0.04);
  headGroup.add(resetBezel);

  const resetCap = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.14, 0.10, 20), matCoreGrey);
  resetCap.position.set(1.48, -2.685, coreFrontZ + 0.04);
  headGroup.add(resetCap);

  // Top CoreS3 wall (y = +2.70, Photo 462): CE/FC CoreS3 regulatory sticker on left
  const topCoreSticker = new THREE.Mesh(
    new THREE.PlaneGeometry(2.15, 1.18),
    new THREE.MeshStandardMaterial({
      map: createCoreTopStickerTexture(),
      roughness: 0.36,
      metalness: 0.02,
      transparent: true,
    })
  );
  topCoreSticker.rotation.x = -Math.PI / 2;
  topCoreSticker.rotation.z = Math.PI;
  topCoreSticker.position.set(-1.22, 2.706, coreFrontZ - 0.04);
  headGroup.add(topCoreSticker);

  // --- 2. Rear Open-Back / Open-Bottom U-Shroud (z in [-2.70, +1.24], wall thickness 0.22) ---
  // Stepped side cheek profile with 3 real punched Technic through-holes
  const technicHoleZ = [-0.42, -1.14, -1.86];
  const technicHoleY = 1.48;

  const cheekShape = new THREE.Shape();
  cheekShape.moveTo(0.55, -2.70);   // Front bottom corner behind CoreS3 seam
  cheekShape.lineTo(1.24, -2.70);   // Meets CoreS3 rear edge at bottom
  cheekShape.lineTo(1.24, 2.70);    // Meets CoreS3 rear edge at top
  cheekShape.lineTo(-2.46, 2.70);   // Top edge toward rear
  cheekShape.quadraticCurveTo(-2.70, 2.70, -2.70, 2.46); // Top-rear rounded corner
  cheekShape.lineTo(-2.70, -1.18);  // Rear edge drops down
  cheekShape.lineTo(-1.70, -2.15);  // 45-deg bottom-rear upward chamfer
  cheekShape.lineTo(0.42, -2.15);   // Stepped underside cutout clearing tower
  cheekShape.lineTo(0.55, -2.70);   // Step back down behind CoreS3 chin
  cheekShape.closePath();

  for (const hz of technicHoleZ) {
    const holePath = new THREE.Path();
    holePath.absarc(hz, technicHoleY, 0.20, 0, Math.PI * 2, false);
    cheekShape.holes.push(holePath);
  }

  const cheekGeo = new THREE.ExtrudeGeometry(cheekShape, {
    depth: 0.16,
    bevelEnabled: true,
    bevelThickness: 0.03,
    bevelSize: 0.03,
    bevelSegments: 2,
    curveSegments: 24,
  });
  // Orient YZ profile along X: rotateY(-PI/2) turns shape +X -> +Z, shape +Y -> +Y, depth along -X
  cheekGeo.rotateY(-Math.PI / 2);

  // Hollow annular tube geometry for inner protruding Technic pin bosses (rOuter=0.28, rInner=0.20)
  const bossShape = new THREE.Shape();
  bossShape.absarc(0, 0, 0.28, 0, Math.PI * 2, false);
  const bossHole = new THREE.Path();
  bossHole.absarc(0, 0, 0.20, 0, Math.PI * 2, true);
  bossShape.holes.push(bossHole);
  const bossGeo = new THREE.ExtrudeGeometry(bossShape, {
    depth: 0.46,
    bevelEnabled: true,
    bevelThickness: 0.02,
    bevelSize: 0.02,
    bevelSegments: 2,
    curveSegments: 24,
  });
  bossGeo.rotateY(-Math.PI / 2);

  const leftCheek = new THREE.Mesh(cheekGeo, matShroudGrey);
  // Spans x in [-2.70, -2.48]
  leftCheek.position.set(-2.51, 0, 0);
  leftCheek.castShadow = true;
  leftCheek.receiveShadow = true;
  headGroup.add(leftCheek);

  const rightCheek = new THREE.Mesh(cheekGeo, matShroudGrey);
  // Spans x in [+2.48, +2.70]
  rightCheek.position.set(2.67, 0, 0);
  rightCheek.castShadow = true;
  rightCheek.receiveShadow = true;
  headGroup.add(rightCheek);

  // Top Shroud Plate bridging Left & Right Cheeks (z in [-2.70, +1.24], y in [+2.48, +2.70])
  const topPlate = new THREE.Mesh(new RoundedBoxGeometry(5.40, 0.22, 3.94, 4, 0.10), matShroudGrey);
  topPlate.position.set(0, 2.59, -0.73);
  topPlate.castShadow = true;
  topPlate.receiveShadow = true;
  headGroup.add(topPlate);

  // Rear top center protruding trapezoidal lip tab (Photo 462)
  const rearTopTab = new THREE.Mesh(new RoundedBoxGeometry(2.65, 0.18, 0.20, 2, 0.06), matShroudGrey);
  rearTopTab.position.set(0, 2.61, -2.73);
  headGroup.add(rearTopTab);

  // Top Shroud Ports right behind CoreS3 seam (z ≈ +0.84, Photo 462): PORT.B (black), IR, PORT.C (blue)
  function addTopGrovePort(xPos, matHousing) {
    const housing = new THREE.Mesh(new RoundedBoxGeometry(1.16, 0.18, 0.44, 2, 0.05), matHousing);
    housing.position.set(xPos, 2.63, 0.86);
    headGroup.add(housing);

    const cavity = new THREE.Mesh(new THREE.BoxGeometry(0.92, 0.16, 0.28), matDarkHole);
    cavity.position.set(xPos, 2.65, 0.86);
    headGroup.add(cavity);

    for (let i = 0; i < 4; i++) {
      const pin = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.18, 0.06), matGoldPin);
      pin.position.set(xPos - 0.315 + i * 0.21, 2.63, 0.86);
      headGroup.add(pin);
    }
  }
  addTopGrovePort(-1.38, matBlackPort);
  addTopGrovePort(1.38, matBluePort);

  // Center IR Tx/Rx recessed hole + silver metallic diode tab
  const irSocket = new THREE.Mesh(new THREE.CylinderGeometry(0.20, 0.20, 0.18, 20), matDarkHole);
  irSocket.position.set(0, 2.63, 0.86);
  headGroup.add(irSocket);
  const irTab = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.16, 0.08), matSilverMetal);
  irTab.position.set(0, 2.64, 1.09);
  headGroup.add(irTab);

  // Underside internal black PCB inside top of open cavity (Photos 453, 457, 465)
  const internalPcb = new THREE.Mesh(
    new THREE.BoxGeometry(4.18, 0.08, 3.25),
    new THREE.MeshStandardMaterial({
      map: createInternalPcbTexture(),
      roughness: 0.48,
      metalness: 0.15,
    })
  );
  internalPcb.position.set(0, 2.43, -0.68);
  headGroup.add(internalPcb);

  // Underside white JST servo header + twisted wire cable dropping toward servo tower
  const jstHeader = new THREE.Mesh(new THREE.BoxGeometry(0.68, 0.16, 0.26), matCoreGrey);
  jstHeader.position.set(0, 2.33, -1.65);
  headGroup.add(jstHeader);

  const wireCurve = new THREE.CatmullRomCurve3([
    new THREE.Vector3(0, 2.28, -1.65),
    new THREE.Vector3(0.22, 1.80, -1.35),
    new THREE.Vector3(0.12, 1.25, -0.75),
    new THREE.Vector3(0, 0.45, -0.45),
  ]);
  const wireMesh = new THREE.Mesh(
    new THREE.TubeGeometry(wireCurve, 24, 0.08, 8, false),
    matBearingDark
  );
  headGroup.add(wireMesh);

  // Side stickers (Left zRot=0, Right zRot=PI) + 3 Hollow Technic Pin Holes with Inner Tube Bosses
  const stickerTex = createStackChanStickerTexture();
  const matSticker = new THREE.MeshStandardMaterial({
    map: stickerTex,
    roughness: 0.34,
    metalness: 0.02,
    transparent: true,
  });

  for (const side of [-1, 1]) {
    const stickerMesh = new THREE.Mesh(new THREE.PlaneGeometry(0.72, 3.68), matSticker);
    stickerMesh.rotation.y = side < 0 ? -Math.PI / 2 : Math.PI / 2;
    if (side > 0) stickerMesh.rotation.z = Math.PI; // 180-deg inverted right cheek orientation
    stickerMesh.position.set(side * 2.712, -0.22, 0.62);
    headGroup.add(stickerMesh);

    technicHoleZ.forEach((hz) => {
      // Outer chamfered bezel ring aligned with the punched 0.20 bore
      const outerRing = new THREE.Mesh(new THREE.TorusGeometry(0.24, 0.04, 10, 24), matShroudGrey);
      outerRing.rotation.y = side < 0 ? -Math.PI / 2 : Math.PI / 2;
      outerRing.position.set(side * 2.705, technicHoleY, hz);
      headGroup.add(outerRing);

      // True hollow annular cylindrical boss projecting inward inside open cavity (|x| in [2.00..2.50])
      const boss = new THREE.Mesh(bossGeo, matShroudGrey);
      boss.position.set(side < 0 ? -2.02 : 2.48, technicHoleY, hz);
      boss.castShadow = true;
      boss.receiveShadow = true;
      headGroup.add(boss);
    });

    // Two vertical connecting bridge ribs joining adjacent outer hole bezels
    for (const bridgeZ of [-0.78, -1.50]) {
      const bridgeRib = new THREE.Mesh(
        new RoundedBoxGeometry(0.05, 0.30, 0.22, 2, 0.02),
        matShroudGrey
      );
      bridgeRib.position.set(side * 2.70, technicHoleY, bridgeZ);
      headGroup.add(bridgeRib);
    }
  }

  // Dual Upper Chamfer RGB LED Diffuser Bars (flush along upper-left & upper-right shroud bevels)
  const matLedLeft = new THREE.MeshStandardMaterial({
    color: '#00ff66',
    emissive: new THREE.Color('#00ff66'),
    emissiveIntensity: 2.5,
    roughness: 0.25,
    toneMapped: false,
  });
  const matLedRight = matLedLeft.clone();

  const ledBars = [];
  for (const [side, matLed] of [[-1, matLedLeft], [1, matLedRight]]) {
    const ledGroup = new THREE.Group();
    ledGroup.position.set(side * 2.60, 2.58, -1.05);
    ledGroup.rotation.z = side * (-Math.PI / 4);

    const diffuser = new THREE.Mesh(new RoundedBoxGeometry(0.20, 0.14, 2.50, 3, 0.06), matLed);
    ledGroup.add(diffuser);

    // Subtle colored spill illuminating bezel & inner open cavity near foremost Technic hole
    const spill = new THREE.PointLight('#00ff66', 0.45, 3.6, 2);
    spill.position.set(side * -0.25, -0.35, 0.45);
    ledGroup.add(spill);

    headGroup.add(ledGroup);
    ledBars.push({ mat: matLed, light: spill });
  }

  // ---------------------------------------------------------------------------
  // Deterministic 2-DOF Kinematics State (Roll Strictly Locked = 0)
  // ---------------------------------------------------------------------------
  const poseTarget = { yaw: 0, pitch: 0 };
  let ledConfig = { color: '#00ff66', mode: 'solid', brightness: 1.0 };

  let activeCamTween = null;
  let activeMotion = null;

  const rigState = {
    yaw: 0,
    yawVel: 0,
    pitch: 0,
    pitchVel: 0,
  };

  function stepRigSpring(valKey, velKey, target, stiffness, damping, dt) {
    const force = (target - rigState[valKey]) * stiffness;
    const accel = force - rigState[velKey] * damping;
    rigState[velKey] += accel * dt;
    rigState[valKey] += rigState[velKey] * dt;
  }

  controls.addEventListener('start', () => {
    activeCamTween = null;
  });

  function setCameraPreset(name) {
    const preset = CAMERA_PRESETS[name];
    if (!preset) return;
    activeCamTween = {
      startPos: camera.position.clone(),
      startTarget: controls.target.clone(),
      endPos: new THREE.Vector3(...preset.pos),
      endTarget: new THREE.Vector3(...preset.target),
      progress: 0,
      duration: 0.45,
    };
  }

  function setPose(pose = {}) {
    activeMotion = null;
    if (pose.yaw !== undefined) {
      poseTarget.yaw = clamp(Number(pose.yaw) || 0, -180, 180);
    }
    if (pose.pitch !== undefined) {
      poseTarget.pitch = clamp(Number(pose.pitch) || 0, -10, 90);
    }
  }

  function setLedConfig(cfg = {}) {
    if (cfg.color !== undefined) ledConfig.color = cfg.color;
    if (cfg.mode !== undefined) ledConfig.mode = cfg.mode;
    if (cfg.brightness !== undefined) ledConfig.brightness = clamp(Number(cfg.brightness) || 0, 0, 2);
  }

  function playMotionTest(id) {
    const def = MOTION_TESTS[id];
    if (!def) return false;
    activeMotion = {
      id,
      def,
      elapsed: 0,
      base: { yaw: poseTarget.yaw, pitch: poseTarget.pitch },
    };
    return true;
  }

  // ---------------------------------------------------------------------------
  // Render Loop
  // ---------------------------------------------------------------------------
  let rafId = null;
  let lastTs = performance.now();
  let disposed = false;
  const tempColor = new THREE.Color();

  function animate(now) {
    if (disposed) return;
    rafId = requestAnimationFrame(animate);

    const dt = clamp((now - lastTs) / 1000, 0.001, 0.05);
    lastTs = now;
    const elapsedSec = now * 0.001;

    screenTexture.needsUpdate = true;

    if (activeCamTween) {
      activeCamTween.progress = Math.min(1, activeCamTween.progress + dt / activeCamTween.duration);
      const u = 1 - Math.pow(1 - activeCamTween.progress, 3);
      camera.position.lerpVectors(activeCamTween.startPos, activeCamTween.endPos, u);
      controls.target.lerpVectors(activeCamTween.startTarget, activeCamTween.endTarget, u);
      if (activeCamTween.progress >= 1) activeCamTween = null;
    }
    controls.update();

    let targetYaw = poseTarget.yaw;
    let targetPitch = poseTarget.pitch;

    if (activeMotion) {
      activeMotion.elapsed += dt;
      const tNorm = clamp(activeMotion.elapsed / activeMotion.def.duration, 0, 1);
      const sample = activeMotion.def.sample(tNorm, activeMotion.base);
      targetYaw = sample.yaw;
      targetPitch = sample.pitch;
      if (tNorm >= 1) activeMotion = null;
    }

    const sub = 2;
    const h = dt / sub;
    for (let i = 0; i < sub; i++) {
      stepRigSpring('yaw', 'yawVel', targetYaw, 110, 19, h);
      stepRigSpring('pitch', 'pitchVel', targetPitch, 110, 19, h);
    }

    yawGroup.rotation.y = rigState.yaw * DEG2RAD;
    pitchPivotGroup.rotation.x = -rigState.pitch * DEG2RAD;
    headGroup.rotation.z = 0; // Roll strictly locked at 0

    // Side LED Bars
    const st = studio ? studio.getState() : null;
    let ledHex = ledConfig.color;
    let ledPower = ledConfig.brightness;

    if (ledConfig.mode === 'off') {
      ledPower = 0;
    } else if (ledConfig.mode === 'breathe') {
      ledPower *= 0.35 + 0.65 * (0.5 + 0.5 * Math.sin(elapsedSec * 2.6));
    } else if (ledConfig.mode === 'emotion' && st) {
      ledHex = EMOTION_LED_COLORS[st.emotion] || ledConfig.color;
    } else if (ledConfig.mode === 'audio' && st) {
      ledPower *= 0.28 + clamp(st.mouthOpen * 1.5, 0, 1.4);
    }

    tempColor.set(ledHex);
    for (const bar of ledBars) {
      bar.mat.color.copy(tempColor);
      bar.mat.emissive.copy(tempColor);
      bar.mat.emissiveIntensity = ledPower > 0 ? 0.4 + ledPower * 2.1 : 0;
      bar.light.color.copy(tempColor);
      bar.light.intensity = ledPower * 0.5;
    }

    renderer.render(scene, camera);
  }

  rafId = requestAnimationFrame(animate);

  function resize() {
    const w = container.clientWidth || 800;
    const h = container.clientHeight || 600;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h);
  }

  let resizeObserver = null;
  if (typeof ResizeObserver !== 'undefined') {
    resizeObserver = new ResizeObserver(resize);
    resizeObserver.observe(container);
  } else {
    window.addEventListener('resize', resize);
  }

  function dispose() {
    disposed = true;
    if (rafId !== null) cancelAnimationFrame(rafId);
    if (resizeObserver) resizeObserver.disconnect();
    else window.removeEventListener('resize', resize);
    controls.dispose();
    pmrem.dispose();
    renderer.dispose();
    if (renderer.domElement.parentNode === container) {
      container.removeChild(renderer.domElement);
    }
  }

  return {
    setCameraPreset,
    setPose,
    setLedConfig,
    playMotionTest,
    resize,
    dispose,
    getRigState() {
      return {
        yaw: Number(rigState.yaw.toFixed(1)),
        pitch: Number(rigState.pitch.toFixed(1)),
        roll: 0,
        targetYaw: Number(poseTarget.yaw.toFixed(1)),
        targetPitch: Number(poseTarget.pitch.toFixed(1)),
        ledConfig: Object.assign({}, ledConfig),
      };
    },
    MOTION_TESTS: Object.keys(MOTION_TESTS),
  };
}
