/**
 * Stack-chan 320x240 Expression Studio Engine
 *
 * Zero-dependency, firmware-portable vector expression renderer designed for
 * M5Stack CoreS3 (320x240 IPS display) and ESP32-S3 M5GFX / LVGL porting.
 *
 * Supports:
 * - Native 320x240 framebuffer coordinates
 * - Two complete visual styles: 'cyber' (EMO/tech) and 'mochi' (Kawaii pet)
 * - 12 expressive emotion states with 2nd-order spring-damper transitions
 * - Procedural breathing, asymmetric blinking, micro-saccades, eye-lead + servo head follow
 * - Clean global API (`window.StackChanStudio`) for live WebSocket / webcam tracking
 */
(function (root, factory) {
  const api = factory();
  if (typeof module !== 'undefined' && module.exports) {
    module.exports = api;
  }
  if (root) {
    root.StackChanExpressionEngine = api.StackChanExpressionEngine;
    root.createStackChanStudio = api.createStackChanStudio;
    root.STACKCHAN_META = {
      CANVAS_WIDTH: api.CANVAS_WIDTH,
      CANVAS_HEIGHT: api.CANVAS_HEIGHT,
      STYLES: api.STYLES,
      EMOTIONS: api.EMOTIONS,
      DEFAULT_CONFIG: api.DEFAULT_CONFIG,
    };
  }
})(typeof window !== 'undefined' ? window : globalThis, function () {
  'use strict';

  const CANVAS_WIDTH = 320;
  const CANVAS_HEIGHT = 240;

  const STYLES = {
    classic: {
      id: 'classic',
      name: '原版极简萌系',
      label: '原版极简萌系',
      subtitle: 'StackChan 经典像素线条',
      defaultAccent: '#F6FAFF',
      bgHex: '#121620',
      glow: 1.0,
    },
    cyber: {
      id: 'cyber',
      name: '灵动科技大眼',
      label: '灵动科技大眼',
      subtitle: 'Cyber / EMO 风',
      defaultAccent: '#00E5FF',
      bgHex: '#050812',
      glow: 1.0,
    },
    mochi: {
      id: 'mochi',
      name: '温润点睛',
      label: '温润点睛',
      subtitle: 'Warm Dot · 纯净融框',
      defaultAccent: '#FFF8EC',
      bgHex: '#000000',
      glow: 0.0,
    },
  };

  const CLASSIC_EMOTION_MAP = {
    neutral:   { eyeType: 'dome',    mouthType: 'bar',       badge: 'none' },
    happy:     { eyeType: 'arc',     mouthType: 'smile',     badge: 'sparkle' },
    excited:   { eyeType: 'star',    mouthType: 'open',      badge: 'sparkle' },
    love:      { eyeType: 'dome',    mouthType: 'bar',       badge: 'heart' },
    curious:   { eyeType: 'dot',     mouthType: 'surprised', badge: 'question' },
    thinking:  { eyeType: 'dot',     mouthType: 'wave',      badge: 'question' },
    surprised: { eyeType: 'dot',     mouthType: 'surprised', badge: 'sparkle' },
    shy:       { eyeType: 'arc',     mouthType: 'wave',      badge: 'sweat' },
    angry:     { eyeType: 'dome',    mouthType: 'wave',      badge: 'anger' },
    sad:       { eyeType: 'dome',    mouthType: 'wave',      badge: 'sweat' },
    dizzy:     { eyeType: 'dizzy',   mouthType: 'wave',      badge: 'none' },
    sleepy:    { eyeType: 'line',    mouthType: 'surprised', badge: 'zzz' },
  };

  const EMOTIONS = [
    { id: 'neutral',   label: '灵动待机', en: 'Neutral',   icon: '😌', hint: '自然眨眼 · 微扫视 · 呼吸起伏' },
    { id: 'happy',     label: '弯月笑眼', en: 'Happy',     icon: '😊', hint: '上扬弯月弧线 · 开心微扬嘴角' },
    { id: 'excited',   label: '星星眼雀跃', en: 'Excited',   icon: '🤩', hint: '旋转星芒瞳孔 · 弹跳欢呼' },
    { id: 'love',      label: '爱心眼喜欢', en: 'Love',      icon: '😍', hint: '心形脉冲瞳孔 · 漂浮爱意粒子' },
    { id: 'curious',   label: '好奇大小眼', en: 'Curious',   icon: '🤨', hint: '非对称大小眼 · 歪头斜瞄' },
    { id: 'thinking',  label: '思考加载', en: 'Thinking',  icon: '🤔', hint: '斜上方瞄视 · 呼吸加载三点' },
    { id: 'surprised', label: '震惊骤缩', en: 'Surprised', icon: '😲', hint: '瞳孔急剧收缩 · 圆口惊呼' },
    { id: 'shy',       label: '害羞躲闪', en: 'Shy',       icon: '😳', hint: '眼神躲闪避让 · 高亮腮红斜线' },
    { id: 'angry',     label: '生气凶萌', en: 'Angry',     icon: '😠', hint: '下压锐角眉眼 · 鼓气暴躁符号' },
    { id: 'sad',       label: '委屈泪光', en: 'Sad',       icon: '🥺', hint: '外垂眼睑 · 闪耀泪光滴落' },
    { id: 'dizzy',     label: '晕头转向', en: 'Dizzy',     icon: '😵', hint: '旋转螺旋视线 · 摇晃晕眩' },
    { id: 'sleepy',    label: '犯困打盹', en: 'Sleepy',    icon: '😴', hint: '沉重半闭眼睑 · 点头Zzz气泡' },
  ];

  const DEFAULT_CONFIG = {
    style: 'mochi',
    emotion: 'neutral',
    eyeScale: 1.0,
    eyeSpacing: 56,
    cornerRadius: 20,
    accentColor: '#FFF8EC',
    glowIntensity: 0.0,
    autoBlink: true,
    microSaccade: true,
    breathing: true,
    autoHeadFollow: true,
    showOverlayMarks: true,
    // DIY Composer & Photo-Authentic Overrides
    eyeStyleOverride: 'auto',
    mouthStyleOverride: 'auto',
    blushStyle: 'auto',
    badgeOverride: 'auto',
    faceColor: '',
    bgColor: '',
    eyeYOffset: 0,
    mouthYOffset: 0,
    mouthScale: 1.0,
  };

  /**
   * Declarative firmware-portable emotion targets.
   * All fields smoothly interpolate via spring-damper physics.
   */
  const EMOTION_PRESETS = {
    neutral: {
      eyeW: [1.0, 1.0], eyeH: [1.0, 1.0], radiusMul: 1.0,
      topLid: [0.0, 0.0], topTilt: [0.0, 0.0],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 1.0,
      gazeBias: [0.0, 0.0],
      headBias: [0.0, 0.0, 0.0],
      mouthCurve: 0.25, mouthWidth: 0.85, mouthOpen: 0.0, mouthMode: 'auto',
      eyeShape: 'normal',
      blush: 0.12, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.08,
    },
    happy: {
      eyeW: [1.08, 1.08], eyeH: [0.96, 0.96], radiusMul: 1.05,
      topLid: [0.02, 0.02], topTilt: [0.0, 0.0],
      botLid: [0.38, 0.38], botArch: [0.95, 0.95],
      pupilScale: 1.08,
      gazeBias: [0.0, -0.08],
      headBias: [0.0, 3.0, 0.0],
      mouthCurve: 0.95, mouthWidth: 1.15, mouthOpen: 0.22, mouthMode: 'smile',
      eyeShape: 'normal',
      blush: 0.65, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.45,
    },
    excited: {
      eyeW: [1.14, 1.14], eyeH: [1.12, 1.12], radiusMul: 1.1,
      topLid: [0.0, 0.0], topTilt: [0.0, 0.0],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 1.18,
      gazeBias: [0.0, -0.12],
      headBias: [0.0, 5.0, 0.0],
      mouthCurve: 1.0, mouthWidth: 1.25, mouthOpen: 0.46, mouthMode: 'smile',
      eyeShape: 'star',
      blush: 0.55, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 1.0,
    },
    love: {
      eyeW: [1.08, 1.08], eyeH: [1.04, 1.04], radiusMul: 1.1,
      topLid: [0.0, 0.0], topTilt: [0.0, 0.0],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 1.08,
      gazeBias: [0.0, -0.05],
      headBias: [0.0, 2.0, -3.5],
      mouthCurve: 0.85, mouthWidth: 0.95, mouthOpen: 0.14, mouthMode: 'cat',
      eyeShape: 'heart',
      blush: 0.9, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.42,
    },
    curious: {
      eyeW: [1.12, 0.86], eyeH: [1.14, 0.78], radiusMul: 1.05,
      topLid: [0.0, 0.14], topTilt: [-0.08, 0.12],
      botLid: [0.0, 0.12], botArch: [0.0, 0.0],
      pupilScale: 1.08,
      gazeBias: [0.42, -0.22],
      headBias: [8.0, 3.0, 9.5],
      mouthCurve: 0.12, mouthWidth: 0.65, mouthOpen: 0.18, mouthMode: 'o',
      eyeShape: 'normal',
      blush: 0.15, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.12,
    },
    thinking: {
      eyeW: [0.96, 0.96], eyeH: [0.84, 0.74], radiusMul: 0.95,
      topLid: [0.22, 0.3], topTilt: [-0.06, -0.06],
      botLid: [0.16, 0.24], botArch: [0.0, 0.0],
      pupilScale: 0.92,
      gazeBias: [0.62, -0.52],
      headBias: [10.0, 6.0, -4.0],
      mouthCurve: -0.05, mouthWidth: 0.72, mouthOpen: 0.0, mouthMode: 'wavy',
      eyeShape: 'normal',
      blush: 0.05, tear: 0.0, anger: 0.0, thinking: 1.0, sleepy: 0.0, bounce: 0.05,
    },
    surprised: {
      eyeW: [1.16, 1.16], eyeH: [1.22, 1.22], radiusMul: 1.22,
      topLid: [0.0, 0.0], topTilt: [0.0, 0.0],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 0.42,
      gazeBias: [0.0, -0.05],
      headBias: [0.0, 5.5, 0.0],
      mouthCurve: -0.1, mouthWidth: 0.68, mouthOpen: 0.76, mouthMode: 'o',
      eyeShape: 'normal',
      blush: 0.2, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.25,
    },
    shy: {
      eyeW: [0.96, 0.96], eyeH: [0.88, 0.88], radiusMul: 1.08,
      topLid: [0.18, 0.18], topTilt: [-0.12, -0.12],
      botLid: [0.16, 0.16], botArch: [0.22, 0.22],
      pupilScale: 0.94,
      gazeBias: [-0.52, 0.38],
      headBias: [-9.0, -6.0, -5.0],
      mouthCurve: 0.15, mouthWidth: 0.68, mouthOpen: 0.04, mouthMode: 'wavy',
      eyeShape: 'normal',
      blush: 1.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.15,
    },
    angry: {
      eyeW: [1.02, 1.02], eyeH: [0.88, 0.88], radiusMul: 0.85,
      topLid: [0.36, 0.36], topTilt: [0.46, 0.46],
      botLid: [0.12, 0.12], botArch: [0.0, 0.0],
      pupilScale: 0.78,
      gazeBias: [0.0, 0.08],
      headBias: [0.0, -4.5, 0.0],
      mouthCurve: -0.78, mouthWidth: 0.95, mouthOpen: 0.16, mouthMode: 'pout',
      eyeShape: 'normal',
      blush: 0.22, tear: 0.0, anger: 1.0, thinking: 0.0, sleepy: 0.0, bounce: 0.18,
    },
    sad: {
      eyeW: [0.96, 0.96], eyeH: [0.9, 0.9], radiusMul: 1.12,
      topLid: [0.28, 0.28], topTilt: [-0.4, -0.4],
      botLid: [0.1, 0.1], botArch: [0.12, 0.12],
      pupilScale: 1.08,
      gazeBias: [0.0, 0.38],
      headBias: [0.0, -8.5, 3.0],
      mouthCurve: -0.82, mouthWidth: 0.78, mouthOpen: 0.05, mouthMode: 'wavy',
      eyeShape: 'normal',
      blush: 0.32, tear: 1.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.06,
    },
    dizzy: {
      eyeW: [1.04, 1.04], eyeH: [1.02, 1.02], radiusMul: 1.25,
      topLid: [0.04, 0.04], topTilt: [0.0, 0.0],
      botLid: [0.04, 0.04], botArch: [0.0, 0.0],
      pupilScale: 1.0,
      gazeBias: [0.0, 0.0],
      headBias: [0.0, 0.0, 0.0],
      mouthCurve: -0.25, mouthWidth: 0.95, mouthOpen: 0.18, mouthMode: 'wavy',
      eyeShape: 'dizzy',
      blush: 0.42, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.3,
    },
    sleepy: {
      eyeW: [1.02, 1.02], eyeH: [0.84, 0.84], radiusMul: 1.0,
      topLid: [0.64, 0.64], topTilt: [-0.08, -0.08],
      botLid: [0.18, 0.18], botArch: [0.0, 0.0],
      pupilScale: 0.86,
      gazeBias: [0.0, 0.24],
      headBias: [0.0, -10.5, 4.5],
      mouthCurve: -0.05, mouthWidth: 0.56, mouthOpen: 0.16, mouthMode: 'o',
      eyeShape: 'normal',
      blush: 0.35, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 1.0, bounce: 0.04,
    },
  };

  /**
   * Style C (Warm Dot · 纯净无腮红版) 12-state overrides for the 'mochi' style.
   */
  const MOCHI_PRESET_OVERRIDES = {
    neutral: {
      eyeW: [1.0, 1.0], eyeH: [1.0, 1.0], radiusMul: 1.0,
      topLid: [0.0, 0.0], topTilt: [0.0, 0.0],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 1.0,
      gazeBias: [0.0, 0.0],
      headBias: [0.0, 0.0, 0.0],
      mouthCurve: 0.35, mouthWidth: 0.92, mouthOpen: 0.0, mouthMode: 'soft_smile',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.04,
      mochiMode: 'normal',
    },
    surprised: {
      eyeW: [1.08, 1.08], eyeH: [1.12, 1.12], radiusMul: 1.12,
      topLid: [0.0, 0.0], topTilt: [0.0, 0.0],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 0.74,
      gazeBias: [0.0, -0.05],
      headBias: [0.0, 5.0, 0.0],
      mouthCurve: 0.0, mouthWidth: 0.56, mouthOpen: 0.42, mouthMode: 'o',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.18,
      mochiMode: 'normal',
    },
    curious: {
      eyeW: [0.95, 1.06], eyeH: [0.85, 1.08], radiusMul: 1.04,
      topLid: [0.20, 0.0], topTilt: [0.06, -0.04],
      botLid: [0.04, 0.0], botArch: [0.0, 0.0],
      pupilScale: 1.0,
      gazeBias: [0.28, -0.20],
      headBias: [6.0, 3.0, 10.0],
      mouthCurve: 0.0, mouthWidth: 0.58, mouthOpen: 0.34, mouthMode: 'curious_o',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.08,
      mochiMode: 'normal',
    },
    excited: {
      eyeW: [1.03, 1.03], eyeH: [1.06, 1.06], radiusMul: 1.05,
      topLid: [0.0, 0.0], topTilt: [0.0, 0.0],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 1.12,
      gazeBias: [0.0, -0.06],
      headBias: [0.0, 4.0, 0.0],
      mouthCurve: 0.72, mouthWidth: 0.88, mouthOpen: 0.08, mouthMode: 'smile',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.22,
      mochiMode: 'normal',
    },
    thinking: {
      eyeW: [0.98, 0.98], eyeH: [0.90, 0.86], radiusMul: 0.96,
      topLid: [0.24, 0.24], topTilt: [-0.05, 0.05],
      botLid: [0.08, 0.08], botArch: [0.0, 0.0],
      pupilScale: 0.98,
      gazeBias: [0.34, -0.32],
      headBias: [8.0, 5.0, -3.5],
      mouthCurve: 0.0, mouthWidth: 0.65, mouthOpen: 0.0, mouthMode: 'think_dash',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 1.0, sleepy: 0.0, bounce: 0.04,
      mochiMode: 'normal',
    },
    happy: {
      eyeW: [1.06, 1.06], eyeH: [1.0, 1.0], radiusMul: 1.04,
      topLid: [0.0, 0.0], topTilt: [0.0, 0.0],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 1.0,
      gazeBias: [0.0, -0.05],
      headBias: [0.0, 3.0, 0.0],
      mouthCurve: 0.95, mouthWidth: 1.12, mouthOpen: 0.28, mouthMode: 'happy_d',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.32,
      mochiMode: 'happy_arc',
    },
    love: {
      eyeW: [1.06, 1.06], eyeH: [1.0, 1.0], radiusMul: 1.04,
      topLid: [0.0, 0.0], topTilt: [0.0, 0.0],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 1.0,
      gazeBias: [0.0, -0.04],
      headBias: [0.0, 2.0, -3.5],
      mouthCurve: 0.42, mouthWidth: 0.90, mouthOpen: 0.0, mouthMode: 'soft_smile',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.24,
      mochiMode: 'bliss_slit',
    },
    shy: {
      eyeW: [0.94, 0.94], eyeH: [0.94, 0.94], radiusMul: 1.02,
      topLid: [0.18, 0.18], topTilt: [-0.08, -0.08],
      botLid: [0.32, 0.32], botArch: [0.65, 0.65],
      pupilScale: 0.96,
      gazeBias: [-0.38, 0.08],
      headBias: [-7.0, -4.5, -4.5],
      mouthCurve: 0.45, mouthWidth: 0.62, mouthOpen: 0.0, mouthMode: 'soft_smile',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.10,
      mochiMode: 'normal',
    },
    sleepy: {
      eyeW: [1.0, 1.0], eyeH: [0.92, 0.92], radiusMul: 0.98,
      topLid: [0.62, 0.62], topTilt: [-0.04, -0.04],
      botLid: [0.06, 0.06], botArch: [0.0, 0.0],
      pupilScale: 0.98,
      gazeBias: [0.0, 0.24],
      headBias: [0.0, -9.5, 4.0],
      mouthCurve: 0.0, mouthWidth: 0.48, mouthOpen: 0.26, mouthMode: 'small_o',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 1.0, bounce: 0.03,
      mochiMode: 'normal',
    },
    dizzy: {
      eyeW: [1.06, 0.88], eyeH: [1.06, 0.86], radiusMul: 1.04,
      topLid: [0.0, 0.0], topTilt: [0.0, 0.0],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 0.94,
      gazeBias: [0.0, 0.0],
      headBias: [0.0, 0.0, 0.0],
      mouthCurve: -0.18, mouthWidth: 0.68, mouthOpen: 0.32, mouthMode: 'curious_o',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.22,
      mochiMode: 'dizzy',
    },
    sad: {
      eyeW: [0.96, 0.96], eyeH: [0.94, 0.94], radiusMul: 1.0,
      topLid: [0.24, 0.24], topTilt: [-0.32, -0.32],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 1.064,
      gazeBias: [0.0, 0.36],
      headBias: [0.0, -8.5, 3.0],
      mouthCurve: -0.65, mouthWidth: 0.78, mouthOpen: 0.0, mouthMode: 'sad_frown',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.04,
      mochiMode: 'normal',
    },
    angry: {
      eyeW: [1.0, 1.0], eyeH: [0.92, 0.92], radiusMul: 0.92,
      topLid: [0.26, 0.26], topTilt: [0.36, 0.36],
      botLid: [0.0, 0.0], botArch: [0.0, 0.0],
      pupilScale: 0.90,
      gazeBias: [0.0, 0.06],
      headBias: [0.0, -4.5, 0.0],
      mouthCurve: -0.1, mouthWidth: 0.78, mouthOpen: 0.0, mouthMode: 'pout',
      eyeShape: 'normal',
      blush: 0.0, tear: 0.0, anger: 0.0, thinking: 0.0, sleepy: 0.0, bounce: 0.14,
      mochiMode: 'normal',
    },
  };

  // ---------------------------------------------------------------------------
  // Math, Color & Spring-Damper Utilities
  // ---------------------------------------------------------------------------

  function clamp(v, min, max) {
    return v < min ? min : v > max ? max : v;
  }

  function lerp(a, b, t) {
    return a + (b - a) * t;
  }

  function hexToRgb(hex) {
    const clean = String(hex || '#00E5FF').replace('#', '').trim();
    if (clean.length === 3) {
      return {
        r: parseInt(clean[0] + clean[0], 16) || 0,
        g: parseInt(clean[1] + clean[1], 16) || 0,
        b: parseInt(clean[2] + clean[2], 16) || 0,
      };
    }
    const num = parseInt(clean.slice(0, 6), 16);
    if (Number.isNaN(num)) return { r: 0, g: 229, b: 255 };
    return { r: (num >> 16) & 255, g: (num >> 8) & 255, b: num & 255 };
  }

  function rgba(rgb, alpha) {
    return `rgba(${rgb.r}, ${rgb.g}, ${rgb.b}, ${clamp(alpha, 0, 1).toFixed(3)})`;
  }

  function mixRgb(a, b, t) {
    return {
      r: Math.round(lerp(a.r, b.r, t)),
      g: Math.round(lerp(a.g, b.g, t)),
      b: Math.round(lerp(a.b, b.b, t)),
    };
  }

  /**
   * 2nd-order spring-damper state for smooth, lively robotic motion.
   */
  class Spring {
    constructor(initial = 0, stiffness = 200, damping = 20) {
      this.value = initial;
      this.velocity = 0;
      this.target = initial;
      this.stiffness = stiffness;
      this.damping = damping;
    }

    set(target, stiffness, damping) {
      this.target = target;
      if (stiffness !== undefined) this.stiffness = stiffness;
      if (damping !== undefined) this.damping = damping;
    }

    snap(value) {
      this.value = value;
      this.target = value;
      this.velocity = 0;
    }

    step(dt) {
      const substeps = 2;
      const h = Math.min(dt, 0.05) / substeps;
      for (let i = 0; i < substeps; i++) {
        const force = (this.target - this.value) * this.stiffness;
        const accel = force - this.velocity * this.damping;
        this.velocity += accel * h;
        this.value += this.velocity * h;
      }
      return this.value;
    }
  }

  // ---------------------------------------------------------------------------
  // Firmware-Portable Vector Primitives (M5GFX / LVGL Mapping)
  // ---------------------------------------------------------------------------

  const Primitives = {
    roundRectPath(ctx, x, y, w, h, r) {
      const rr = clamp(r, 0, Math.min(w, h) * 0.5);
      ctx.beginPath();
      if (typeof ctx.roundRect === 'function') {
        ctx.roundRect(x, y, w, h, rr);
      } else {
        ctx.moveTo(x + rr, y);
        ctx.lineTo(x + w - rr, y);
        ctx.quadraticCurveTo(x + w, y, x + w, y + rr);
        ctx.lineTo(x + w, y + h - rr);
        ctx.quadraticCurveTo(x + w, y + h, x + w - rr, y + h);
        ctx.lineTo(x + rr, y + h);
        ctx.quadraticCurveTo(x, y + h, x, y + h - rr);
        ctx.lineTo(x, y + rr);
        ctx.quadraticCurveTo(x, y, x + rr, y);
      }
      ctx.closePath();
    },

    fillRoundRect(ctx, x, y, w, h, r, color) {
      if (w <= 0.5 || h <= 0.5) return;
      ctx.fillStyle = color;
      this.roundRectPath(ctx, x, y, w, h, r);
      ctx.fill();
    },

    strokeRoundRect(ctx, x, y, w, h, r, lineWidth, color) {
      if (w <= 0.5 || h <= 0.5) return;
      ctx.strokeStyle = color;
      ctx.lineWidth = lineWidth;
      this.roundRectPath(ctx, x, y, w, h, r);
      ctx.stroke();
    },

    fillCircle(ctx, cx, cy, r, color) {
      if (r <= 0.2) return;
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.arc(cx, cy, r, 0, Math.PI * 2);
      ctx.fill();
    },

    fillEllipse(ctx, cx, cy, rx, ry, rot, color) {
      if (rx <= 0.2 || ry <= 0.2) return;
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.ellipse(cx, cy, rx, ry, rot, 0, Math.PI * 2);
      ctx.fill();
    },

    fillTriangle(ctx, x0, y0, x1, y1, x2, y2, color) {
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.lineTo(x1, y1);
      ctx.lineTo(x2, y2);
      ctx.closePath();
      ctx.fill();
    },

    strokeQuadCurve(ctx, x0, y0, cx, cy, x1, y1, lineWidth, color) {
      ctx.strokeStyle = color;
      ctx.lineWidth = lineWidth;
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      ctx.beginPath();
      ctx.moveTo(x0, y0);
      ctx.quadraticCurveTo(cx, cy, x1, y1);
      ctx.stroke();
    },

    fillStar4(ctx, cx, cy, outerR, innerR, angle, color) {
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate(angle);
      ctx.fillStyle = color;
      ctx.beginPath();
      for (let i = 0; i < 8; i++) {
        const r = i % 2 === 0 ? outerR : innerR;
        const a = (i * Math.PI) / 4;
        const px = Math.cos(a) * r;
        const py = Math.sin(a) * r;
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      }
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    },

    fillHeart(ctx, cx, cy, size, angle, color) {
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate(angle);
      const s = size * 0.52;
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.moveTo(0, s * 0.92);
      ctx.bezierCurveTo(-s * 1.15, s * 0.22, -s * 1.18, -s * 0.78, -s * 0.45, -s * 0.85);
      ctx.bezierCurveTo(-s * 0.12, -s * 0.88, 0, -s * 0.52, 0, -s * 0.42);
      ctx.bezierCurveTo(0, -s * 0.52, s * 0.12, -s * 0.88, s * 0.45, -s * 0.85);
      ctx.bezierCurveTo(s * 1.18, -s * 0.78, s * 1.15, s * 0.22, 0, s * 0.92);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    },

    strokeSpiral(ctx, cx, cy, maxR, turns, startAngle, lineWidth, color) {
      const steps = 42;
      ctx.strokeStyle = color;
      ctx.lineWidth = lineWidth;
      ctx.lineCap = 'round';
      ctx.beginPath();
      for (let i = 0; i <= steps; i++) {
        const t = i / steps;
        const r = t * maxR;
        const a = startAngle + t * turns * Math.PI * 2;
        const px = cx + Math.cos(a) * r;
        const py = cy + Math.sin(a) * r;
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      }
      ctx.stroke();
    },
  };

  // ---------------------------------------------------------------------------
  // Core Expression Engine
  // ---------------------------------------------------------------------------

  class StackChanExpressionEngine {
    constructor(initialConfig = {}) {
      this.config = Object.assign({}, DEFAULT_CONFIG, initialConfig);
      if (initialConfig.style && !initialConfig.accentColor && STYLES[initialConfig.style]) {
        this.config.accentColor = STYLES[initialConfig.style].defaultAccent;
      }
      if (
        initialConfig.style &&
        initialConfig.glowIntensity === undefined &&
        STYLES[initialConfig.style] &&
        STYLES[initialConfig.style].glow !== undefined
      ) {
        this.config.glowIntensity = STYLES[initialConfig.style].glow;
      }
      this.time = 0;
      this._emotionElapsed = 0;
      this._wasSpeaking = false;
      this.fps = 60;
      this._fpsFrames = 0;
      this._fpsTimer = 0;

      // Input state
      this.inputGazeX = 0;
      this.inputGazeY = 0;
      this.externalHeadActive = false;
      this.targetHeadYaw = 0;
      this.targetHeadPitch = 0;
      this.targetHeadRoll = 0;
      this.externalMouthOpen = null; // null = emotion idle, 0..1 = active lip sync

      // Procedural oscillators & timers
      this.blinkTimer = 3.2;
      this.blinkProgress = 0;
      this.blinkActive = false;
      this.blinkAsymOffset = 0.015;
      this.doubleBlinkQueued = false;

      this.saccadeTimer = 1.4;
      this.saccadeX = 0;
      this.saccadeY = 0;

      this.shyGlanceTimer = 1.8;
      this.shyGlanceX = -0.5;

      // Scratch canvas for clean per-eye destination-out eyelid masking
      this._eyeScratch = this._createScratchCanvas(160, 160);

      // Build spring channels
      const p = this._getEffectivePreset(this.config.emotion);
      const isMochi = this.config.style === 'mochi';
      this.springs = {
        gazeX: new Spring(0, 320, 26),        // fast eye-lead
        gazeY: new Spring(0, 320, 26),
        headYaw: new Spring(0, 42, 11.5),    // heavier servo head follow
        headPitch: new Spring(0, 42, 11.5),
        headRoll: new Spring(0, 56, 13),

        eyeWL: new Spring(p.eyeW[0], 210, 19),
        eyeWR: new Spring(p.eyeW[1], 210, 19),
        eyeHL: new Spring(p.eyeH[0], 210, 19),
        eyeHR: new Spring(p.eyeH[1], 210, 19),
        radiusMul: new Spring(p.radiusMul, 190, 20),

        topLidL: new Spring(p.topLid[0], 220, 20),
        topLidR: new Spring(p.topLid[1], 220, 20),
        topTiltL: new Spring(p.topTilt[0], 190, 19),
        topTiltR: new Spring(p.topTilt[1], 190, 19),
        botLidL: new Spring(p.botLid[0], 220, 20),
        botLidR: new Spring(p.botLid[1], 220, 20),
        botArchL: new Spring(p.botArch[0], 200, 19),
        botArchR: new Spring(p.botArch[1], 200, 19),

        pupilScale: new Spring(p.pupilScale, 250, 20),
        mouthCurve: new Spring(p.mouthCurve, 210, 20),
        mouthWidth: new Spring(p.mouthWidth, 210, 20),
        mouthOpen: new Spring(p.mouthOpen, 340, 24),

        blush: new Spring(p.blush, 120, 16),
        tear: new Spring(p.tear, 110, 16),
        anger: new Spring(p.anger, 150, 18),
        thinking: new Spring(p.thinking, 130, 17),
        sleepy: new Spring(p.sleepy, 90, 15),
        bounce: new Spring(p.bounce, 120, 16),

        starWeight: new Spring(!isMochi && p.eyeShape === 'star' ? 1 : 0, 240, 18),
        heartWeight: new Spring(!isMochi && p.eyeShape === 'heart' ? 1 : 0, 240, 18),
        dizzyWeight: new Spring(!isMochi && p.eyeShape === 'dizzy' ? 1 : 0, 240, 18),
        mochiHappyArc: new Spring(isMochi && p.mochiMode === 'happy_arc' ? 1 : 0, 240, 19),
        mochiBlissSlit: new Spring(isMochi && p.mochiMode === 'bliss_slit' ? 1 : 0, 240, 19),
        mochiDizzyOffset: new Spring(isMochi && p.mochiMode === 'dizzy' ? 1 : 0, 220, 18),
        styleBlend: new Spring(isMochi ? 1 : 0, 160, 20),
      };
    }

    _getEffectivePreset(emotionId, styleId = this.config.style) {
      const resolved = emotionId === 'doubt' ? 'curious' : emotionId;
      const base = EMOTION_PRESETS[resolved] || EMOTION_PRESETS.neutral;
      if (styleId !== 'mochi') return base;
      const over = MOCHI_PRESET_OVERRIDES[resolved];
      return over ? Object.assign({}, base, over) : base;
    }

    _isSpeaking() {
      return this.externalMouthOpen !== null && this.externalMouthOpen > 0.04;
    }

    _createScratchCanvas(w, h) {
      if (typeof document === 'undefined') return null;
      const c = document.createElement('canvas');
      c.width = w;
      c.height = h;
      return c;
    }

    setConfig(partial = {}) {
      const prevStyle = this.config.style;
      Object.assign(this.config, partial);
      if (partial.style && partial.style !== prevStyle) {
        const prevMeta = STYLES[prevStyle] || {};
        const nextMeta = STYLES[this.config.style] || {};
        if (!partial.accentColor && (!this.config.accentColor || this.config.accentColor === prevMeta.defaultAccent)) {
          this.config.accentColor = nextMeta.defaultAccent || this.config.accentColor;
        }
        const prevDefaultGlow = prevMeta.glow !== undefined ? prevMeta.glow : 1.0;
        if (
          partial.glowIntensity === undefined &&
          Math.abs((Number(this.config.glowIntensity) || 0) - prevDefaultGlow) < 0.001 &&
          nextMeta.glow !== undefined
        ) {
          this.config.glowIntensity = nextMeta.glow;
        }
        this.springs.styleBlend.set(this.config.style === 'mochi' ? 1 : 0);
        if (this.config.style === 'mochi') this._emotionElapsed = 0;
        if (!partial.emotion) {
          this._applyEmotionTargets(this.config.emotion, false);
        }
      }
      if (partial.emotion) {
        this.setEmotion(partial.emotion);
      }
      return this.getConfig();
    }

    getConfig() {
      return Object.assign({}, this.config);
    }

    setStyle(styleId) {
      if (!STYLES[styleId]) return this.config.style;
      const prevStyle = this.config.style;
      this.config.style = styleId;
      const prevMeta = STYLES[prevStyle] || {};
      const nextMeta = STYLES[styleId] || {};
      if (!this.config.accentColor || this.config.accentColor === prevMeta.defaultAccent) {
        this.config.accentColor = nextMeta.defaultAccent;
      }
      const prevDefaultGlow = prevMeta.glow !== undefined ? prevMeta.glow : 1.0;
      if (
        Math.abs((Number(this.config.glowIntensity) || 0) - prevDefaultGlow) < 0.001 &&
        nextMeta.glow !== undefined
      ) {
        this.config.glowIntensity = nextMeta.glow;
      }
      this.springs.styleBlend.set(styleId === 'mochi' ? 1 : 0);
      if (styleId === 'mochi') this._emotionElapsed = 0;
      this._applyEmotionTargets(this.config.emotion, false);
      return styleId;
    }

    setEmotion(emotionId) {
      const resolvedId = emotionId === 'doubt' ? 'curious' : emotionId;
      if (!EMOTION_PRESETS[resolvedId]) return this.config.emotion;
      this.config.emotion = resolvedId;
      this._emotionElapsed = 0;
      this._applyEmotionTargets(resolvedId, true);
      return resolvedId;
    }

    _applyEmotionTargets(emotionId, withRecoil = true) {
      const p = this._getEffectivePreset(emotionId);
      const isMochi = this.config.style === 'mochi';

      // Slight snappy recoil on surprised / excited / love
      if (withRecoil) {
        if (emotionId === 'surprised') {
          this.springs.pupilScale.velocity -= 2.2;
          this.springs.eyeHL.velocity += 2.0;
          this.springs.eyeHR.velocity += 2.0;
        } else if (emotionId === 'excited' || emotionId === 'love') {
          this.springs.eyeWL.velocity += 1.2;
          this.springs.eyeWR.velocity += 1.2;
        }
      }

      this.springs.eyeWL.set(p.eyeW[0]);
      this.springs.eyeWR.set(p.eyeW[1]);
      this.springs.eyeHL.set(p.eyeH[0]);
      this.springs.eyeHR.set(p.eyeH[1]);
      this.springs.radiusMul.set(p.radiusMul);

      this.springs.topLidL.set(p.topLid[0]);
      this.springs.topLidR.set(p.topLid[1]);
      this.springs.topTiltL.set(p.topTilt[0]);
      this.springs.topTiltR.set(p.topTilt[1]);
      this.springs.botLidL.set(p.botLid[0]);
      this.springs.botLidR.set(p.botLid[1]);
      this.springs.botArchL.set(p.botArch[0]);
      this.springs.botArchR.set(p.botArch[1]);

      this.springs.pupilScale.set(p.pupilScale);
      this.springs.mouthCurve.set(p.mouthCurve);
      this.springs.mouthWidth.set(p.mouthWidth);
      if (this.externalMouthOpen === null) {
        this.springs.mouthOpen.set(p.mouthOpen);
      }

      this.springs.blush.set(p.blush);
      this.springs.tear.set(p.tear);
      this.springs.anger.set(p.anger);
      this.springs.thinking.set(p.thinking);
      this.springs.sleepy.set(p.sleepy);
      this.springs.bounce.set(p.bounce);

      this.springs.starWeight.set(!isMochi && p.eyeShape === 'star' ? 1 : 0);
      this.springs.heartWeight.set(!isMochi && p.eyeShape === 'heart' ? 1 : 0);
      this.springs.dizzyWeight.set(!isMochi && p.eyeShape === 'dizzy' ? 1 : 0);
      this.springs.mochiHappyArc.set(isMochi && p.mochiMode === 'happy_arc' ? 1 : 0);
      this.springs.mochiBlissSlit.set(isMochi && p.mochiMode === 'bliss_slit' ? 1 : 0);
      this.springs.mochiDizzyOffset.set(isMochi && p.mochiMode === 'dizzy' ? 1 : 0);
    }

    setGaze(gx, gy) {
      this.inputGazeX = clamp(Number(gx) || 0, -1, 1);
      this.inputGazeY = clamp(Number(gy) || 0, -1, 1);
    }

    setHeadAngles(yaw, pitch, roll = 0, options = {}) {
      if (yaw === null) {
        this.externalHeadActive = false;
        return;
      }
      this.externalHeadActive = true;
      this.targetHeadYaw = clamp(Number(yaw) || 0, -45, 45);
      this.targetHeadPitch = clamp(Number(pitch) || 0, -30, 30);
      this.targetHeadRoll = clamp(Number(roll) || 0, -25, 25);
      if (options.immediate) {
        this.springs.headYaw.snap(this.targetHeadYaw);
        this.springs.headPitch.snap(this.targetHeadPitch);
        this.springs.headRoll.snap(this.targetHeadRoll);
      }
    }

    setAutoHeadFollow(enabled) {
      this.config.autoHeadFollow = Boolean(enabled);
      if (enabled) {
        this.externalHeadActive = false;
      }
    }

    setMouthOpen(level) {
      const wasSpeaking = this._isSpeaking();
      if (level === null || level === false || level === undefined) {
        this.externalMouthOpen = null;
        const p = this._getEffectivePreset(this.config.emotion);
        this.springs.mouthOpen.set(p.mouthOpen);
      } else {
        this.externalMouthOpen = clamp(Number(level) || 0, 0, 1);
        this.springs.mouthOpen.set(this.externalMouthOpen);
      }
      const isSpeaking = this._isSpeaking();
      if (!wasSpeaking && isSpeaking && this.blinkTimer > 2.2) {
        this.blinkTimer = 2.2;
      }
      this._wasSpeaking = isSpeaking;
    }

    triggerBlink(doubleChance = false) {
      if (this.blinkActive) return;
      this.blinkActive = true;
      this.blinkProgress = 0;
      this.blinkAsymOffset = (Math.random() > 0.5 ? 1 : -1) * (0.04 + Math.random() * 0.05);
      const doubleProb = this._isSpeaking() ? 0.42 : 0.18;
      this.doubleBlinkQueued = doubleChance && Math.random() < doubleProb;
    }

    getState() {
      return {
        style: this.config.style,
        emotion: this.config.emotion,
        gaze: {
          x: Number(this.springs.gazeX.value.toFixed(3)),
          y: Number(this.springs.gazeY.value.toFixed(3)),
          targetX: Number(this.inputGazeX.toFixed(3)),
          targetY: Number(this.inputGazeY.toFixed(3)),
        },
        headAngles: {
          yaw: Number(this.springs.headYaw.value.toFixed(1)),
          pitch: Number(this.springs.headPitch.value.toFixed(1)),
          roll: Number(this.springs.headRoll.value.toFixed(1)),
        },
        mouthOpen: Number(this.springs.mouthOpen.value.toFixed(3)),
        blinking: this.blinkActive,
        fps: Math.round(this.fps),
      };
    }

    exportFirmwareJSON() {
      const preset = this._getEffectivePreset(this.config.emotion);
      return {
        schema: 'stackchan-expression-v1',
        display: { width: CANVAS_WIDTH, height: CANVAS_HEIGHT, targetHardware: 'M5Stack CoreS3 (ESP32-S3)' },
        activeConfig: this.getConfig(),
        activeEmotionParams: preset,
        allEmotionPresets: EMOTION_PRESETS,
      };
    }

    // -------------------------------------------------------------------------
    // Frame Update (60fps Physics + Procedural Lifelike Behaviors)
    // -------------------------------------------------------------------------

    update(dt = 1 / 60) {
      const safeDt = clamp(dt, 0.001, 0.05);
      this.time += safeDt;
      this._emotionElapsed += safeDt;

      // FPS counter
      this._fpsFrames += 1;
      this._fpsTimer += safeDt;
      if (this._fpsTimer >= 0.5) {
        this.fps = this._fpsFrames / this._fpsTimer;
        this._fpsFrames = 0;
        this._fpsTimer = 0;
      }

      const preset = this._getEffectivePreset(this.config.emotion);
      const isSpeaking = this._isSpeaking();
      if (!this._wasSpeaking && isSpeaking && this.blinkTimer > 2.2) {
        this.blinkTimer = 2.2;
      }
      this._wasSpeaking = isSpeaking;

      // 1. Micro-saccades
      if (this.config.microSaccade && this.config.emotion !== 'dizzy') {
        this.saccadeTimer -= safeDt;
        if (this.saccadeTimer <= 0) {
          this.saccadeTimer = 0.9 + Math.random() * 1.9;
          const amp = this.config.emotion === 'sleepy' ? 0.03 : 0.09;
          this.saccadeX = (Math.random() - 0.5) * 2 * amp;
          this.saccadeY = (Math.random() - 0.5) * 2 * amp * 0.7;
        }
      } else {
        this.saccadeX = 0;
        this.saccadeY = 0;
      }

      // Shy eye evasion drift
      if (this.config.emotion === 'shy') {
        this.shyGlanceTimer -= safeDt;
        if (this.shyGlanceTimer <= 0) {
          this.shyGlanceTimer = 1.4 + Math.random() * 1.6;
          this.shyGlanceX = this.shyGlanceX < 0 ? 0.45 : -0.55;
        }
      }

      // 2. Blinking (natural asymmetric 3-5s idle, 1.3-2.7s conversational while speaking)
      if (this.config.autoBlink) {
        this.blinkTimer -= safeDt;
        if (this.blinkTimer <= 0 && !this.blinkActive) {
          this.triggerBlink(true);
          if (isSpeaking) {
            this.blinkTimer = 1.3 + Math.random() * 1.4;
          } else {
            const intervalScale = this.config.emotion === 'sleepy' ? 0.7 : this.config.emotion === 'excited' ? 0.85 : 1.0;
            this.blinkTimer = (3.0 + Math.random() * 2.2) * intervalScale;
          }
        }
      }

      if (this.blinkActive) {
        const blinkSpeed = this.config.emotion === 'sleepy' ? 2.6 : 4.6; // ~215ms full blink
        this.blinkProgress += safeDt * blinkSpeed;
        if (this.blinkProgress >= 1.0) {
          this.blinkActive = false;
          this.blinkProgress = 0;
          if (this.doubleBlinkQueued) {
            this.doubleBlinkQueued = false;
            this.triggerBlink(false);
          }
        }
      }

      // 3. Gaze + Servo Head Follow (eye-lead + delayed smooth mechanical head)
      let desiredGazeX = this.inputGazeX + preset.gazeBias[0] + this.saccadeX;
      let desiredGazeY = this.inputGazeY + preset.gazeBias[1] + this.saccadeY;

      if (this.config.emotion === 'shy' && Math.abs(this.inputGazeX) < 0.15) {
        desiredGazeX = this.shyGlanceX + this.saccadeX;
      } else if (this.config.emotion === 'dizzy') {
        desiredGazeX = Math.cos(this.time * 4.5) * 0.18;
        desiredGazeY = Math.sin(this.time * 4.5) * 0.14;
      }

      desiredGazeX = clamp(desiredGazeX, -1.1, 1.1);
      desiredGazeY = clamp(desiredGazeY, -1.0, 1.0);

      // Compute head angles from input gaze when in auto-follow mode
      const breathPitch = this.config.breathing ? Math.sin(this.time * 1.7) * 1.3 : 0;
      const sleepyNod = this.config.emotion === 'sleepy'
        ? Math.max(0, Math.sin(this.time * 1.15)) * -7.5 + (Math.sin(this.time * 2.3) > 0.94 ? 5.0 : 0)
        : 0;
      const dizzySwayYaw = this.config.emotion === 'dizzy' ? Math.sin(this.time * 2.4) * 9.0 : 0;
      const dizzySwayRoll = this.config.emotion === 'dizzy' ? Math.sin(this.time * 3.1) * 8.5 : 0;

      if (this.externalHeadActive) {
        this.springs.headYaw.set(this.targetHeadYaw);
        this.springs.headPitch.set(this.targetHeadPitch);
        this.springs.headRoll.set(this.targetHeadRoll);
      } else if (this.config.autoHeadFollow) {
        const yawTarget = clamp(this.inputGazeX * 32 + preset.headBias[0] + dizzySwayYaw, -40, 40);
        const pitchTarget = clamp(-this.inputGazeY * 20 + preset.headBias[1] + breathPitch + sleepyNod, -26, 26);
        const rollTarget = clamp(preset.headBias[2] + dizzySwayRoll + this.inputGazeX * 2.5, -20, 20);
        this.springs.headYaw.set(yawTarget);
        this.springs.headPitch.set(pitchTarget);
        this.springs.headRoll.set(rollTarget);
      } else {
        this.springs.headYaw.set(preset.headBias[0] + dizzySwayYaw);
        this.springs.headPitch.set(preset.headBias[1] + breathPitch + sleepyNod);
        this.springs.headRoll.set(preset.headBias[2] + dizzySwayRoll);
      }

      // VOR eye-lead effect: as the head turns toward target, eyes naturally settle slightly back
      const headLeadOffsetX = this.config.autoHeadFollow && !this.externalHeadActive
        ? (this.springs.headYaw.value / 32) * 0.28
        : 0;
      const headLeadOffsetY = this.config.autoHeadFollow && !this.externalHeadActive
        ? (-this.springs.headPitch.value / 20) * 0.24
        : 0;

      this.springs.gazeX.set(desiredGazeX - headLeadOffsetX);
      this.springs.gazeY.set(desiredGazeY - headLeadOffsetY);

      // Step all springs
      const keys = Object.keys(this.springs);
      for (let i = 0; i < keys.length; i++) {
        this.springs[keys[i]].step(safeDt);
      }
    }

    // -------------------------------------------------------------------------
    // Render Pipeline (320x240)
    // -------------------------------------------------------------------------

    render(ctx) {
      const styleId = this.config.style;
      const styleMeta = STYLES[styleId] || STYLES.cyber;
      const isClassic = styleId === 'classic';
      const primaryHex = (this.config.faceColor && this.config.faceColor.trim())
        ? this.config.faceColor.trim()
        : (this.config.accentColor || styleMeta.defaultAccent);
      const bgHex = (this.config.bgColor && this.config.bgColor.trim())
        ? this.config.bgColor.trim()
        : styleMeta.bgHex;
      const accentRgb = hexToRgb(primaryHex);
      const glow = clamp(this.config.glowIntensity, 0, 1.5);

      const s = this.springs;
      const gazeX = s.gazeX.value;
      const gazeY = s.gazeY.value;

      // Procedural breathing & excitement bounce
      const breathY = this.config.breathing ? Math.sin(this.time * 1.7) * 1.4 : 0;
      const bounceVal = s.bounce.value;
      const bounceY = bounceVal > 0.02
        ? -Math.abs(Math.sin(this.time * (this.config.emotion === 'excited' ? 8.5 : 4.8))) * bounceVal * 5.2
        : 0;
      const angerShakeX = s.anger.value > 0.1
        ? Math.sin(this.time * 36) * s.anger.value * 0.9
        : 0;

      // Face anchor center with subtle head-turn parallax
      const faceCenterX = CANVAS_WIDTH * 0.5 + (s.headYaw.value / 35) * 6 + angerShakeX;
      const faceCenterY = (isClassic ? 116 : 114) + (-s.headPitch.value / 22) * 5 + breathY + bounceY;
      const rollRad = (s.headRoll.value * Math.PI) / 180;

      // 1. Background
      ctx.save();
      ctx.fillStyle = bgHex;
      ctx.fillRect(0, 0, CANVAS_WIDTH, CANVAS_HEIGHT);

      // Subtle OLED radial ambience (disabled when glowIntensity <= 0.02 for pure OLED black)
      if (glow > 0.02) {
        const ambGrad = ctx.createRadialGradient(
          faceCenterX, faceCenterY - 8, 12,
          faceCenterX, faceCenterY, 175
        );
        const ambAlpha = isClassic ? 0.028 * glow : (styleId === 'cyber' ? 0.085 : 0.065) * glow;
        ambGrad.addColorStop(0, rgba(accentRgb, ambAlpha));
        ambGrad.addColorStop(1, 'rgba(0, 0, 0, 0)');
        ctx.fillStyle = ambGrad;
        ctx.fillRect(0, 0, CANVAS_WIDTH, CANVAS_HEIGHT);
      }

      // Rotate face plane gently for head Roll (curious / dizzy / sleepy)
      ctx.save();
      ctx.translate(faceCenterX, faceCenterY);
      ctx.rotate(rollRad);

      // Compute blink curves for Left / Right (asymmetric closing & slower opening)
      const blinkL = this._computeBlinkFactor(-this.blinkAsymOffset);
      const blinkR = this._computeBlinkFactor(this.blinkAsymOffset);

      // Eye base metrics
      const eyeScale = clamp(this.config.eyeScale, 0.65, 1.4);
      const halfSpacing = clamp(this.config.eyeSpacing, 34, 80);
      const eyeYOff = clamp(Number(this.config.eyeYOffset) || 0, -25, 25);
      const mouthYOff = clamp(Number(this.config.mouthYOffset) || 0, -25, 25);
      const baseW = 58 * eyeScale;
      const baseH = 64 * eyeScale;
      const baseR = clamp(this.config.cornerRadius * s.radiusMul.value * eyeScale, 2, 34);

      const isMochi = styleId === 'mochi';
      const eyeOffsetX = gazeX * (isClassic ? 10.0 : (isMochi ? 14.5 : 11.5));
      const eyeOffsetY = gazeY * (isClassic ? 7.5 : (isMochi ? 10.5 : 8.5));
      const eyeBaseY = (isClassic ? -4 : -12) + eyeYOff;

      const leftEye = {
        side: -1,
        cx: -halfSpacing + eyeOffsetX,
        cy: eyeBaseY + eyeOffsetY,
        w: baseW * s.eyeWL.value,
        h: baseH * s.eyeHL.value,
        r: baseR,
        eyeScale,
        topLid: clamp(s.topLidL.value + blinkL * (1 - s.topLidL.value), 0, 1),
        topTilt: s.topTiltL.value,
        botLid: clamp(s.botLidL.value + blinkL * 0.28 * (1 - s.botLidL.value), 0, 1),
        botArch: s.botArchL.value,
        blink: blinkL,
        gazeX,
        gazeY,
        pupilScale: s.pupilScale.value,
      };

      const rightEye = {
        side: 1,
        cx: halfSpacing + eyeOffsetX,
        cy: eyeBaseY + eyeOffsetY,
        w: baseW * s.eyeWR.value,
        h: baseH * s.eyeHR.value,
        r: baseR,
        eyeScale,
        topLid: clamp(s.topLidR.value + blinkR * (1 - s.topLidR.value), 0, 1),
        topTilt: -s.topTiltR.value,
        botLid: clamp(s.botLidR.value + blinkR * 0.28 * (1 - s.botLidR.value), 0, 1),
        botArch: s.botArchR.value,
        blink: blinkR,
        gazeX,
        gazeY,
        pupilScale: s.pupilScale.value,
      };

      // 2. Cheek Blushes
      this._renderCheekBlushes(
        ctx,
        styleId,
        accentRgb,
        glow,
        halfSpacing,
        eyeOffsetX,
        eyeOffsetY + eyeYOff,
        s.blush.value
      );

      // 3. Render Left & Right Eyes
      this._renderEye(ctx, leftEye, styleId, accentRgb, glow);
      this._renderEye(ctx, rightEye, styleId, accentRgb, glow);

      // 4. Mouth (shifts subtly with gaze for 2.5D head turn)
      const mouthBaseY = (isClassic ? 22 : 44) + mouthYOff;
      this._renderMouth(ctx, styleId, accentRgb, glow, eyeOffsetX * 0.38, mouthBaseY + eyeOffsetY * 0.35);

      // 5. Emotion Overlays (tears, anger mark, thinking dots, Zzz, floating hearts)
      if (this.config.showOverlayMarks) {
        this._renderOverlays(ctx, styleId, accentRgb, glow, leftEye, rightEye);
      }

      ctx.restore(); // undo face plane transform

      // 6. Screen-space Top-Right Badge (for Classic Photo 1 style or DIY badgeOverride)
      if (this.config.showOverlayMarks) {
        this._renderCornerBadge(ctx, styleId, accentRgb, glow);
      }

      ctx.restore();
    }

    _computeBlinkFactor(asymShift) {
      if (!this.blinkActive) return 0;
      const t = clamp(this.blinkProgress + asymShift, 0, 1);
      // Fast close (0..0.32), brief hold (0.32..0.44), smooth open (0.44..1.0)
      if (t < 0.32) {
        const u = t / 0.32;
        return u * u;
      }
      if (t < 0.44) return 1.0;
      const u = (t - 0.44) / 0.56;
      return 1.0 - (1.0 - (1.0 - u) * (1.0 - u));
    }

    // -------------------------------------------------------------------------
    // Eye Rendering (Normal + Morph Shapes: Star, Heart, Dizzy)
    // -------------------------------------------------------------------------

    _renderEye(ctx, eye, styleId, accentRgb, glow) {
      const override = this.config.eyeStyleOverride;
      if (override && override !== 'auto') {
        this._renderClassicOrOverrideEye(ctx, eye, override, styleId, accentRgb, glow);
        return;
      }

      if (styleId === 'classic') {
        const mapped = (CLASSIC_EMOTION_MAP[this.config.emotion] || CLASSIC_EMOTION_MAP.neutral).eyeType;
        this._renderClassicOrOverrideEye(ctx, eye, mapped, styleId, accentRgb, glow);
        return;
      }

      const s = this.springs;
      const isMochi = styleId === 'mochi';
      const starW = isMochi ? 0 : s.starWeight.value;
      const heartW = isMochi ? 0 : s.heartWeight.value;
      const dizzyW = isMochi ? 0 : s.dizzyWeight.value;
      const specialW = clamp(starW + heartW + dizzyW, 0, 1);
      const normalW = clamp(1 - specialW, 0, 1);

      if (normalW > 0.02) {
        ctx.save();
        ctx.globalAlpha *= normalW;
        if (styleId === 'cyber') {
          this._renderCyberNormalEye(ctx, eye, accentRgb, glow);
        } else {
          this._renderMochiNormalEye(ctx, eye, accentRgb, glow);
        }
        ctx.restore();
      }

      if (starW > 0.02) {
        this._renderStarEye(ctx, eye, styleId, accentRgb, glow, starW);
      }
      if (heartW > 0.02) {
        this._renderHeartEye(ctx, eye, styleId, accentRgb, glow, heartW);
      }
      if (dizzyW > 0.02) {
        this._renderDizzyEye(ctx, eye, styleId, accentRgb, glow, dizzyW);
      }
    }

    _renderClassicOrOverrideEye(ctx, eye, eyeType, styleId, accentRgb, glow) {
      const { cx, cy, w, h, side, blink, topTilt, pupilScale, eyeScale } = eye;
      const isClassic = styleId === 'classic';
      // Compact cute proportions matching Photo 1 in classic mode, larger in cyber/mochi
      const sizeScale = isClassic ? 0.52 : 0.85;
      const ew = Math.max(12, w * sizeScale);
      const eh = Math.max(10, h * sizeScale);

      const coreCol = rgba(accentRgb, 1);
      const glowCol = rgba(accentRgb, (isClassic ? 0.14 : 0.3) * glow);
      const useGlow = !isClassic && glow > 0.05;

      // Resolve 'wink': left eye stays dome/dot, right eye turns into cheerful '>' wink
      let shape = eyeType;
      if (shape === 'wink') {
        shape = side < 0 ? 'dome' : 'squeeze';
      }

      if (shape === 'star') {
        const starEye = isClassic ? Object.assign({}, eye, { w: ew * 1.4, h: eh * 1.4 }) : eye;
        this._renderStarEye(ctx, starEye, styleId, accentRgb, glow, 1);
        return;
      }
      if (shape === 'heart') {
        const heartEye = isClassic ? Object.assign({}, eye, { w: ew * 1.25, h: eh * 1.25 }) : eye;
        this._renderHeartEye(ctx, heartEye, styleId, accentRgb, glow, 1);
        return;
      }
      if (shape === 'dizzy') {
        const dizzyEye = isClassic ? Object.assign({}, eye, { w: ew * 1.25, h: eh * 1.25 }) : eye;
        this._renderDizzyEye(ctx, dizzyEye, styleId, accentRgb, glow, 1);
        return;
      }

      // Full blink flattens dome/dot/arc into crisp horizontal line
      if (blink > 0.84 && shape !== 'squeeze') {
        const lineW = ew * 0.92;
        if (useGlow) Primitives.fillRoundRect(ctx, cx - lineW * 0.5, cy, lineW, 4, 2, glowCol);
        Primitives.fillRoundRect(ctx, cx - lineW * 0.5, cy + 1, lineW, 3.2, 1.6, coreCol);
        return;
      }

      if (shape === 'line') {
        const lineW = ew * 0.92;
        const lineH = 4.2 * eyeScale;
        if (useGlow) {
          Primitives.fillRoundRect(ctx, cx - lineW * 0.5 - 2, cy - lineH * 0.5 - 2, lineW + 4, lineH + 4, 4, glowCol);
        }
        Primitives.fillRoundRect(ctx, cx - lineW * 0.5, cy - lineH * 0.5, lineW, lineH, lineH * 0.5, coreCol);
        return;
      }

      if (shape === 'arc') {
        const squash = 1 - blink;
        const rx = ew * 0.48;
        const endY = cy + eh * 0.12;
        const ctrlY = cy - eh * 0.58 * squash;
        const lw = isClassic ? 4.4 * eyeScale : 5.2 * eyeScale;
        if (useGlow) {
          Primitives.strokeQuadCurve(ctx, cx - rx, endY, cx, ctrlY, cx + rx, endY, lw + 4, glowCol);
        }
        Primitives.strokeQuadCurve(ctx, cx - rx, endY, cx, ctrlY, cx + rx, endY, lw, coreCol);
        return;
      }

      if (shape === 'squeeze') {
        // Cute '>  <' angled squeeze eyes
        const dir = side < 0 ? 1 : -1; // left points right (>), right points left (<)
        const sw = ew * 0.36;
        const sh = eh * 0.36 * (1 - blink * 0.4);
        const lw = isClassic ? 4.2 * eyeScale : 5.0 * eyeScale;
        for (const pass of (useGlow ? [{ w: lw + 4, c: glowCol }, { w: lw, c: coreCol }] : [{ w: lw, c: coreCol }])) {
          ctx.strokeStyle = pass.c;
          ctx.lineWidth = pass.w;
          ctx.lineCap = 'round';
          ctx.lineJoin = 'round';
          ctx.beginPath();
          ctx.moveTo(cx - dir * sw, cy - sh);
          ctx.lineTo(cx + dir * sw, cy);
          ctx.lineTo(cx - dir * sw, cy + sh);
          ctx.stroke();
        }
        return;
      }

      if (shape === 'dot') {
        const r = Math.min(ew, eh) * 0.38 * clamp(pupilScale < 0.7 ? 0.68 : 1, 0.5, 1.2);
        const ry = Math.max(2.2, r * (1 - blink * 0.88));
        ctx.save();
        if (Math.abs(topTilt) > 0.08) {
          ctx.beginPath();
          const cutY = cy - ry * 0.2;
          const dy = Math.tan(topTilt) * r;
          ctx.moveTo(cx - r - 6, cutY - dy);
          ctx.lineTo(cx + r + 6, cutY + dy);
          ctx.lineTo(cx + r + 6, cy + ry + 8);
          ctx.lineTo(cx - r - 6, cy + ry + 8);
          ctx.closePath();
          ctx.clip();
        }
        if (useGlow) Primitives.fillEllipse(ctx, cx, cy, r + 3, ry + 3, 0, glowCol);
        Primitives.fillEllipse(ctx, cx, cy, r, ry, 0, coreCol);
        ctx.restore();
        return;
      }

      // Default 'dome': Photo 1's iconic flat-bottomed semicircle dome eye!
      const domeR = ew * 0.44;
      const domeH = Math.max(2.2, eh * 0.44 * (1 - blink * 0.88));
      const baseLineY = cy + eh * 0.14;
      ctx.save();
      if (Math.abs(topTilt) > 0.08) {
        // Slanted angry/sad eyelid cut across top of dome
        const cutY = baseLineY - domeH * 0.55;
        const dy = Math.tan(topTilt) * domeR * 1.1;
        ctx.beginPath();
        ctx.moveTo(cx - domeR - 6, cutY - dy);
        ctx.lineTo(cx + domeR + 6, cutY + dy);
        ctx.lineTo(cx + domeR + 6, baseLineY + 6);
        ctx.lineTo(cx - domeR - 6, baseLineY + 6);
        ctx.closePath();
        ctx.clip();
      }
      if (useGlow) {
        ctx.save();
        ctx.translate(cx, baseLineY);
        ctx.scale(1, (domeH + 3) / (domeR + 3));
        ctx.fillStyle = glowCol;
        ctx.beginPath();
        ctx.arc(0, 0, domeR + 3, Math.PI, 0, false);
        ctx.closePath();
        ctx.fill();
        ctx.restore();
      }
      ctx.translate(cx, baseLineY);
      ctx.scale(1, domeH / domeR);
      ctx.fillStyle = coreCol;
      ctx.beginPath();
      ctx.arc(0, 0, domeR, Math.PI, 0, false);
      ctx.closePath();
      ctx.fill();
      ctx.restore();
    }

    _renderCyberNormalEye(ctx, eye, accentRgb, glow) {
      const { cx, cy, w, h, r, topLid, topTilt, botLid, botArch, blink, gazeX, gazeY, pupilScale } = eye;
      const openFrac = clamp(1 - topLid - botLid * (1 - botArch * 0.45), 0, 1);

      // Completely closed blink line
      if (openFrac < 0.08 || blink > 0.92) {
        const lineY = cy + h * 0.08;
        const glowCol = rgba(accentRgb, 0.35 * glow);
        const coreCol = rgba(mixRgb(accentRgb, { r: 240, g: 252, b: 255 }, 0.35), 0.95);
        Primitives.strokeQuadCurve(ctx, cx - w * 0.46, lineY, cx, lineY + 4, cx + w * 0.46, lineY, 5.5, glowCol);
        Primitives.strokeQuadCurve(ctx, cx - w * 0.46, lineY, cx, lineY + 4, cx + w * 0.46, lineY, 2.8, coreCol);
        return;
      }

      // Draw into per-eye scratch canvas so destination-out masks cleanly with zero seam
      const scratch = this._eyeScratch;
      if (!scratch) {
        // Headless fallback
        Primitives.fillRoundRect(ctx, cx - w * 0.5, cy - h * 0.5, w, h, r, rgba(accentRgb, 1));
        return;
      }

      const sw = scratch.width;
      const sh = scratch.height;
      const sx = sw * 0.5;
      const sy = sh * 0.5;
      const sctx = scratch.getContext('2d');
      sctx.clearRect(0, 0, sw, sh);

      // Outer concentric glow inside scratch
      if (glow > 0.05) {
        Primitives.fillRoundRect(sctx, sx - w * 0.5 - 6, sy - h * 0.5 - 6, w + 12, h + 12, r + 5, rgba(accentRgb, 0.14 * glow));
        Primitives.fillRoundRect(sctx, sx - w * 0.5 - 3, sy - h * 0.5 - 3, w + 6, h + 6, r + 2.5, rgba(accentRgb, 0.24 * glow));
      }

      // Main glowing eye gradient
      const brightTop = mixRgb(accentRgb, { r: 235, g: 252, b: 255 }, 0.26);
      const deepBot = mixRgb(accentRgb, { r: 6, g: 28, b: 56 }, 0.22);
      const grad = sctx.createLinearGradient(0, sy - h * 0.5, 0, sy + h * 0.5);
      grad.addColorStop(0, rgba(brightTop, 1));
      grad.addColorStop(0.55, rgba(accentRgb, 1));
      grad.addColorStop(1, rgba(deepBot, 1));
      Primitives.fillRoundRect(sctx, sx - w * 0.5, sy - h * 0.5, w, h, r, grad);

      // Inner parallax lens core + specular highlight
      const px = sx + gazeX * 5.2;
      const py = sy + gazeY * 4.2;
      const innerW = w * 0.52 * pupilScale;
      const innerH = h * 0.56 * pupilScale;

      if (pupilScale < 0.72) {
        // Surprised aperture contraction: glowing concentric pupil ring
        Primitives.fillRoundRect(sctx, px - innerW * 0.85, py - innerH * 0.85, innerW * 1.7, innerH * 1.7, Math.max(4, r * 0.45), 'rgba(5, 16, 36, 0.35)');
        Primitives.fillRoundRect(sctx, px - innerW * 0.5, py - innerH * 0.5, innerW, innerH, Math.max(3, r * 0.35), 'rgba(245, 254, 255, 0.94)');
      } else {
        // Subtle 3D optic depth highlight
        Primitives.fillRoundRect(
          sctx,
          px - innerW * 0.5,
          py - innerH * 0.5,
          innerW,
          innerH,
          Math.max(4, r * 0.5),
          'rgba(255, 255, 255, 0.2)'
        );
        // Crisp top-left cyber glint
        Primitives.fillCircle(sctx, px - w * 0.16, py - h * 0.18, Math.max(2.5, w * 0.065), 'rgba(255, 255, 255, 0.72)');
      }

      // Eyelid cutouts via destination-out
      sctx.save();
      sctx.globalCompositeOperation = 'destination-out';
      sctx.fillStyle = '#000';

      if (topLid > 0.005) {
        const drop = topLid * h;
        const tiltDy = Math.tan(topTilt) * w * 0.5;
        const cutYLeft = sy - h * 0.5 + drop - tiltDy;
        const cutYRight = sy - h * 0.5 + drop + tiltDy;
        sctx.beginPath();
        sctx.moveTo(0, 0);
        sctx.lineTo(sw, 0);
        sctx.lineTo(sw, cutYRight);
        sctx.lineTo(sx + w * 0.5 + 12, cutYRight);
        sctx.lineTo(sx - w * 0.5 - 12, cutYLeft);
        sctx.lineTo(0, cutYLeft);
        sctx.closePath();
        sctx.fill();
      }

      if (botLid > 0.005) {
        const rise = botLid * h;
        const baseCutY = sy + h * 0.5 - rise;
        const archPeakY = baseCutY - botArch * h * 0.92;
        sctx.beginPath();
        sctx.moveTo(0, sh);
        sctx.lineTo(0, baseCutY + 8);
        sctx.lineTo(sx - w * 0.56, baseCutY + 6);
        sctx.quadraticCurveTo(sx, archPeakY, sx + w * 0.56, baseCutY + 6);
        sctx.lineTo(sw, baseCutY + 8);
        sctx.lineTo(sw, sh);
        sctx.closePath();
        sctx.fill();
      }
      sctx.restore();

      // Composite eye onto main canvas
      ctx.drawImage(scratch, cx - sx, cy - sy);

      // Subtle bright mechanical rim along heavy top lid (angry / sleepy / squint)
      if (topLid > 0.18 && topLid < 0.9) {
        const drop = topLid * h;
        const tiltDy = Math.tan(topTilt) * w * 0.5;
        ctx.strokeStyle = rgba(mixRgb(accentRgb, { r: 255, g: 255, b: 255 }, 0.45), 0.7);
        ctx.lineWidth = 1.6;
        ctx.lineCap = 'round';
        ctx.beginPath();
        ctx.moveTo(cx - w * 0.48, cy - h * 0.5 + drop - tiltDy);
        ctx.lineTo(cx + w * 0.48, cy - h * 0.5 + drop + tiltDy);
        ctx.stroke();
      }
    }

    _renderMochiNormalEye(ctx, eye, accentRgb, glow) {
      const { cx, cy, w, h, r, topLid, topTilt, botLid, botArch, blink, gazeX, gazeY, pupilScale } = eye;
      const warmCol = rgba(accentRgb, 1);
      const s = this.springs;
      const happyW = s.mochiHappyArc ? s.mochiHappyArc.value : 0;
      const blissW = s.mochiBlissSlit ? s.mochiBlissSlit.value : 0;
      const openFrac = clamp(1 - topLid - botLid * (1 - botArch * 0.35), 0, 1);

      // 08 摸头享受: cozy downward-curved relaxed squint slit ◡ ◡
      if (blissW > 0.52) {
        const slitAlpha = clamp((blissW - 0.52) / 0.35, 0.25, 1);
        const squash = 1 - blink * 0.55;
        const bw = w * 0.92;
        const bh = h * 0.14 * squash;
        const thick = Math.max(4.5, w * 0.125);
        const cyBase = cy + 2.0;
        const endY = cyBase - 0.55 * bh;
        const ctrlY = cyBase + 1.45 * bh;
        ctx.save();
        ctx.globalAlpha *= slitAlpha;
        if (glow > 0.05) {
          Primitives.strokeQuadCurve(ctx, cx - bw * 0.5, endY, cx, ctrlY, cx + bw * 0.5, endY, thick + 4, rgba(accentRgb, 0.22 * glow));
        }
        Primitives.strokeQuadCurve(ctx, cx - bw * 0.5, endY, cx, ctrlY, cx + bw * 0.5, endY, thick, warmCol);
        ctx.restore();
        return;
      }

      // 07 开心笑眼: smooth upward curved warm-white arc ◠ ◠
      if (happyW > 0.52) {
        const archAlpha = clamp((happyW - 0.52) / 0.35, 0.25, 1);
        const squash = 1 - blink * 0.42;
        const bw = w * 0.92;
        const bh = h * 0.24 * squash;
        const thick = Math.max(4.5, w * 0.125);
        const cyBase = cy + 2.0 + blink * 2.0;
        const endY = cyBase + 0.45 * bh;
        const ctrlY = cyBase - 1.65 * bh;
        ctx.save();
        ctx.globalAlpha *= archAlpha;
        if (glow > 0.05) {
          Primitives.strokeQuadCurve(ctx, cx - bw * 0.5, endY, cx, ctrlY, cx + bw * 0.5, endY, thick + 4, rgba(accentRgb, 0.22 * glow));
        }
        Primitives.strokeQuadCurve(ctx, cx - bw * 0.5, endY, cx, ctrlY, cx + bw * 0.5, endY, thick, warmCol);
        ctx.restore();
        return;
      }

      // Full blink (eye.blink > 0.78) or closed lids: clean upward warm-white arc ◠
      if (blink > 0.78 || openFrac < 0.06) {
        const bw = w * 0.92;
        const bh = h * 0.14;
        const thick = Math.max(4.0, w * 0.115);
        const cyBase = cy + 2.5;
        const endY = cyBase + 0.5 * bh;
        const ctrlY = cyBase - 1.5 * bh;
        if (glow > 0.05) {
          Primitives.strokeQuadCurve(ctx, cx - bw * 0.5, endY, cx, ctrlY, cx + bw * 0.5, endY, thick + 4, rgba(accentRgb, 0.22 * glow));
        }
        Primitives.strokeQuadCurve(ctx, cx - bw * 0.5, endY, cx, ctrlY, cx + bw * 0.5, endY, thick, warmCol);
        return;
      }

      const x0 = cx - w * 0.5;
      const y0 = cy - h * 0.5;
      const rad = clamp(r, 2, Math.min(w, h) * 0.5);

      if (glow > 0.05) {
        Primitives.fillRoundRect(ctx, x0 - 3, y0 - 3, w + 6, h + 6, rad + 3, rgba(accentRgb, 0.18 * glow));
      }

      // Strict sclera + eyelid clipping so #181A22 pupil never bleeds outside sclera silhouette
      ctx.save();
      Primitives.roundRectPath(ctx, x0, y0, w, h, rad);
      ctx.clip();

      if (topLid > 0.005 || Math.abs(topTilt) > 0.005 || botLid > 0.005) {
        const topY = y0 + topLid * h;
        const tiltDy = Math.tan(topTilt) * w * 0.5;
        const topYLeft = topY - tiltDy * 1.15;
        const topYRight = topY + tiltDy * 1.15;
        const botY = Math.max(topY + 1, y0 + h - botLid * h);
        const edgeDrop = botLid > 0.005 ? botArch * 4 : 0;
        const archCtrlY = botY - botArch * h * 0.45;
        const leftX = x0 - 6;
        const rightX = x0 + w + 6;

        ctx.beginPath();
        ctx.moveTo(leftX, topYLeft);
        ctx.lineTo(rightX, topYRight);
        ctx.lineTo(rightX, botY + edgeDrop);
        if (botLid > 0.005 && botArch > 0.05) {
          ctx.quadraticCurveTo(cx, archCtrlY, leftX, botY + edgeDrop);
        } else {
          ctx.lineTo(leftX, botY);
        }
        ctx.closePath();
        ctx.clip();
      }

      // Warm cream-white sclera (#FFF8EC by default)
      ctx.fillStyle = warmCol;
      ctx.fillRect(x0 - 2, y0 - 2, w + 4, h + 4);

      // Deep charcoal circular pupil (#181A22), clamped inside sclera
      const pupilR = Math.max(3.5, h * 0.47 * 0.5 * clamp(pupilScale, 0.5, 1.35));
      const maxGx = Math.max(0, w * 0.5 - pupilR - 1.4);
      const maxGy = Math.max(0, h * 0.5 - pupilR - 1.4);
      const divWeight = s.mochiDizzyOffset ? s.mochiDizzyOffset.value : 0;
      const rawPx = gazeX * 15.5 + eye.side * -4.5 * eye.eyeScale * divWeight;
      const rawPy = gazeY * 13.0 + eye.side * 2.8 * eye.eyeScale * divWeight;
      const px = cx + clamp(rawPx, -maxGx, maxGx);
      const py = cy + clamp(rawPy, -maxGy, maxGy);
      Primitives.fillCircle(ctx, px, py, pupilR, '#181A22');

      // Single crisp upper-left warm-white catchlight glint
      const glintR = Math.max(1.8, pupilR * 0.34);
      const glintX = px - 0.36 * pupilR;
      const glintY = py - 0.36 * pupilR;
      Primitives.fillCircle(ctx, glintX, glintY, glintR, '#FFF8EC');

      ctx.restore();
    }

    _renderStarEye(ctx, eye, styleId, accentRgb, glow, weight) {
      const { cx, cy, w, h, blink, gazeX, gazeY } = eye;
      const scale = weight * (1 - blink * 0.82);
      if (scale < 0.05) return;

      const rOuter = Math.min(w, h) * 0.56 * scale;
      const rInner = rOuter * 0.42;
      const px = cx + gazeX * 3.5;
      const py = cy + gazeY * 3.0;
      const spin = Math.sin(this.time * 3.2) * 0.14;
      const pulse = 1 + Math.sin(this.time * 7.5) * 0.06;

      ctx.save();
      ctx.globalAlpha *= weight;

      const starColor = styleId === 'cyber'
        ? mixRgb(accentRgb, { r: 255, g: 245, b: 140 }, 0.35)
        : { r: 255, g: 214, b: 74 };

      if (glow > 0.05) {
        Primitives.fillStar4(ctx, px, py, rOuter * 1.2 * pulse, rInner * 1.2 * pulse, spin, rgba(starColor, 0.25 * glow));
      }
      Primitives.fillStar4(ctx, px, py, rOuter * pulse, rInner * pulse, spin, rgba(starColor, 1));
      Primitives.fillStar4(ctx, px, py, rOuter * 0.52 * pulse, rInner * 0.46 * pulse, spin, 'rgba(255, 255, 255, 0.92)');

      // Orbiting mini twinkle
      const orbX = px + eye.side * rOuter * 0.68;
      const orbY = py - rOuter * 0.58;
      const orbR = 4.2 * (0.65 + 0.35 * Math.sin(this.time * 9 + eye.side));
      Primitives.fillStar4(ctx, orbX, orbY, orbR, orbR * 0.35, this.time * 2, '#FFFFFF');
      ctx.restore();
    }

    _renderHeartEye(ctx, eye, styleId, accentRgb, glow, weight) {
      const { cx, cy, w, h, blink, gazeX, gazeY } = eye;
      const scale = weight * (1 - blink * 0.85);
      if (scale < 0.05) return;

      const beat = 1 + Math.pow(Math.max(0, Math.sin(this.time * 4.5)), 4) * 0.13;
      const size = Math.min(w, h) * 0.95 * scale * beat;
      const px = cx + gazeX * 3.5;
      const py = cy + gazeY * 3.0;
      const tilt = eye.side * -0.06;

      const heartRgb = styleId === 'cyber'
        ? mixRgb(accentRgb, { r: 255, g: 92, b: 158 }, 0.68)
        : { r: 255, g: 90, b: 146 };

      ctx.save();
      ctx.globalAlpha *= weight;
      if (glow > 0.05) {
        Primitives.fillHeart(ctx, px, py, size * 1.18, tilt, rgba(heartRgb, 0.26 * glow));
      }
      Primitives.fillHeart(ctx, px, py, size, tilt, rgba(heartRgb, 1));
      // Glossy white highlight on top-left lobe
      Primitives.fillEllipse(ctx, px - size * 0.18, py - size * 0.16, size * 0.11, size * 0.07, -0.5, 'rgba(255, 255, 255, 0.9)');
      Primitives.fillCircle(ctx, px + size * 0.14, py + size * 0.1, size * 0.045, 'rgba(255, 255, 255, 0.68)');
      ctx.restore();
    }

    _renderDizzyEye(ctx, eye, styleId, accentRgb, glow, weight) {
      const { cx, cy, w, h } = eye;
      const maxR = Math.min(w, h) * 0.48 * weight;
      if (maxR < 2) return;

      const spinSpeed = eye.side * 6.5;
      const startAngle = this.time * spinSpeed;
      const lineCol = styleId === 'cyber'
        ? rgba(mixRgb(accentRgb, { r: 230, g: 250, b: 255 }, 0.3), 0.96)
        : '#FFE7F4';

      ctx.save();
      ctx.globalAlpha *= weight;
      if (glow > 0.05) {
        Primitives.strokeSpiral(ctx, cx, cy, maxR, 2.75, startAngle, 5.2, rgba(accentRgb, 0.3 * glow));
      }
      Primitives.strokeSpiral(ctx, cx, cy, maxR, 2.75, startAngle, 2.8, lineCol);
      ctx.restore();
    }

    // -------------------------------------------------------------------------
    // Cheek Blushes
    // -------------------------------------------------------------------------

    _renderCheekBlushes(ctx, styleId, accentRgb, glow, halfSpacing, eyeOffsetX, eyeOffsetY, blushVal) {
      const cfgBlush = this.config.blushStyle || 'auto';
      if (cfgBlush === 'none') return;
      if (this.config.style === 'mochi' && cfgBlush === 'auto') return;

      const effectiveKind = cfgBlush !== 'auto'
        ? cfgBlush
        : (styleId === 'classic' ? 'slashes' : 'oval');

      const forced = cfgBlush !== 'auto';
      const val = forced ? Math.max(blushVal, 0.88) : blushVal;
      if (val <= 0.02) return;

      if (effectiveKind === 'slashes') {
        // Photo 1 authentic three angled blush strokes (///) under each eye
        const alpha = styleId === 'classic'
          ? clamp((this.config.emotion === 'neutral' && !forced ? 0.35 : val) * (0.75 + glow * 0.2), 0, 1)
          : clamp(val * 0.9, 0, 1);
        const cy = (styleId === 'classic' ? 19 : 29) + eyeOffsetY * 0.55;
        const strokeCol = rgba(accentRgb, alpha);
        ctx.save();
        ctx.strokeStyle = strokeCol;
        ctx.lineWidth = 2.6;
        ctx.lineCap = 'round';
        for (const side of [-1, 1]) {
          const cx = side * (halfSpacing + 11) + eyeOffsetX * 0.52;
          for (let k = -1; k <= 1; k++) {
            const ox = cx + k * 5.2;
            ctx.beginPath();
            ctx.moveTo(ox - 1.8, cy + 3.2);
            ctx.lineTo(ox + 2.0, cy - 3.2);
            ctx.stroke();
          }
        }
        ctx.restore();
        return;
      }

      const intensity = clamp(val * (0.65 + glow * 0.35), 0, 1.15);
      const baseAlpha = styleId === 'mochi' ? 0.55 * intensity : 0.32 * intensity;
      const cheekRgb = styleId === 'mochi' || styleId === 'classic'
        ? { r: 255, g: 108, b: 148 }
        : mixRgb({ r: 255, g: 105, b: 155 }, accentRgb, 0.25);

      const cy = (styleId === 'classic' ? 20 : 28) + eyeOffsetY * 0.55;
      for (const side of [-1, 1]) {
        const cx = side * (halfSpacing + 14) + eyeOffsetX * 0.5;
        Primitives.fillEllipse(ctx, cx, cy, 17, 9, side * -0.1, rgba(cheekRgb, baseAlpha * 0.45));
        Primitives.fillEllipse(ctx, cx, cy, 11, 5.5, side * -0.1, rgba(cheekRgb, baseAlpha));

        // Cute anime diagonal blush hash marks (/// ) when strong
        if (val > 0.55) {
          const lineAlpha = clamp((val - 0.55) / 0.45, 0, 1) * (styleId === 'mochi' ? 0.72 : 0.45);
          ctx.strokeStyle = rgba({ r: 255, g: 145, b: 180 }, lineAlpha);
          ctx.lineWidth = 1.6;
          ctx.lineCap = 'round';
          for (let k = -1; k <= 1; k++) {
            const ox = cx + k * 5;
            ctx.beginPath();
            ctx.moveTo(ox - 2, cy + 3);
            ctx.lineTo(ox + 2.5, cy - 3.5);
            ctx.stroke();
          }
        }
      }
    }

    // -------------------------------------------------------------------------
    // Mouth & Lip-Sync Waveform
    // -------------------------------------------------------------------------

    _renderMouth(ctx, styleId, accentRgb, glow, mx, my) {
      const s = this.springs;
      const open = clamp(s.mouthOpen.value, 0, 1);
      const curve = s.mouthCurve.value;
      const mScale = clamp(Number(this.config.mouthScale) || 1.0, 0.5, 1.8);
      const width = 26 * s.mouthWidth.value * mScale;
      const preset = this._getEffectivePreset(this.config.emotion, styleId);
      const mode = preset.mouthMode;
      const mouthOverride = this.config.mouthStyleOverride || 'auto';

      // Determine explicit mouth rendering if DIY override is set OR style is 'classic'
      let explicitMouth = null;
      if (mouthOverride !== 'auto') {
        explicitMouth = mouthOverride;
      } else if (styleId === 'classic') {
        explicitMouth = (CLASSIC_EMOTION_MAP[this.config.emotion] || CLASSIC_EMOTION_MAP.neutral).mouthType;
      }

      if (explicitMouth) {
        this._renderExplicitMouth(ctx, explicitMouth, styleId, accentRgb, glow, mx, my, open, curve, mScale);
        return;
      }

      // Active speaking lip-sync in Cyber style: 5-bar glowing equalizer waveform!
      if (styleId === 'cyber' && this.externalMouthOpen !== null && open > 0.04) {
        const bars = 5;
        const barW = 4.2 * mScale;
        const gap = 3.5 * mScale;
        const totalW = bars * barW + (bars - 1) * gap;
        const startX = mx - totalW * 0.5;
        const coreCol = rgba(mixRgb(accentRgb, { r: 235, g: 252, b: 255 }, 0.35), 0.96);

        for (let i = 0; i < bars; i++) {
          const centerDist = Math.abs(i - 2);
          const env = 1 - centerDist * 0.22;
          const wave = 0.62 + 0.38 * Math.sin(this.time * 22 + i * 1.45);
          const bh = Math.max(3.5, open * 26 * env * wave * mScale);
          const bx = startX + i * (barW + gap);
          const by = my - bh * 0.5;
          if (glow > 0.05) {
            Primitives.fillRoundRect(ctx, bx - 1.5, by - 1.5, barW + 3, bh + 3, 3, rgba(accentRgb, 0.25 * glow));
          }
          Primitives.fillRoundRect(ctx, bx, by, barW, bh, 2.2, coreCol);
        }
        return;
      }

      if (styleId === 'cyber') {
        const strokeCol = rgba(mixRgb(accentRgb, { r: 235, g: 252, b: 255 }, 0.32), 0.95);
        const glowCol = rgba(accentRgb, 0.32 * glow);

        if (mode === 'o' || (open > 0.45 && curve >= -0.2)) {
          const rx = (5.5 + open * 6.5) * mScale;
          const ry = (3.5 + open * 10.5) * mScale;
          if (glow > 0.05) {
            Primitives.fillEllipse(ctx, mx, my + 2, rx + 3, ry + 3, 0, rgba(accentRgb, 0.2 * glow));
          }
          Primitives.fillEllipse(ctx, mx, my + 2, rx, ry, 0, '#09162B');
          ctx.strokeStyle = strokeCol;
          ctx.lineWidth = 2.6;
          ctx.beginPath();
          ctx.ellipse(mx, my + 2, rx, ry, 0, 0, Math.PI * 2);
          ctx.stroke();
          return;
        }

        if (mode === 'wavy') {
          this._strokeWavyMouth(ctx, mx, my + 2, width, 2.8, glowCol, strokeCol);
          return;
        }

        if (mode === 'pout') {
          // Sharp annoyed zig/frown
          const hw = width * 0.5;
          ctx.lineCap = 'round';
          ctx.lineJoin = 'round';
          for (const pass of [
            { w: 5.5, c: glowCol },
            { w: 2.8, c: strokeCol },
          ]) {
            ctx.strokeStyle = pass.c;
            ctx.lineWidth = pass.w;
            ctx.beginPath();
            ctx.moveTo(mx - hw, my + 5);
            ctx.lineTo(mx - hw * 0.33, my - 1);
            ctx.lineTo(mx + hw * 0.33, my + 3);
            ctx.lineTo(mx + hw, my - 2);
            ctx.stroke();
          }
          return;
        }

        // Default smooth minimal curve or happy open smile
        const hw = width * 0.5;
        const bend = curve * 11 * mScale;
        if (open > 0.14) {
          // Open cyber D-smile
          ctx.save();
          ctx.beginPath();
          ctx.moveTo(mx - hw, my - 2);
          ctx.quadraticCurveTo(mx, my + 2 + bend * 0.4, mx + hw, my - 2);
          ctx.quadraticCurveTo(mx, my + 8 + open * 18 * mScale, mx - hw, my - 2);
          ctx.closePath();
          ctx.fillStyle = rgba(accentRgb, 0.22);
          ctx.fill();
          ctx.strokeStyle = strokeCol;
          ctx.lineWidth = 2.6;
          ctx.stroke();
          ctx.restore();
        } else {
          if (glow > 0.05) {
            Primitives.strokeQuadCurve(ctx, mx - hw, my, mx, my + bend, mx + hw, my, 5.4, glowCol);
          }
          Primitives.strokeQuadCurve(ctx, mx - hw, my, mx, my + bend, mx + hw, my, 2.6, strokeCol);
        }
        return;
      }

      // --- Style C: Warm Dot Clean #FFF8EC Mochi Mouth ---
      this._renderMochiMouth(ctx, accentRgb, glow, mx, my, open, curve, width, mode, mScale);
    }

    _renderMochiMouth(ctx, accentRgb, glow, mx, my, open, curve, width, mode, mScale) {
      const lineCol = rgba(accentRgb, 1);
      const isSpeaking = this._isSpeaking();

      // Elastic rounded capsule / D-smile opening on speech (no pink tongue clutter)
      if (isSpeaking) {
        if (curve > 0.42) {
          const mw = (20 + open * 7) * mScale;
          const mh = (5.5 + open * 11.5) * mScale;
          const topY = my - mh * 0.28;
          const botY = my + mh * 0.72;
          ctx.save();
          ctx.fillStyle = lineCol;
          ctx.beginPath();
          ctx.moveTo(mx - mw * 0.5, topY);
          ctx.quadraticCurveTo(mx, topY + 2.0 * mScale, mx + mw * 0.5, topY);
          ctx.quadraticCurveTo(mx + mw * 0.46, botY, mx, botY);
          ctx.quadraticCurveTo(mx - mw * 0.46, botY, mx - mw * 0.5, topY);
          ctx.closePath();
          ctx.fill();
          ctx.restore();
        } else {
          const capW = (19 - open * 3.5) * mScale;
          const capH = (4.5 + open * 12.5) * mScale;
          const capR = Math.min(capW, capH) * 0.48;
          Primitives.fillRoundRect(ctx, mx - capW * 0.5, my - capH * 0.42, capW, capH, capR, lineCol);
        }
        return;
      }

      if (mode === 'think_dash') {
        const mw = 16 * mScale;
        const mh = 4.2 * mScale;
        Primitives.fillRoundRect(ctx, mx - mw * 0.5 + 4 * mScale, my - mh * 0.5, mw, mh, mh * 0.5, lineCol);
        return;
      }

      if (mode === 'o' || mode === 'curious_o' || mode === 'small_o') {
        if (mode === 'small_o') {
          const rx = 4.6 * mScale;
          const ry = 5.0 * mScale;
          ctx.strokeStyle = lineCol;
          ctx.lineWidth = 3.1 * mScale;
          ctx.beginPath();
          ctx.ellipse(mx, my + 1, rx, ry, 0, 0, Math.PI * 2);
          ctx.stroke();
          return;
        }
        if (mode === 'curious_o') {
          const isDizzy = this.config.emotion === 'dizzy';
          const wobbleX = isDizzy ? Math.sin(this.time * 5.0) * 1.1 : 0;
          const rx = (isDizzy ? 5.8 : 6.5) * mScale;
          const ry = (isDizzy ? 6.2 : 7.0) * mScale;
          ctx.strokeStyle = lineCol;
          ctx.lineWidth = 3.6 * mScale;
          ctx.beginPath();
          ctx.ellipse(mx + wobbleX, my + 1, rx, ry, 0, 0, Math.PI * 2);
          ctx.stroke();
          return;
        }
        const effOpen = Math.max(open, 0.35);
        const rx = (4.8 + effOpen * 2.8) * mScale;
        const ry = (5.0 + effOpen * 3.4) * mScale;
        ctx.strokeStyle = lineCol;
        ctx.lineWidth = 3.6 * mScale;
        ctx.beginPath();
        ctx.ellipse(mx, my + 1, rx, ry, 0, 0, Math.PI * 2);
        ctx.stroke();
        return;
      }

      if (mode === 'pout') {
        const pw = 21 * mScale;
        const ph = 4.5 * mScale;
        Primitives.fillRoundRect(ctx, mx - pw * 0.5, my - ph * 0.5 + 1, pw, ph, ph * 0.5, lineCol);
        return;
      }

      if (mode === 'sad_frown') {
        const hw = 10.8 * mScale;
        const endY = my + 3.5 * mScale;
        const ctrlY = my - 4.5 * mScale;
        Primitives.strokeQuadCurve(ctx, mx - hw, endY, mx, ctrlY, mx + hw, endY, 4.0 * mScale, lineCol);
        return;
      }

      if (mode === 'happy_d' || (mode === 'smile' && open > 0.14)) {
        const mw = (24 + open * 10) * mScale;
        const mh = (8 + open * 15) * mScale;
        const topY = my - mh * 0.26;
        const botY = my + mh * 0.72;
        ctx.save();
        ctx.fillStyle = lineCol;
        ctx.beginPath();
        ctx.moveTo(mx - mw * 0.5, topY);
        ctx.quadraticCurveTo(mx, topY + 2.0 * mScale, mx + mw * 0.5, topY);
        ctx.quadraticCurveTo(mx + mw * 0.44, botY, mx, botY);
        ctx.quadraticCurveTo(mx - mw * 0.44, botY, mx - mw * 0.5, topY);
        ctx.closePath();
        ctx.fill();
        ctx.restore();
        return;
      }

      // Gentle shallow warm-white smile (neutral / love / shy / idle excited)
      const hw = Math.max(7.5, width * 0.52);
      const bend = (4.5 + clamp(curve, 0, 1) * 4.5) * mScale;
      const endY = my - 1.0 * mScale;
      Primitives.strokeQuadCurve(ctx, mx - hw, endY, mx, my + bend, mx + hw, endY, 4.1 * mScale, lineCol);
    }

    _renderExplicitMouth(ctx, mouthType, styleId, accentRgb, glow, mx, my, open, curve, mScale) {
      const isClassic = styleId === 'classic';
      const strokeCol = rgba(accentRgb, 0.98);
      const glowCol = rgba(accentRgb, (isClassic ? 0.14 : 0.3) * glow);
      const useGlow = !isClassic && glow > 0.05;
      const speakOpen = this.externalMouthOpen !== null ? open : Math.max(0, open - 0.18);

      if (mouthType === 'bar') {
        const barW = 46 * mScale;
        const barH = 5.2 * mScale;
        if (this.externalMouthOpen !== null && open > 0.05) {
          // Smooth speaking pill expansion matching Photo 1 minimal aesthetic
          const dynW = barW * (0.62 + 0.25 * (1 - open));
          const dynH = barH + open * 16 * mScale;
          if (useGlow) Primitives.fillRoundRect(ctx, mx - dynW * 0.5 - 2, my - dynH * 0.5 - 2, dynW + 4, dynH + 4, dynH * 0.5, glowCol);
          Primitives.strokeRoundRect(ctx, mx - dynW * 0.5, my - dynH * 0.5, dynW, dynH, dynH * 0.5, 3.2, strokeCol);
          return;
        }
        if (useGlow) Primitives.fillRoundRect(ctx, mx - barW * 0.5 - 2, my - barH * 0.5 - 2, barW + 4, barH + 4, barH, glowCol);
        Primitives.fillRoundRect(ctx, mx - barW * 0.5, my - barH * 0.5, barW, barH, barH * 0.5, strokeCol);
        return;
      }

      if (mouthType === 'smile') {
        const hw = 16 * mScale;
        const bend = 10 * mScale;
        if (speakOpen > 0.14) {
          ctx.save();
          ctx.beginPath();
          ctx.moveTo(mx - hw, my - 2);
          ctx.quadraticCurveTo(mx, my + 1, mx + hw, my - 2);
          ctx.quadraticCurveTo(mx, my + 8 + speakOpen * 18 * mScale, mx - hw, my - 2);
          ctx.closePath();
          ctx.fillStyle = isClassic ? '#2D1A2B' : rgba(accentRgb, 0.22);
          ctx.fill();
          ctx.strokeStyle = strokeCol;
          ctx.lineWidth = 3.2;
          ctx.stroke();
          ctx.restore();
        } else {
          if (useGlow) Primitives.strokeQuadCurve(ctx, mx - hw, my - 2, mx, my + bend, mx + hw, my - 2, 6, glowCol);
          Primitives.strokeQuadCurve(ctx, mx - hw, my - 2, mx, my + bend, mx + hw, my - 2, 3.4, strokeCol);
        }
        return;
      }

      if (mouthType === 'cat') {
        const hw = 14 * mScale;
        const dip = 6.5 * mScale;
        if (speakOpen > 0.16) {
          const rx = (8 + speakOpen * 5) * mScale;
          const ry = (4 + speakOpen * 10) * mScale;
          Primitives.fillEllipse(ctx, mx, my + 2, rx, ry, 0, '#4B182E');
          ctx.strokeStyle = strokeCol;
          ctx.lineWidth = 3.0;
          ctx.beginPath();
          ctx.ellipse(mx, my + 2, rx, ry, 0, 0, Math.PI * 2);
          ctx.stroke();
          return;
        }
        if (useGlow) {
          Primitives.strokeQuadCurve(ctx, mx - hw, my - 1, mx - hw * 0.5, my + dip, mx, my, 5.5, glowCol);
          Primitives.strokeQuadCurve(ctx, mx, my, mx + hw * 0.5, my + dip, mx + hw, my - 1, 5.5, glowCol);
        }
        Primitives.strokeQuadCurve(ctx, mx - hw, my - 1, mx - hw * 0.5, my + dip, mx, my, 3.0, strokeCol);
        Primitives.strokeQuadCurve(ctx, mx, my, mx + hw * 0.5, my + dip, mx + hw, my - 1, 3.0, strokeCol);
        return;
      }

      if (mouthType === 'open') {
        const rx = (12 + open * 4) * mScale;
        const ry = (7 + open * 10) * mScale;
        ctx.save();
        ctx.beginPath();
        ctx.moveTo(mx - rx, my - 3);
        ctx.quadraticCurveTo(mx, my - 1, mx + rx, my - 3);
        ctx.quadraticCurveTo(mx + rx * 0.85, my + ry * 1.4, mx, my + ry * 1.4);
        ctx.quadraticCurveTo(mx - rx * 0.85, my + ry * 1.4, mx - rx, my - 3);
        ctx.closePath();
        ctx.fillStyle = '#4B182E';
        ctx.fill();
        ctx.clip();
        Primitives.fillEllipse(ctx, mx, my + ry * 0.85 + 2, rx * 0.72, ry * 0.58, 0, '#FF79A8');
        ctx.restore();
        ctx.strokeStyle = strokeCol;
        ctx.lineWidth = 3.0;
        ctx.stroke();
        return;
      }

      if (mouthType === 'wave') {
        this._strokeWavyMouth(ctx, mx, my + 1, 30 * mScale, 2.8, glowCol, strokeCol);
        return;
      }

      // 'surprised' ('o')
      const rx = (6.5 + Math.max(open, 0.25) * 6.5) * mScale;
      const ry = (5.0 + Math.max(open, 0.25) * 9.5) * mScale;
      if (useGlow) Primitives.fillEllipse(ctx, mx, my + 1, rx + 3, ry + 3, 0, glowCol);
      Primitives.fillEllipse(ctx, mx, my + 1, rx, ry, 0, isClassic ? '#0B0E16' : '#09162B');
      ctx.strokeStyle = strokeCol;
      ctx.lineWidth = 3.0;
      ctx.beginPath();
      ctx.ellipse(mx, my + 1, rx, ry, 0, 0, Math.PI * 2);
      ctx.stroke();
    }

    _strokeWavyMouth(ctx, mx, my, width, amp, glowCol, strokeCol) {
      const steps = 16;
      const hw = width * 0.5;
      for (const pass of [
        { lw: 5.0, col: glowCol },
        { lw: 2.5, col: strokeCol },
      ]) {
        ctx.strokeStyle = pass.col;
        ctx.lineWidth = pass.lw;
        ctx.lineCap = 'round';
        ctx.beginPath();
        for (let i = 0; i <= steps; i++) {
          const t = i / steps;
          const x = lerp(mx - hw, mx + hw, t);
          const y = my + Math.sin(t * Math.PI * 3 + this.time * 4) * amp;
          if (i === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        }
        ctx.stroke();
      }
    }

    // -------------------------------------------------------------------------
    // Emotion Overlay Particles & Indicators
    // -------------------------------------------------------------------------

    _renderOverlays(ctx, styleId, accentRgb, glow, leftEye, rightEye) {
      const s = this.springs;
      const isMochi = styleId === 'mochi';
      const badgeOverride = this.config.badgeOverride || 'auto';
      const isSpeaking = this._isSpeaking();

      // 1. Sad Tears (pooling glints + falling droplet) - suppressed in mochi
      const tear = s.tear.value;
      if (tear > 0.05 && !isMochi) {
        ctx.save();
        ctx.globalAlpha *= tear;
        const tearCol = styleId === 'cyber'
          ? rgba(mixRgb(accentRgb, { r: 165, g: 235, b: 255 }, 0.65), 0.92)
          : '#7BDFFF';
        for (const eye of [leftEye, rightEye]) {
          const rimY = eye.cy + eye.h * 0.36;
          Primitives.fillEllipse(ctx, eye.cx, rimY, eye.w * 0.3, 3.2, 0, tearCol);
          // Animated falling drop
          const phase = (this.time * 0.9 + (eye.side > 0 ? 0.45 : 0)) % 1;
          const dropX = eye.cx + eye.side * eye.w * 0.25;
          const dropY = rimY + 4 + phase * 24;
          const dropA = phase < 0.7 ? 1 : 1 - (phase - 0.7) / 0.3;
          ctx.save();
          ctx.globalAlpha *= dropA;
          Primitives.fillCircle(ctx, dropX, dropY, 3.6, tearCol);
          Primitives.fillTriangle(ctx, dropX - 3.3, dropY - 0.5, dropX + 3.3, dropY - 0.5, dropX, dropY - 7, tearCol);
          Primitives.fillCircle(ctx, dropX - 1, dropY - 1, 1.1, '#FFFFFF');
          ctx.restore();
        }
        ctx.restore();
      }

      // 2. Angry Puff (skip in classic & mochi)
      const anger = s.anger.value;
      if (anger > 0.05 && styleId !== 'classic' && !isMochi) {
        ctx.save();
        ctx.globalAlpha *= anger;
        const pulse = 1 + Math.sin(this.time * 12) * 0.14;
        const ax = rightEye.cx + rightEye.w * 0.52 + 8;
        const ay = rightEye.cy - rightEye.h * 0.54 - 4;
        ctx.translate(ax, ay);
        ctx.scale(pulse, pulse);
        ctx.strokeStyle = rgba(mixRgb(accentRgb, { r: 255, g: 90, b: 90 }, 0.7), 0.95);
        ctx.lineWidth = 2.6;
        ctx.lineCap = 'round';
        for (let k = 0; k < 4; k++) {
          ctx.save();
          ctx.rotate((k * Math.PI) / 2 + 0.35);
          ctx.beginPath();
          ctx.moveTo(3, 8);
          ctx.quadraticCurveTo(3.5, 3.5, 8, 3);
          ctx.stroke();
          ctx.restore();
        }
        ctx.restore();
      }

      // 3. Thinking Breathing Loading Dots (in mochi: #FFE8C8, auto-only, vanish immediately on speech)
      const thinking = s.thinking.value;
      if (thinking > 0.05 && (!isMochi || (badgeOverride === 'auto' && !isSpeaking))) {
        ctx.save();
        ctx.globalAlpha *= thinking;
        const dotBaseX = isMochi ? rightEye.cx + rightEye.w * 0.45 : 88;
        const dotBaseY = isMochi ? rightEye.cy - rightEye.h * 0.64 : -66;
        const dotRgb = isMochi
          ? { r: 255, g: 232, b: 200 }
          : (styleId === 'cyber' ? accentRgb : { r: 255, g: 215, b: 240 });
        const stepX = isMochi ? 11.5 : 13;
        for (let i = 0; i < 3; i++) {
          const wave = 0.5 + 0.5 * Math.sin(this.time * 4.5 - i * 0.95);
          const r = (isMochi ? 2.6 : 2.8) + wave * (isMochi ? 1.5 : 2.1);
          const yOff = -wave * (isMochi ? 2.8 : 3.5);
          if (glow > 0.05 && styleId !== 'classic') {
            Primitives.fillCircle(ctx, dotBaseX + i * stepX, dotBaseY + yOff, r + 2.5, rgba(dotRgb, 0.22 * glow));
          }
          Primitives.fillCircle(ctx, dotBaseX + i * stepX, dotBaseY + yOff, r, rgba(dotRgb, (isMochi ? 0.52 : 0.45) + wave * 0.48));
        }
        ctx.restore();
      }

      // 4. Sleepy Floating Zzz (in mochi: #FFE8C8, auto-only)
      const sleepy = s.sleepy.value;
      if (sleepy > 0.05 && styleId !== 'classic' && (!isMochi || badgeOverride === 'auto')) {
        ctx.save();
        ctx.globalAlpha *= sleepy;
        const zCol = isMochi
          ? { r: 255, g: 232, b: 200 }
          : (styleId === 'cyber'
            ? mixRgb(accentRgb, { r: 220, g: 245, b: 255 }, 0.4)
            : { r: 196, g: 218, b: 255 });
        const zBaseX = isMochi ? rightEye.cx + rightEye.w * 0.54 : 92;
        const zBaseY = isMochi ? rightEye.cy - rightEye.h * 0.36 : -40;
        for (let i = 0; i < 3; i++) {
          const phase = (this.time * 0.48 + i * 0.33) % 1;
          const zx = zBaseX + i * 10 + Math.sin(phase * Math.PI * 2) * 3.5;
          const zy = zBaseY - phase * 38;
          const size = 8.5 + phase * 5.5;
          const alpha = phase < 0.2 ? phase / 0.2 : phase > 0.72 ? (1 - phase) / 0.28 : 1;
          ctx.strokeStyle = rgba(zCol, alpha * 0.92);
          ctx.lineWidth = 2.0 + phase * 0.6;
          ctx.lineCap = 'round';
          ctx.lineJoin = 'round';
          ctx.beginPath();
          ctx.moveTo(zx - size * 0.4, zy - size * 0.4);
          ctx.lineTo(zx + size * 0.4, zy - size * 0.4);
          ctx.lineTo(zx - size * 0.4, zy + size * 0.4);
          ctx.lineTo(zx + size * 0.4, zy + size * 0.4);
          ctx.stroke();
        }
        ctx.restore();
      }

      // 5. Love Floating Mini-Hearts (cyber only; suppressed in classic & mochi)
      const heartW = s.heartWeight.value;
      if (heartW > 0.25 && styleId !== 'classic' && !isMochi) {
        ctx.save();
        ctx.globalAlpha *= heartW;
        for (let i = 0; i < 2; i++) {
          const phase = (this.time * 0.65 + i * 0.5) % 1;
          const hx = (i === 0 ? -108 : 108) + Math.sin(phase * 5) * 4;
          const hy = -44 - phase * 26;
          const alpha = phase < 0.25 ? phase / 0.25 : 1 - (phase - 0.25) / 0.75;
          Primitives.fillHeart(ctx, hx, hy, 10 + phase * 3, (i === 0 ? -0.2 : 0.2), `rgba(255, 118, 172, ${alpha * 0.85})`);
        }
        ctx.restore();
      }

      // 6. Style C Mochi Transient Micro-Punctuation (! and ?)
      if (isMochi && badgeOverride === 'auto') {
        const t = this._emotionElapsed;
        const markRgb = { r: 255, g: 232, b: 200 }; // #FFE8C8

        if (this.config.emotion === 'surprised' && t < 0.70) {
          const alpha = t <= 0.45 ? 1.0 : clamp(1.0 - (t - 0.45) / 0.25, 0.0, 1.0);
          const pop = t < 0.08 ? 0.78 + 0.22 * (t / 0.08) : 1.0;
          const bx = rightEye.cx + rightEye.w * 0.58 + 5;
          const by = rightEye.cy - rightEye.h * 0.50;
          const col = rgba(markRgb, alpha * 0.96);

          ctx.save();
          ctx.translate(bx, by);
          ctx.scale(pop, pop);
          ctx.strokeStyle = col;
          ctx.lineWidth = 4.2;
          ctx.lineCap = 'round';
          ctx.beginPath();
          ctx.moveTo(0, -11);
          ctx.lineTo(0, 2.5);
          ctx.stroke();
          Primitives.fillCircle(ctx, 0, 10, 2.3, col);
          ctx.restore();
        } else if (this.config.emotion === 'curious' && t < 1.30) {
          const alpha = t <= 0.95 ? 1.0 : clamp(1.0 - (t - 0.95) / 0.35, 0.0, 1.0);
          const pop = t < 0.08 ? 0.78 + 0.22 * (t / 0.08) : 1.0;
          const bx = rightEye.cx + rightEye.w * 0.58 + 6;
          const by = rightEye.cy - rightEye.h * 0.48 + Math.sin(t * 4.0) * 1.0;
          const col = rgba(markRgb, alpha * 0.96);

          ctx.save();
          ctx.translate(bx, by);
          ctx.scale(pop, pop);
          ctx.strokeStyle = col;
          ctx.lineWidth = 3.8;
          ctx.lineCap = 'round';
          ctx.lineJoin = 'round';
          ctx.beginPath();
          ctx.arc(0, -4.5, 6.0, Math.PI * 1.06, Math.PI * 0.22, false);
          ctx.quadraticCurveTo(0.8, 3.2, 0, 6.2);
          ctx.stroke();
          Primitives.fillCircle(ctx, 0, 12.2, 2.2, col);
          ctx.restore();
        }
      }
    }

    _renderCornerBadge(ctx, styleId, accentRgb, glow) {
      const override = this.config.badgeOverride || 'auto';
      let badge = override;
      if (badge === 'auto') {
        if (styleId !== 'classic') return;
        badge = (CLASSIC_EMOTION_MAP[this.config.emotion] || CLASSIC_EMOTION_MAP.neutral).badge;
      }
      if (!badge || badge === 'none') return;

      const bx = 266;
      const by = 44 + Math.sin(this.time * 2.8) * 2.2;
      ctx.save();

      if (badge === 'heart') {
        const pulse = 1 + Math.pow(Math.max(0, Math.sin(this.time * 3.8)), 4) * 0.1;
        if (glow > 0.05 && styleId !== 'classic') {
          Primitives.fillHeart(ctx, bx, by, 26 * pulse, 0.04, 'rgba(255, 126, 182, 0.28)');
        }
        Primitives.fillHeart(ctx, bx, by, 23 * pulse, 0.04, '#FF7EB6');
      } else if (badge === 'sparkle') {
        const pulse = 1 + Math.sin(this.time * 5.2) * 0.12;
        Primitives.fillStar4(ctx, bx, by, 13 * pulse, 4.8 * pulse, Math.sin(this.time * 2) * 0.15, '#FFD95A');
        Primitives.fillStar4(ctx, bx - 14, by + 10, 5.5, 2.0, 0.3, '#FFF6B8');
      } else if (badge === 'zzz') {
        for (let i = 0; i < 3; i++) {
          const phase = (this.time * 0.45 + i * 0.33) % 1;
          const zx = bx - 8 + i * 9 + Math.sin(phase * 6) * 2;
          const zy = by + 10 - phase * 24;
          const sz = 7 + phase * 4.5;
          const alpha = phase < 0.2 ? phase / 0.2 : phase > 0.72 ? (1 - phase) / 0.28 : 1;
          ctx.strokeStyle = `rgba(176, 208, 255, ${alpha.toFixed(3)})`;
          ctx.lineWidth = 2.0;
          ctx.lineCap = 'round';
          ctx.lineJoin = 'round';
          ctx.beginPath();
          ctx.moveTo(zx - sz * 0.4, zy - sz * 0.4);
          ctx.lineTo(zx + sz * 0.4, zy - sz * 0.4);
          ctx.lineTo(zx - sz * 0.4, zy + sz * 0.4);
          ctx.lineTo(zx + sz * 0.4, zy + sz * 0.4);
          ctx.stroke();
        }
      } else if (badge === 'question') {
        ctx.strokeStyle = '#7CE6FF';
        ctx.lineWidth = 3.0;
        ctx.lineCap = 'round';
        ctx.beginPath();
        ctx.arc(bx, by - 4, 6.5, Math.PI * 1.05, Math.PI * 0.22, false);
        ctx.quadraticCurveTo(bx + 1, by + 4, bx, by + 7);
        ctx.stroke();
        Primitives.fillCircle(ctx, bx, by + 13, 2.0, '#7CE6FF');
      } else if (badge === 'anger') {
        const pulse = 1 + Math.sin(this.time * 12) * 0.12;
        ctx.translate(bx, by);
        ctx.scale(pulse, pulse);
        ctx.strokeStyle = '#FF5E7E';
        ctx.lineWidth = 2.8;
        ctx.lineCap = 'round';
        for (let k = 0; k < 4; k++) {
          ctx.save();
          ctx.rotate((k * Math.PI) / 2 + 0.35);
          ctx.beginPath();
          ctx.moveTo(3, 8.5);
          ctx.quadraticCurveTo(3.5, 3.5, 8.5, 3);
          ctx.stroke();
          ctx.restore();
        }
      } else if (badge === 'sweat') {
        const dropY = by + Math.sin(this.time * 3.5) * 3.5;
        ctx.fillStyle = '#72D8FF';
        ctx.beginPath();
        ctx.moveTo(bx, dropY - 12);
        ctx.bezierCurveTo(bx + 9, dropY - 1, bx + 9, dropY + 10, bx, dropY + 10);
        ctx.bezierCurveTo(bx - 9, dropY + 10, bx - 9, dropY - 1, bx, dropY - 12);
        ctx.closePath();
        ctx.fill();
        Primitives.fillCircle(ctx, bx - 2.2, dropY + 2.5, 1.8, '#FFFFFF');
      } else if (badge === 'music') {
        const tilt = Math.sin(this.time * 5) * 0.1;
        ctx.translate(bx, by);
        ctx.rotate(tilt);
        const noteCol = styleId === 'classic' ? '#FFD56B' : rgba(accentRgb, 1);
        Primitives.fillEllipse(ctx, -6, 8, 4.6, 3.4, -0.35, noteCol);
        Primitives.fillEllipse(ctx, 6, 6, 4.6, 3.4, -0.35, noteCol);
        ctx.strokeStyle = noteCol;
        ctx.lineWidth = 2.4;
        ctx.lineCap = 'round';
        ctx.beginPath();
        ctx.moveTo(-2.2, 7.5);
        ctx.lineTo(-2.2, -9);
        ctx.lineTo(9.8, -11);
        ctx.lineTo(9.8, 5.5);
        ctx.stroke();
      }

      ctx.restore();
    }
  }

  // ---------------------------------------------------------------------------
  // Studio Controller (`window.StackChanStudio`)
  // ---------------------------------------------------------------------------

  function createStackChanStudio(canvas, initialConfig = {}) {
    const engine = new StackChanExpressionEngine(initialConfig);
    const listeners = new Set();
    let rafId = null;
    let lastTime = null;
    let targetCanvas = canvas || null;

    function notify(eventType = 'update') {
      const payload = {
        type: eventType,
        config: engine.getConfig(),
        state: engine.getState(),
      };
      listeners.forEach((fn) => {
        try {
          fn(payload);
        } catch (_) {
          // isolate subscriber errors
        }
      });
    }

    function stepAndDraw(timestamp) {
      if (lastTime === null) lastTime = timestamp;
      const dt = (timestamp - lastTime) / 1000;
      lastTime = timestamp;

      engine.update(dt);
      if (targetCanvas) {
        const ctx = targetCanvas.getContext('2d');
        if (ctx) {
          engine.render(ctx);
        }
      }
      rafId = requestAnimationFrame(stepAndDraw);
    }

    const studio = {
      engine,
      EMOTIONS,
      STYLES,

      attachCanvas(el) {
        targetCanvas = el;
        if (targetCanvas) {
          targetCanvas.width = CANVAS_WIDTH;
          targetCanvas.height = CANVAS_HEIGHT;
        }
        return studio;
      },

      getCanvas() {
        return targetCanvas;
      },

      start() {
        if (rafId !== null || typeof requestAnimationFrame === 'undefined') return studio;
        lastTime = null;
        rafId = requestAnimationFrame(stepAndDraw);
        return studio;
      },

      stop() {
        if (rafId !== null && typeof cancelAnimationFrame !== 'undefined') {
          cancelAnimationFrame(rafId);
          rafId = null;
        }
        return studio;
      },

      setEmotion(emotionId) {
        const res = engine.setEmotion(emotionId);
        notify('emotion');
        return res;
      },

      setStyle(styleId) {
        const res = engine.setStyle(styleId);
        notify('style');
        return res;
      },

      setGaze(x, y) {
        engine.setGaze(x, y);
        return studio;
      },

      setHeadAngles(yaw, pitch, roll = 0, options = {}) {
        engine.setHeadAngles(yaw, pitch, roll, options);
        return studio;
      },

      setAutoHeadFollow(enabled) {
        engine.setAutoHeadFollow(enabled);
        notify('config');
        return studio;
      },

      setMouthOpen(level) {
        engine.setMouthOpen(level);
        return studio;
      },

      setConfig(partial) {
        const cfg = engine.setConfig(partial);
        notify('config');
        return cfg;
      },

      getConfig() {
        return engine.getConfig();
      },

      getState() {
        return engine.getState();
      },

      exportConfig() {
        return engine.exportFirmwareJSON();
      },

      exportThemePreset(extra = {}) {
        const cfg = engine.getConfig();
        return {
          schema: 'stackchan-diy-preset-v1',
          style: cfg.style,
          emotion: cfg.emotion,
          activeConfig: cfg,
          ...extra,
        };
      },

      triggerBlink() {
        engine.triggerBlink(false);
        return studio;
      },

      reset() {
        engine.setGaze(0, 0);
        engine.setHeadAngles(null);
        engine.setMouthOpen(null);
        engine.setEmotion('neutral');
        notify('reset');
        return studio;
      },

      onChange(fn) {
        if (typeof fn === 'function') listeners.add(fn);
        return () => listeners.delete(fn);
      },
    };

    if (typeof window !== 'undefined') {
      window.StackChanStudio = studio;
    }

    if (targetCanvas) {
      studio.attachCanvas(targetCanvas).start();
    }

    return studio;
  }

  return {
    CANVAS_WIDTH,
    CANVAS_HEIGHT,
    STYLES,
    EMOTIONS,
    DEFAULT_CONFIG,
    EMOTION_PRESETS,
    Spring,
    Primitives,
    StackChanExpressionEngine,
    createStackChanStudio,
  };
});
