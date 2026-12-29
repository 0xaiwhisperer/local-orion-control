// Webcam head tracking with MediaPipe Face Landmarker (runs locally in the browser; video never leaves the laptop).
// Gives head yaw/pitch/roll (radians), face position in the frame and a size cue for distance.
import * as THREE from 'three';

const VER = '0.10.14';
const LIB = `https://cdn.jsdelivr.net/npm/@mediapipe/tasks-vision@${VER}`;
const MODEL = 'https://storage.googleapis.com/mediapipe-models/face_landmarker/face_landmarker/float16/1/face_landmarker.task';

export class HeadTracker {
  constructor(video) {
    this.video = video;
    this.lm = null;
    this.stream = null;
    this.lastVideoTime = -1;
    this.result = null;
    this._m = new THREE.Matrix4();
    this._e = new THREE.Euler();
  }

  async start(onStatus = () => {}) {
    if (!window.isSecureContext || !navigator.mediaDevices?.getUserMedia)
      throw new Error('insecure');
    onStatus('asking for the camera…');
    this.stream = await navigator.mediaDevices.getUserMedia({ video: { width: 640, height: 480, facingMode: 'user' }, audio: false });
    this.video.srcObject = this.stream;
    await this.video.play();
    if (!this.lm) {
      onStatus('loading the face tracker (first time ~5 MB)…');
      const { FaceLandmarker, FilesetResolver } = await import(`${LIB}/vision_bundle.mjs`);
      const files = await FilesetResolver.forVisionTasks(`${LIB}/wasm`);
      const opts = (delegate) => ({
        baseOptions: { modelAssetPath: MODEL, delegate },
        runningMode: 'VIDEO', numFaces: 1, outputFacialTransformationMatrixes: true, outputFaceBlendshapes: true,
      });
      try { this.lm = await FaceLandmarker.createFromOptions(files, opts('GPU')); }
      catch { this.lm = await FaceLandmarker.createFromOptions(files, opts('CPU')); }
    }
    onStatus('tracking');
  }

  stop() {
    this.stream?.getTracks().forEach((t) => t.stop());
    this.stream = null;
    this.video.srcObject = null;
    this.result = null;
  }

  get running() { return !!this.stream; }

  /** Call every frame; returns the latest head pose or null if no face. */
  update(nowMs) {
    if (!this.lm || !this.stream || this.video.readyState < 2) return this.result;
    if (this.video.currentTime === this.lastVideoTime) return this.result;
    this.lastVideoTime = this.video.currentTime;
    const r = this.lm.detectForVideo(this.video, nowMs);
    const mat = r.facialTransformationMatrixes?.[0];
    const pts = r.faceLandmarks?.[0];
    if (!mat || !pts) { this.result = null; return null; }
    this._m.fromArray(mat.data);
    this._e.setFromRotationMatrix(this._m, 'YXZ');
    // nose tip (1) for position, outer eye corners (33, 263) for apparent size
    const nose = pts[1], l = pts[33], rr = pts[263];
    // expression scores 0..1 (smile, brows, jaw, blinks...) from MediaPipe blendshapes
    const blend = {};
    for (const c of r.faceBlendshapes?.[0]?.categories || []) blend[c.categoryName] = c.score;
    this.result = {
      blend,
      yaw: this._e.y, pitch: this._e.x, roll: this._e.z,
      x: nose.x, y: nose.y,
      size: Math.hypot(l.x - rr.x, l.y - rr.y),
      pts,
    };
    return this.result;
  }
}
