// Shim for the takram builds' bare `three` import: the WebGPU build of Three.js plus a stub for the WebGL-only
// WebGLRenderer, which their shared modules import for WebGL code paths this app never runs.
export * from '../three.webgpu.js';
export class WebGLRenderer{constructor(){throw new Error('WebGLRenderer is not available: this app renders with WebGPU only');}}
// The sky environment node renders into a cube target; the WebGPU build's equivalent is CubeRenderTarget.
export {CubeRenderTarget as WebGLCubeRenderTarget} from '../three.webgpu.js';
