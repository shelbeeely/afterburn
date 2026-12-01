// Shim: the takram WebGPU builds import helpers from three/src/nodes/core/NodeUtils.js, which is not part of
// the built Three.js modules vendored here; the same functions are exported through NodeUtils.
import {NodeUtils} from '../three.webgpu.js';
export const {hash,hashString,hashArray}=NodeUtils;
