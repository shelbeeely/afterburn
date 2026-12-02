/* Static-world frame for node materials. The floating origin (flight.js renderFrame) moves the static world root
   away from the identity once the focus body is more than 5 km from the pad; procedural terrain, pad and satellite
   mappings must keep sampling in the fixed pad frame or they would swim. app.js writes the inverse of the static
   root's world matrix here each frame (identity near the pad). */
import * as THREE from './vendor/three.webgpu.js';
import {uniform,positionWorld,vec4} from './vendor/three.tsl.js';
export const padFromWorld=uniform(new THREE.Matrix4());
export const positionPad=padFromWorld.mul(vec4(positionWorld,1)).xyz;
