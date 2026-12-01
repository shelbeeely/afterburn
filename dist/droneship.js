// Procedural autonomous landing barge for booster recovery: hull, deck, wing extensions, stern blast wall,
// corner thruster housings and a generic landing target (concentric rings and an aiming cross). Original,
// generic design: no names, logos or third-party markings. Dimensions are illustrative.
//
// Frame: the returned group is the placement node (the caller sets its world position and heading). Its child
// `motion` node carries the swell response, so poseDroneship never fights the caller's placement.
// Local axes: +x toward the bow, +y up, +z to starboard; y = 0 is the still waterline.
import * as THREE from './vendor/three.webgpu.js';
import {swellHeight} from './ocean-params.js';

export const DRONESHIP=Object.freeze({
 length:90,beam:50,wing:7, /* deck wings extend the beam on both sides */
 depth:6.5,draft:3.4, /* hull depth keel to deck, still-water draft */
 targetRadius:13, /* outer ring of the landing target */
 ballast:.55 /* fraction of the free-surface slope the ballasted hull follows (illustrative) */
});

function box(w,h,d,material,x,y,z,name){const m=new THREE.Mesh(new THREE.BoxGeometry(w,h,d),material);m.position.set(x,y,z);if(name)m.name=name;m.castShadow=m.receiveShadow=true;return m;}

export function createDroneship({spec=DRONESHIP}={}){
 const {length:L,beam:B,wing:W,depth:D,draft}=spec,deckY=D-draft;
 const hullMat=new THREE.MeshStandardMaterial({color:0x2b2f33,roughness:.7,metalness:.3});hullMat.name='droneship-hull';
 const deckMat=new THREE.MeshStandardMaterial({color:0x3a3c3e,roughness:.85,metalness:.15});deckMat.name='droneship-deck';
 const markMat=new THREE.MeshStandardMaterial({color:0xd9d6cc,roughness:.6,metalness:0,polygonOffset:true,polygonOffsetFactor:-2,polygonOffsetUnits:-2});markMat.name='droneship-marking';
 const kitMat=new THREE.MeshStandardMaterial({color:0x6d6f70,roughness:.6,metalness:.5});kitMat.name='droneship-equipment';
 const group=new THREE.Group();group.name='droneship';
 const motion=new THREE.Group();motion.name='droneship-motion';group.add(motion);
 // Hull: a box below the deck with a raked bow so it reads as a barge from range.
 const hull=new THREE.Group();hull.name='droneship-hull';motion.add(hull);
 hull.add(box(L*.92,D-.4,B,hullMat,-L*.04,-draft+(D-.4)/2,0,'hull-body'));
 const H=D-.4,bowShape=new THREE.Shape([new THREE.Vector2(0,-B/2),new THREE.Vector2(L*.08,0),new THREE.Vector2(0,B/2)]); /* plan-view rake */
 const bowGeo=new THREE.ExtrudeGeometry(bowShape,{depth:H,bevelEnabled:false});bowGeo.rotateX(Math.PI/2); /* extrudes downward from y = 0 */
 const bow=new THREE.Mesh(bowGeo,hullMat);bow.position.set(L*.42,-draft+H,0);bow.name='hull-bow';bow.castShadow=bow.receiveShadow=true;hull.add(bow);
 // Deck plate with wings, top at deckY.
 const deck=box(L,.4,B+2*W,deckMat,0,deckY-.2,0,'deck');motion.add(deck);
 // Edge coaming around the deck.
 for(const s of [-1,1])motion.add(box(L,.9,.4,kitMat,0,deckY+.45,s*(B/2+W-.2),'coaming'));
 // Stern blast wall and equipment houses, corner thruster housings.
 motion.add(box(2,7,B*.7,kitMat,-L/2+3,deckY+3.5,0,'blast-wall'));
 for(const s of [-1,1])motion.add(box(6,4,8,kitMat,-L/2+8,deckY+2,s*B*.3,'equipment-house'));
 for(const [x,z]of [[1,1],[1,-1],[-1,1],[-1,-1]])motion.add(box(5,2.4,5,kitMat,x*(L/2-4),deckY+1.2,z*(B/2+W-4),'thruster-housing'));
 // Landing target: two concentric rings and an aiming cross, centred slightly forward of midships.
 const target=new THREE.Group();target.name='landing-target';target.position.set(4,deckY+.02,0);motion.add(target);
 const R=spec.targetRadius;
 for(const [outer,width]of [[R,1.2],[R*.45,.8]]){const ring=new THREE.Mesh(new THREE.RingGeometry(outer-width,outer,96),markMat);ring.rotation.x=-Math.PI/2;ring.name='target-ring';target.add(ring);}
 for(const a of [0,Math.PI/2]){const bar=new THREE.Mesh(new THREE.PlaneGeometry(R*1.7,.9),markMat);bar.rotation.set(-Math.PI/2,0,a);bar.name='target-cross';target.add(bar);}
 const dot=new THREE.Mesh(new THREE.CircleGeometry(1.1,32),markMat);dot.rotation.x=-Math.PI/2;dot.position.y=.01;dot.name='target-centre';target.add(dot);
 group.userData={motion,target,deckHeight:deckY,spec};
 return group;
}

// Applies deck motion {heave (m), pitch (rad, bow up), roll (rad, starboard down)} to the motion node.
// Pitch is about local +z, roll about local +x. Missing fields count as zero.
export function poseDroneship(group,motion={}){
 const node=group.userData.motion;
 node.position.set(0,motion.heave??0,0);
 node.rotation.set(motion.roll??0,0,motion.pitch??0,'ZXY'); /* +x rotation lowers +z (starboard) */
 node.updateMatrix();return group;
}

// Render-side deck motion from the shared swell table: heave from the mean of four hull points, pitch and roll
// from bow/stern and port/starboard height differences, reduced by the ballast factor. ENU position (east, north)
// and heading (radians from east toward north) place the hull on the swell. The sim-side contract is
// deckMotion(t) in dist/sim/swell.js; this mirrors it for presentation only and never feeds physics.
export function droneshipMotion(t,{east=0,north=0,heading=0,spec=DRONESHIP}={}){
 const c=Math.cos(heading),s=Math.sin(heading),hl=spec.length*.4,hb=spec.beam*.4;
 const at=(fx,fz)=>swellHeight(t,east+c*fx+s*fz,north+s*fx-c*fz); /* fz to starboard = right of heading */
 const bow=at(hl,0),stern=at(-hl,0),port=at(0,-hb),starboard=at(0,hb);
 return {heave:(bow+stern+port+starboard)/4*spec.ballast*1.4,pitch:Math.atan2(bow-stern,2*hl)*spec.ballast,roll:Math.atan2(port-starboard,2*hb)*spec.ballast};
}
