import {fireballState} from './fireball.js';
// Cinematic placement around the fluid bake; this is not coupled fuel CFD.
// Rupture heights are world metres, including the launch-platform offset.
export function rupturePresentation(flight){
 const f=flight.failure;if(!f)return null;
 const age=f.structure&&f.ruptureTime===undefined?0:Math.max(0,f.age-(f.ruptureTime??f.delay));
 const releaseHeight=Math.max(6,(f.origin?.[1]??0)+5);
 const impactDelay=Math.sqrt(2*(releaseHeight-6)/9.80665);
 const groundAge=Math.max(0,age-impactDelay);
 const transition=Math.max(0,Math.min(1,(age-impactDelay+.5)/1.4));
 const smooth=transition*transition*(3-2*transition);
 return {age,releaseHeight,impactDelay,groundAge,groundActive:age>=impactDelay,
  spillBottom:Math.max(6,releaseHeight-4.903325*age*age),
  targetY:36-12*smooth,fov:18+6*smooth,
  // Frame the propellant-scaled fireball as it grows: its current diameter fills ~65% of the view.
  distance:Math.max(420,(f.fireball?fireballState(f.fireball,age).diameter:0)/(.65*2*Math.tan((18+6*smooth)*Math.PI/360)))};
}
