/* The simulation world: every body advances every step, regardless of which one a camera follows.
   Controllers (guidance, sequencers) run before integration; observers (event detection, recorder) after. */
import {stepBody} from './rigid-body.js';
import {eciToEcef,eciToEcefVelocity,ecefToGeodetic} from './geo.js';
export class World{
constructor({theta0=0}={}){this.time=0;this.theta0=theta0;this.bodies=[];this.controllers=[];this.observers=[];this.events=[];}
add(body){if(this.bodies.some(b=>b.id===body.id))throw new Error('duplicate body '+body.id);this.bodies.push(body);this.event('body-added',{body:body.id});return body;}
remove(id){const i=this.bodies.findIndex(b=>b.id===id);if(i>=0){this.bodies.splice(i,1);this.event('body-removed',{body:id});}}
get(id){return this.bodies.find(b=>b.id===id)??null;}
event(type,data={}){const e={type,time:this.time,...data};this.events.push(e);return e;}
advance(dt){for(const c of this.controllers)c(this,dt);const t=this.time;for(const b of this.bodies)stepBody(b,t,dt);this.time=t+dt;for(const o of this.observers)o(this,dt);return this;}
/* Earth-fixed views of a body, for rendering, telemetry and ground contact. */
ecef(body){return eciToEcef(body.r,this.time,this.theta0);}
ecefVelocity(body){return eciToEcefVelocity(body.r,body.v,this.time,this.theta0);}
geodetic(body){return ecefToGeodetic(this.ecef(body));}
}
