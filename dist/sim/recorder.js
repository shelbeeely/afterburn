/* Bounded telemetry recorder: one Float32 ring buffer per body at a fixed sample rate, plus the event
   log. Times are stored relative to the first sample so float32 keeps sub-millisecond precision over a
   mission. Default budget: 10 Hz x 6000 samples x 16 channels x 4 B = 384 KB per body, 5 bodies ~ 1.9 MB. */
export const CHANNELS=Object.freeze(['time','latitude','longitude','altitude','speed','inertialSpeed','verticalSpeed','downrange','qbar','mach','mass','throttle','thrust','pitch','attitudeError','propellant']);
export class Recorder{
constructor({rate=10,capacity=6000,maxBodies=5,channels=CHANNELS}={}){this.rate=rate;this.interval=1/rate;this.capacity=capacity;this.maxBodies=maxBodies;this.channels=channels;this.tracks=new Map();this.events=[];this.epoch=null;}
reset(){this.tracks.clear();this.events=[];this.epoch=null;}
track(id){let t=this.tracks.get(id);if(!t){if(this.tracks.size>=this.maxBodies)return null;t={id,data:new Float32Array(this.capacity*this.channels.length),head:0,count:0,last:-Infinity};this.tracks.set(id,t);}return t;}
/* sample: object keyed by channel name; missing channels record NaN. Returns true if a sample was stored. */
record(id,time,sample){if(this.epoch===null)this.epoch=time;const t=this.track(id);if(!t||time-t.last<this.interval-1e-9)return false;t.last=time;const n=this.channels.length,o=t.head*n;for(let i=0;i<n;i++){const k=this.channels[i];t.data[o+i]=k==='time'?time-this.epoch:(sample[k]??NaN);}t.head=(t.head+1)%this.capacity;t.count=Math.min(this.capacity,t.count+1);return true;}
event(e){this.events.push({...e});}
bytes(){let b=0;for(const t of this.tracks.values())b+=t.data.byteLength;return b;}
/* Oldest-first column for one channel; time is returned in absolute sim seconds. */
series(id,channel){const t=this.tracks.get(id);if(!t)return new Float64Array(0);const n=this.channels.length,c=this.channels.indexOf(channel);if(c<0)throw new Error('unknown channel '+channel);const out=new Float64Array(t.count),start=(t.head-t.count+this.capacity)%this.capacity;for(let i=0;i<t.count;i++)out[i]=t.data[((start+i)%this.capacity)*n+c]+(channel==='time'?this.epoch:0);return out;}
toCSV(id){const cols=this.channels.map(c=>this.series(id,c)),rows=[this.channels.join(',')];for(let i=0;i<(cols[0]?.length??0);i++)rows.push(cols.map(c=>Number.isFinite(c[i])?+c[i].toPrecision(9):'').join(','));return rows.join('\n')+'\n';}
toJSON(meta={}){return {meta,rate:this.rate,channels:this.channels,bodies:[...this.tracks.keys()],events:this.events};}
}
