/* Mass properties of a part tree: total mass, centre of mass and the 3x3 inertia tensor about the
   centre of mass, in the vehicle body frame (+y toward the nose, origin on the axis at the booster
   gimbal plane). Each part and each tank's propellant is an inertia primitive; the tensor is a
   parallel-axis sum. Every primitive's long axis is body +y.

   Part   {id, group, dryMass, position, inertia:{kind:'cylinder'|'shell'|'box'|'point', radius?, length?, size?, half?}}
     cylinder: solid cylinder (radius, length); shell: thin open cylindrical shell (radius, length);
     box: size [x,y,z]; point: no own inertia. `half:'+z'|'-z'|'+x'|'-x'` on a shell marks a half shell cut
     by the plane through the axis; `position` is then the half shell's centroid (2r/pi off the axis).
   Propellant: a solid cylinder of the tank radius from bottomY up to the fill height, so the centre of
   mass and inertia move as the tank drains. Fill height = mass / (density * pi r^2), capped at the tank top.
   Matrices are row-major flat arrays of 9 (same as vec.js). */

/* Inertia of a primitive about its own centre of mass, body axes. Returns a flat 3x3. */
export function primitiveInertia(mass,inertia){
  const kind=inertia?.kind??'point';
  if(kind==='point'||!(mass>0))return [0,0,0,0,0,0,0,0,0];
  if(kind==='box'){const [a,b,c]=inertia.size;return [mass*(b*b+c*c)/12,0,0,0,mass*(a*a+c*c)/12,0,0,0,mass*(a*a+b*b)/12];}
  const r=inertia.radius,l=inertia.length??0;
  if(kind==='cylinder'){const lat=mass*(3*r*r+l*l)/12;return [lat,0,0,0,mass*r*r/2,0,0,0,lat];}
  if(kind==='shell'){
    const lat=mass*(r*r/2+l*l/12),ax=mass*r*r;
    if(!inertia.half)return [lat,0,0,0,ax,0,0,0,lat];
    /* Half shell: about the geometric axis the moments equal the full shell's (x^2 and z^2 still average r^2/2).
       Move them to the centroid, which sits d = 2r/pi off the axis along the cut normal. */
    const d=2*r/Math.PI,md2=mass*d*d,alongZ=inertia.half.endsWith('z');
    return alongZ?[lat-md2,0,0,0,ax-md2,0,0,0,lat]:[lat,0,0,0,ax-md2,0,0,0,lat-md2];
  }
  throw new Error(`unknown inertia primitive ${kind}`);
}

/* Height of liquid above the tank bottom for a propellant mass. */
export function fillHeight(spec,mass){
  const h=Math.max(0,mass)/(spec.density*Math.PI*spec.radius**2);
  return Math.min(h,spec.topY-spec.bottomY);
}

/* Propellant in a tank as a mass element {mass, position, inertia}. */
export function propellantElement(spec,mass){
  const m=Math.max(0,mass),h=fillHeight(spec,m);
  return {mass:m,position:[0,spec.bottomY+h/2,0],inertia:{kind:'cylinder',radius:spec.radius,length:h}};
}

const tankList=specs=>Array.isArray(specs)?specs:(specs?.tanks??[]);
function stateMass(tankStates,id){
  if(!tankStates)return 0;
  if(Array.isArray(tankStates)){const s=tankStates.find(x=>x.id===id);return s?s.mass:0;}
  const s=tankStates[id];return s==null?0:(typeof s==='number'?s:s.mass);
}

/* Sum mass elements {mass, position, inertia primitive} into {mass, centerOfMass, inertia}. */
export function combine(elements){
  let mass=0;const c=[0,0,0];
  for(const e of elements){if(!(e.mass>0))continue;mass+=e.mass;for(let i=0;i<3;i++)c[i]+=e.mass*e.position[i];}
  if(!(mass>0))return {mass:0,centerOfMass:[0,0,0],inertia:[0,0,0,0,0,0,0,0,0]};
  for(let i=0;i<3;i++)c[i]/=mass;
  const I=[0,0,0,0,0,0,0,0,0];
  for(const e of elements){
    if(!(e.mass>0))continue;
    const own=primitiveInertia(e.mass,e.inertia),d=[e.position[0]-c[0],e.position[1]-c[1],e.position[2]-c[2]],d2=d[0]*d[0]+d[1]*d[1]+d[2]*d[2];
    for(let i=0;i<3;i++)for(let j=0;j<3;j++)I[i*3+j]+=own[i*3+j]+e.mass*((i===j?d2:0)-d[i]*d[j]);
  }
  /* Enforce exact symmetry against round-off. */
  for(let i=0;i<3;i++)for(let j=i+1;j<3;j++){const s=(I[i*3+j]+I[j*3+i])/2;I[i*3+j]=s;I[j*3+i]=s;}
  return {mass,centerOfMass:c,inertia:I};
}

/* parts: Part[]; tankStates: TankState[] or {[tankId]: TankState|kg} (missing tanks count as empty);
   specs: a Vehicle (uses .tanks) or a TankSpec[]. Only tanks whose group appears among `parts` count, so a
   split body passes its own parts with the full tank-state list. */
export function massProperties(parts,tankStates,specs){
  const groups=new Set(parts.map(p=>p.group)),elements=parts.map(p=>({mass:p.dryMass,position:p.position,inertia:p.inertia}));
  for(const t of tankList(specs)){if(!groups.has(t.group))continue;const m=stateMass(tankStates,t.id);if(m>0)elements.push(propellantElement(t,m));}
  return combine(elements);
}

/* Tank states filled to a fraction of capacity, in the {id, mass} shape massProperties reads. */
export function filledTanks(specs,fraction=1){return tankList(specs).map(t=>({id:t.id,mass:t.capacity*fraction}));}
