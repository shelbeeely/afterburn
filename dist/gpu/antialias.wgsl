@group(0) @binding(0) var source:texture_2d<f32>;
@group(0) @binding(1) var linearSampler:sampler;
struct V{@builtin(position) p:vec4f,@location(0) uv:vec2f};
@vertex fn vs(@builtin(vertex_index) i:u32)->V{var a=array<vec2f,3>(vec2f(-1.,-1.),vec2f(3.,-1.),vec2f(-1.,3.));var o:V;o.p=vec4f(a[i],0.,1.);o.uv=vec2f(a[i].x*.5+.5,.5-a[i].y*.5);return o;}
fn at(uv:vec2f)->vec3f{return textureSampleLevel(source,linearSampler,uv,0.).rgb;}
fn luma(c:vec3f)->f32{return dot(c,vec3f(.299,.587,.114));}
@fragment fn fs(v:V)->@location(0) vec4f{let texel=1./vec2f(textureDimensions(source));let c=at(v.uv);let nw=at(v.uv+vec2f(-1.,-1.)*texel);let ne=at(v.uv+vec2f(1.,-1.)*texel);let sw=at(v.uv+vec2f(-1.,1.)*texel);let se=at(v.uv+vec2f(1.,1.)*texel);let m=luma(c);let lo=min(m,min(min(luma(nw),luma(ne)),min(luma(sw),luma(se))));let hi=max(m,max(max(luma(nw),luma(ne)),max(luma(sw),luma(se))));if(hi-lo<max(.0312,hi*.125)){return vec4f(c,1.);}var dir=vec2f(-((luma(nw)+luma(ne))-(luma(sw)+luma(se))),(luma(nw)+luma(sw))-(luma(ne)+luma(se)));let reduce=max((luma(nw)+luma(ne)+luma(sw)+luma(se))*.03125,.0078125);dir=clamp(dir/(min(abs(dir.x),abs(dir.y))+reduce),vec2f(-8.),vec2f(8.))*texel;let a=(at(v.uv-dir/6.)+at(v.uv+dir/6.))*.5;let b=a*.5+(at(v.uv-dir*.5)+at(v.uv+dir*.5))*.25;let lb=luma(b);return vec4f(select(b,a,lb<lo||lb>hi),1.);}
