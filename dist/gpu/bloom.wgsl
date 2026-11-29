struct Params{texel:vec4f};
@group(0) @binding(0) var<uniform> u:Params;
@group(0) @binding(1) var source:texture_2d<f32>;
@group(0) @binding(2) var linearSampler:sampler;
struct V{@builtin(position) p:vec4f,@location(0) uv:vec2f};
@vertex fn vs(@builtin(vertex_index) i:u32)->V{var a=array<vec2f,3>(vec2f(-1.,-1.),vec2f(3.,-1.),vec2f(-1.,3.));var o:V;o.p=vec4f(a[i],0.,1.);o.uv=vec2f(a[i].x*.5+.5,.5-a[i].y*.5);return o;}
@fragment fn fs(v:V)->@location(0) vec4f{var sum=vec3f(0.);var distance=0.;var weight=0.;for(var y=0;y<2;y++){for(var x=0;x<2;x++){let q=textureSampleLevel(source,linearSampler,v.uv+(vec2f(f32(x),f32(y))*2.-1.)*u.texel.xy,0.);let l=dot(q.rgb,vec3f(.2126,.7152,.0722));let c=q.rgb*select(1.,max(0.,l-.6)/max(.0001,l),u.texel.z>.5);let w=dot(c,vec3f(.2126,.7152,.0722));sum+=c;weight+=w;distance+=q.a*w;}}return vec4f(sum*.25,select(65504.,distance/max(.0001,weight),weight>.0001));}
