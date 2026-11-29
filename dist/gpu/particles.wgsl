struct Frame { view:mat4x4f,projection:mat4x4f };

@group(0) @binding(0) var<uniform> u:Frame;

struct V{@builtin(position) p:vec4f,@location(0) uv:vec2f,@location(1) color:vec4f};
@vertex fn vs(@builtin(vertex_index) v:u32,@location(0) positionSize:vec4f,@location(1) colorAlpha:vec4f)->V{var points=array<vec2f,6>(vec2f(-1.,-1.),vec2f(1.,-1.),vec2f(-1.,1.),vec2f(-1.,1.),vec2f(1.,-1.),vec2f(1.,1.));let center=u.view*vec4f(positionSize.xyz,1.);var o:V;o.p=u.projection*vec4f(center.xy+points[v]*positionSize.w*.5,center.zw);o.uv=points[v];o.color=colorAlpha;return o;}
@fragment fn fs(v:V)->@location(0) vec4f{let r=dot(v.uv,v.uv);let edge=max(0.,1.-r);let alpha=edge*edge*v.color.a;if(alpha<.002){discard;}return vec4f(v.color.rgb,alpha);}
