@group(0) @binding(0) var cells: texture_2d<u32>;
struct Params { camera: vec4f, brush: vec4f, hud:vec4f, actor:vec4f, bones:array<vec4f,320> }
@group(0) @binding(1) var<uniform> u: Params;

@group(0) @binding(2) var<storage,read> fluid:array<u32>;

// Query only bins overlapping a radius of eight terrain units. Reconstruct
// the surface at display resolution, independent of the terrain texels.
fn water(pos:vec2f, background:vec3f)->vec3f{
 let lo=vec2i(floor((pos-8.)*0.1))+vec2i(1);
 let hi=vec2i(floor((pos+8.)*0.1))+vec2i(1);
 var density=0.;
 var speed=0.;
 var nearest=26.;
 var normal=vec2f(0.);
 for(var y=lo.y;y<=hi.y;y++){
  for(var x=lo.x;x<=hi.x;x++){
   let bin=u32(y*105+x);
   let end=fluid[bin+1u];
   for(var i=fluid[bin];i<end;i++){
    let k=6301u+i*4u;
    let delta=pos-bitcast<vec2f>(vec2u(fluid[k],fluid[k+1u]));
    let r2=dot(delta,delta);
    if(r2>=64.){continue;}
    let v=bitcast<vec2f>(vec2u(fluid[k+2u],fluid[k+3u]));
    let q=1.-r2/64.;
    nearest=min(nearest,r2);
    density+=q*q*q;
    speed+=q*q*q*length(v);
    normal+=delta*q*q;
   }
  }
 }
 if(density<.01){return background;}
 let t=clamp(speed/(density*3.5),0.,1.);
 let slow=vec3f(.008,.083,.31);
 let fast=vec3f(.012,.55,.86);
 var c=mix(slow,fast,smoothstep(.01,.93,t));
 let edge=.6/u.camera.z;
 var alpha=1.;
 if(u.brush.w>.5){
    alpha=1.-smoothstep(1.96-edge,1.96+edge,sqrt(nearest));
 }else{
    // The analytical gradient converts density to approximate signed
    // distance. A narrow highlight follows only the outward-facing edge.
    let gradient=length(normal)*6./64.;
    let distanceIn=(density-.54)/max(gradient,.045);
    alpha=smoothstep(-edge,edge,distanceIn);
    let up=clamp(-normal.y/max(length(normal),.001),0.,1.);
    let rim=(1.-smoothstep(.12,.56+edge,distanceIn))*smoothstep(.055,.15,gradient);
    let light=exp(-max(0.,distanceIn)*.45);
    c+=vec3f(.004,.082,.084)*light;
    c=mix(c,vec3f(.52,.93,1.),rim*(.18+.75*up));
    c=mix(c,vec3f(.66,.95,1.),smoothstep(.7,1.,t)*rim);
 }
 return mix(background,c,alpha);
}
@vertex fn vs(@builtin(vertex_index) i:u32)->@builtin(position) vec4f {
 return vec4f(f32(i&1u)*4.-1., f32(i>>1u)*4.-1.,0.,1.);
}
@fragment fn fs(@builtin(position) pixel:vec4f)->@location(0) vec4f {
 if(u.hud.x>0. && pixel.x>14. && pixel.x<238. && pixel.y>14. && pixel.y<50.){
    let mass=pixel.y>32.;
    let load=select(u.hud.y,u.hud.z,mass);
    let color=select(select(vec3f(.08,.66,.54),vec3f(.18,.51,.94),mass),vec3f(1.,.32,.05),load>.75);
    let gap=select(23.,41.,mass);
    let bar=abs(pixel.y-gap)<5. && pixel.x>22. && pixel.x<22.+208.*load;
    return vec4f(select(vec3f(.012,.024,.044),color,bar),1.);
 }
 let pos=pixel.xy/u.camera.z+u.camera.xy;
 let p=vec2i(floor(pos));
 if(any(p<vec2i(0))||any(p>=vec2i(textureDimensions(cells)))){return vec4f(0.009,0.014,0.025,1.);}
 let texel=textureLoad(cells,p,0);
 let packed=texel.r;
 let m=packed & 7u;
 let shade=f32(packed >> 3u)/31.;
 let fleck=select(0.,.18,shade>.94);
 let top=p.y==0 || textureLoad(cells,p-vec2i(0,1),0).r==0u;
 var c=mix(vec3f(.026,.055,.12),vec3f(.21,.42,.48),pos.y/576.);
 if(m==3u){
    c=vec3f(.24,.107,.057)*(.7+shade*5.);
 }else if(m==6u || m==7u){
    c=select(vec3f(.16,.19,.23),vec3f(.68,.215,.066),m==7u)*(.73+.47*shade);
 }else if(m==1u){
 c=select(vec3f(.13,.062,.05)*(.65+.6*shade),vec3f(.23,.55,.26),top);
 }else if(m==2u){
 c=mix(vec3f(.47,.17,.025),vec3f(1.,.69,.23),shade)+vec3f(fleck)+select(0.,.09,top);
 }else if(m==4u){
 c=mix(vec3f(.16,.065,.022),vec3f(.57,.3,.095),shade)+vec3f(fleck*.5);
 }else if(m==5u){
 c=mix(vec3f(.39,.24,.09),vec3f(.97,.72,.28),shade);
 }else{
 c=water(pos,c);
 }
 // Each detached body carries its own four contour bits, even at contact.
 let edges=texel.g & 15u;
 let body=(texel.g & 16u)!=0u;
 let loose=(texel.g & 32u)!=0u;
 let uv=fract(pos);
 let detail=smoothstep(1.7,5.5,u.camera.z);
 if(loose){
    // Granules have a small contact shadow and a lit upper face.
    let q=uv-vec2f(.5)+vec2f(.10,-.08)*(shade-.5);
    let radius=select(length(q),max(abs(q.x),abs(q.y))+.28*min(abs(q.x),abs(q.y)),m==6u||m==7u);
    let border=smoothstep(.38,.56,radius);
    let light=1.10-.34*q.y-.17*q.x-.50*border;
    c*=mix(1.,light,detail);
    c+=vec3f(.12)*detail*(1.-smoothstep(.06,.20,length(q+vec2f(.12,.16))));
 }else if(body){
    // A chipped face with fine planes anchored to each material sample.
    let facet=smoothstep(.46,.54,uv.y*.72+uv.x*.28+shade*.35);
    c*=1.+(.08-.14*facet)*detail;
 }else if(m==6u||m==7u||m==1u){
    // Continuous bedding runs across intact cells only.
    let bed=pos.y+.23*pos.x+1.45*sin(.16*pos.x)+.35*sin(.47*pos.x+.17*pos.y);
    let layer=fract(bed*.145);
    let vein=1.-smoothstep(.012,.050,abs(layer-.24));
    c*=.94+.12*layer-.26*vein+.065*sin(1.7*bed);
 }
 if(edges!=0u){
    let f=fract(pos);
    var d=1.;
    if((edges & 1u)!=0u){d=min(d,f.x);}
    if((edges & 2u)!=0u){d=min(d,1.-f.x);}
    if((edges & 4u)!=0u){d=min(d,f.y);}
    if((edges & 8u)!=0u){d=min(d,1.-f.y);}
    let px=1./u.camera.z;
    let width=clamp(1.1*px,.10,.24);
    let seam=1.-smoothstep(width-.5*px,width+.5*px,d);
    let rim=1.-smoothstep(0.,max(.06,.8*px),abs(d-width-.55*px));
    c=mix(c+vec3f(.145)*rim,c*.12,seam);
 }
 if(u.hud.x>.5){
    let raw=(pos-u.actor.xy)*vec2f(u.actor.z,1.);
    let local=raw;
    if(abs(local.x)<60. && abs(local.y-12.)<60.){
        let feather=max(.028,.44/u.camera.z);
        for(var j=0u;j<u32(u.actor.w)*2u;j+=2u){
            let seg=u.bones[j];
            let brush=u.bones[j+1u];
            let axis=seg.zw-seg.xy;
            let diff=local-seg.xy;
            let along=clamp(dot(axis,diff)/max(.0001,dot(axis,axis)),0.,1.);
            let dist=length(diff-axis*along);
            let alpha=1.-smoothstep(brush.x-feather,brush.x+feather,dist);
            c=mix(c,brush.yzw,alpha);
        }
    }
 }
 if(abs(distance(pos,u.brush.xy)-u.brush.z)*u.camera.z<1.){c=select(vec3f(1.),vec3f(.96,.16,.04),u.hud.w>.5);}
 return vec4f(c,1.);
}

