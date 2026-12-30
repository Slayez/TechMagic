mod camera;
mod humanoid;
mod render;
mod world;
use camera::Camera;
use std::{sync::Arc, time::Instant};
use winit::{
    dpi::PhysicalSize,
    event::*,
    event_loop::EventLoop,
    keyboard::{KeyCode::*, PhysicalKey},
    window::WindowBuilder,
};
use world::*;
fn main() {
    let check=std::env::args().any(|s|s=="--quarry-check");
    let mut check_frame=0;
    let bench = std::env::args().any(|s| s == "--bench");
    let events = EventLoop::new().unwrap();
    let window = Arc::new(
        WindowBuilder::new()
            .with_title("TechMagic")
            .with_inner_size(if bench {
                PhysicalSize::new(1920, 1080)
            } else {
                PhysicalSize::new(1280, 720)
            })
            .build(&events)
            .unwrap(),
    );
    let mut gpu = pollster::block_on(render::Renderer::new(window.clone()));
    let mut game = if bench { None } else { Some(game::Game::new()) };
    let mut input = game::Input::default();
    let mut world = if bench {
        World::demo()
    } else {
        World::quarry()
    };
    let initial = world.count();
    let mut size = window.inner_size();
    let mut cam = Camera::start(size.width, size.height);
    if game.is_some() {
        cam.scale = size.height as f32 / 135.;
    }
    let mut mouse = (0f32, 0f32);
    let (mut left, mut right, mut drag, mut pause) = (false, false, false, false);
    let mut dots = false;
    let mut editor = game::Game::new();
    let mut cut_wait = 0u8;
    let mut follow = true;
    let mut mat = SAND;
    let mut radius = 10;
    let mut last = Instant::now();
    let mut elapsed = 0.;
    let mut frames = 0;
    let mut samples = Vec::<f64>::new();
    let mut acc = 0.;
    const DT: f64 = 1. / 60.;
    events.run(move|event,target|{match event{
 Event::AboutToWait=>{if size.width>0&&size.height>0{window.request_redraw()}},
 Event::WindowEvent{event,..}=>match event{
 WindowEvent::CloseRequested=>target.exit(),
 WindowEvent::Resized(s)=>{size=s;gpu.resize(s.width,s.height);cam=Camera::start(s.width,s.height);if game.is_some(){cam.scale=s.height as f32/135.;follow=true}},
 WindowEvent::Focused(false)=>{left=false;right=false;drag=false;input=Default::default()},
 WindowEvent::KeyboardInput{event:e,..}=>{
 if let PhysicalKey::Code(key)=e.physical_key{
 let down=e.state.is_pressed();
 if key==Escape && down{target.exit()}
 if check||bench||e.repeat{return}
 match key{
 KeyA|ArrowLeft=>input.walk_left=down,KeyD|ArrowRight=>input.walk_right=down,
 _=>{}
 }
 if !down{return}
 match key{
 F1|F2|KeyT|KeyR=>{
 let play=key==F1 || (key==KeyR && game.is_some());
 editor=game::Game::new();cut_wait=0;game=play.then(game::Game::new);
 world=if play{World::quarry()}else if key==KeyT{World::dam()}else{World::demo()};
 input=Default::default();pause=false;follow=true;left=false;right=false;
 cam=Camera::start(size.width,size.height);
 if play{cam.scale=size.height as f32/135.;}
 },
 KeyV=>dots=!dots,
 KeyF=>{if game.is_some(){follow=true;cam.scale=size.height as f32/135.}else{cam=Camera::fit(size.width,size.height)}},
 KeyP=>pause=!pause,
 _=>if let Some(g)=&mut game{
 match key{
 Space|KeyW|ArrowUp=>input.jump=true,
 KeyE=>input.take=true,
 Digit1=>g.pick=false,Digit2=>g.pick=true,
 Digit3=>g.selected=0,Digit4=>g.selected=1,Digit5=>g.selected=2,Digit6=>g.selected=3,
 _=>{}
 }
 }else{match key{
 Digit1=>mat=SAND,Digit2=>mat=WATER,Digit3=>mat=EARTH,Digit4=>mat=4,
 Space=>pause=!pause,BracketLeft=>radius=(radius-2).max(2),BracketRight=>radius=(radius+2).min(64),
 _=>{}
 }}
 }
 }},
 WindowEvent::CursorMoved{position,..} if !bench=>{
 let p=(position.x as f32,position.y as f32);
 if drag{follow=false;cam.x+=(mouse.0-p.0)/cam.scale;cam.y+=(mouse.1-p.1)/cam.scale}
 mouse=p;
 },
 WindowEvent::MouseInput{state,button,..} if !bench=>{
 let down=state.is_pressed();
 match button{MouseButton::Left=>{left=down;if down{input.use_tool=true}},MouseButton::Right=>right=down,MouseButton::Middle=>drag=down,_=>{}}
 },
 WindowEvent::MouseWheel{delta,..} if !bench=>cam.zoom(mouse,match delta{MouseScrollDelta::LineDelta(_,d)=>d,MouseScrollDelta::PixelDelta(p)=>p.y as f32/100.}),
 WindowEvent::RedrawRequested if size.width>0&&size.height>0=>{
 let now=Instant::now();let dt=(now-last).as_secs_f64();last=now;
 let (x,y)=cam.at(mouse);
 if game.is_none()&&(left||right)&&mat!=4{world.paint(x.floor() as _,y.floor() as _,radius,if right{AIR}else{mat});}
 if !pause{
 if check {
     acc=DT;
     let g=game.as_mut().unwrap();
     input.walk_right=check_frame<31;
     g.pick=check_frame<90;
     input.use_tool=matches!(check_frame,34|95);
 } else {acc+=dt.min(0.1);}
 while acc>=DT{
 if game.is_none()&&!bench{
 cut_wait=cut_wait.saturating_sub(1);
 if mat==4&&left&&cut_wait==0{editor.cut(&mut world,x.floor() as _,y.floor() as _,radius,true);cut_wait=12;}
 editor.bodies(&mut world);
 }
 if let Some(g)=&mut game{
 let (x,y)=if check {if g.pick {(483.,244.)}else{(465.,256.)}}else{(x,y)};
 input.use_tool|=left;input.dump=right;g.step(&mut world,&mut input,x.floor() as _,y.floor() as _);input.use_tool=false;}world.step();acc-=DT;}
 }
 if let Some(g)=&mut game{
 g.interpolation=(acc/DT) as f32;
 if follow{
 let center=g.render_center();
 cam.x=center.0-size.width as f32/(cam.scale*2.);
 cam.y=center.1-size.height as f32/(cam.scale*2.);
 }}
 let (x,y)=cam.at(mouse);
 let (x,y)=if check {if check_frame<90 {(483.,244.)}else{(465.,256.)}}else{(x,y)};
 let (r,playing,vol,mass,far)=if let Some(g)=&game{
 (if g.pick{5.}else{6.},1.,g.pack.volume() as f32/1000.,g.pack.mass() as f32/1500.,(!g.aim_valid(&world,x.floor() as _,y.floor() as _)) as u8 as f32)
 }else{(radius as f32,0.,0.,0.,0.)};
 if !gpu.draw(&world,game.as_ref(),[cam.x,cam.y,cam.scale,0.,x,y,r,dots as u8 as f32,playing,vol,mass,far]){return}
 if check {
     check_frame+=1;
     if check_frame==155 {
         let g=game.as_ref().unwrap();
         let pieces=(0..W*H).filter(|&i|world.surface_flags(i)&16!=0).count();
         println!("Quarry: x={} detached cells={} soil collected={}",g.x,pieces,g.pack.units[0]);
         assert!(g.x>466 && pieces>110 && g.pack.units[0]>0);
         target.exit();
     }
 }
 frames+=1;elapsed+=dt;
 if bench{
 samples.push(dt*1000.);
 if samples.len()==601{
 let times=&mut samples[1..];times.sort_by(f64::total_cmp);
 let avg=times.iter().sum::<f64>()/600.;
 assert_eq!(initial,world.count());
 println!("{}x{} | 600 frames | {:.2} FPS | mean {:.3} ms | p95 {:.3} ms | [empty terrain, earth, sand, water particles] {:?}",size.width,size.height,1000./avg,avg,times[569],initial);
 target.exit();
 }
 }
 if elapsed>=0.5{
 if let Some(g)=&game{
 window.set_title(&format!("TechMagic   {:.0} FPS   |   {}   |   ПКМ {} × {}   |   Объём {}/1000   Масса {}/1500   |   {}   {}",frames as f64/elapsed,if g.carrying(){"Глыба в руках · E"}else if g.pick{"2 Кирка"}else{"1 Лопата"},game::NAMES[g.selected],g.pack.units[g.selected],g.pack.volume(),g.pack.mass(),if pause{"Пауза"}else if g.pack.load()>0.75{"Перегруз"}else{""},g.info(&world,x as i32,y as i32)));
 }else{
 window.set_title(&format!("TechMagic   |   {:.1} FPS   {:.2} ms   |   {} chunks   |   {} [{}]   {}",frames as f64/elapsed,1000.*elapsed/frames as f64,world.awake(),["","Земля","Песок","Вода","Отколоть"][mat as usize],radius,if pause{"Пауза"}else{""}));
 } frames=0;elapsed=0.;
 }
 },
 _=>{}
 },_=>{}
 }}).unwrap()
}
