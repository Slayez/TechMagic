mod humanoid {
    //! Shared humanoid rig. Local coordinates are in world units, +Y points down.
    use std::ops::{Add, Mul, Sub};
    #[derive(Default, Clone, Copy, Debug)]
    pub struct Point(pub f32, pub f32);
    impl Add for Point {
        type Output = Self;
        fn add(self, b: Self) -> Self {
            Self(self.0 + b.0, self.1 + b.1)
        }
    }
    impl Sub for Point {
        type Output = Self;
        fn sub(self, b: Self) -> Self {
            Self(self.0 - b.0, self.1 - b.1)
        }
    }
    impl Mul<f32> for Point {
        type Output = Self;
        fn mul(self, k: f32) -> Self {
            Self(self.0 * k, self.1 * k)
        }
    }
    impl Point {
        fn perp(self) -> Self {
            Self(-self.1, self.0)
        }
        fn length(self) -> f32 {
            self.0.hypot(self.1)
        }
        fn unit(self) -> Self {
            if self.length() < 0.0001 {
                Self(0., 1.)
            } else {
                self * (1. / self.length())
            }
        }
    }
    #[derive(Clone, Copy)]
    pub struct Build {
        pub thigh: f32,
        pub shin: f32,
        pub torso: f32,
        pub upper: f32,
        pub fore: f32,
        pub head: f32,
    }
    impl Default for Build {
        fn default() -> Self {
            Self {
                thigh: 5.9,
                shin: 5.65,
                torso: 6.55,
                upper: 4.2,
                fore: 3.8,
                head: 3.2,
            }
        }
    }
    #[derive(Default, Clone, Copy)]
    pub struct Limb {
        pub root: Point,
        pub joint: Point,
        pub tip: Point,
    }
    fn solve(root: Point, target: Point, a: f32, b: f32, bend: f32) -> Limb {
        let v = target - root;
        let u = v.unit();
        let d = v.length().clamp((a - b).abs() + 0.001, a + b - 0.001);
        let along = (a * a - b * b + d * d) / (2. * d);
        Limb {
            root,
            joint: root + u * along + u.perp() * (bend * (a * a - along * along).max(0.).sqrt()),
            tip: root + u * d,
        }
    }
    #[derive(Default, Clone, Copy)]
    pub enum Gear {
        #[default]
        Shovel,
        Pick,
        Carry,
        Pull(Point),
    }
    #[derive(Default)]
    pub struct Motion {
        pub phase: f32,

        pub feet: [f32; 2],
        pub time: f32,
        pub stride: f32,
        pub airborne: bool,
        pub aim: f32,
        pub swing: f32,
        pub contact: Option<Point>,
        pub load: f32,
        pub gear: Gear,
    }
    #[derive(Default)]
    pub struct Pose {
        pub pelvis: Point,
        pub chest: Point,
        pub head: Point,
        pub arms: [Limb; 2],
        pub legs: [Limb; 2],
        pub grip: Point,
        pub tool_axis: Point,
        pub tip: Point,
        pub backpack: Point,
    }
    impl Build {
        pub fn pose(&self, m: &Motion) -> Pose {
            let swing = (std::f32::consts::PI * m.swing).sin();
            let lean = match m.gear {
                Gear::Carry => -0.10,
                Gear::Pull(_) => -0.27,
                _ => 0.08 + m.stride * 0.1 + swing * 0.28 + m.load * 0.09,
            };
            let bob = m.stride * 0.48 * (m.phase * 2.).cos() + m.time.sin() * 0.085;
            let t = m.swing;
            let smooth = |k: f32| {
                let k = k.clamp(0., 1.);
                k * k * (3. - 2. * k)
            };
            let hit = smooth((t - 0.24) / 0.36) * (1. - smooth((t - 0.66) / 0.34));
            let lift = smooth(t / 0.25) * (1. - smooth((t - 0.25) / 0.32));
            let pelvis = Point(0., 12.1 + bob + swing * 0.65 + m.load * 0.38 + hit * 2.15);
            let spine = Point(lean, -1.).unit();
            let chest = (pelvis + spine * self.torso) * (1. - hit) + Point(2., 9.) * hit;
            let head = chest + Point(0.28, -1.04 - self.head * 0.5);
            let mut pose = Pose {
                pelvis,
                chest,
                head,
                backpack: chest + Point(-2., 2.),
                ..Pose::default()
            };
            for side in 0..2 {
                let s = if side == 0 { 1. } else { -1. };
                let dx = s * (1.55 * (1. - m.stride) + m.phase.cos() * 3.75 * m.stride);
                let foot = if m.airborne {
                    Point(2.25 * s, 20.1 - s * 1.35)
                } else {
                    Point(
                        dx,
                        23. + m.feet[side] - (s * m.phase.sin()).max(0.) * 2.15 * m.stride,
                    )
                };
                pose.legs[side] = solve(
                    pelvis + Point(s * 0.52, 0.),
                    foot,
                    self.thigh,
                    self.shin,
                    -1.,
                );
            }
            let idle = -0.86 + m.aim * 0.35 + 0.1 * m.stride * m.phase.sin();
            let contact = m.contact.unwrap_or(chest + Point(12., 5.));
            let diff = contact - chest;
            let strike = diff.1.atan2(diff.0);
            let angle = (idle - lift * 0.85) * (1. - hit) + strike * hit;
            let axis = Point(angle.cos(), angle.sin());
            let length = if matches!(m.gear, Gear::Pick) {
                11.8
            } else {
                12.5
            };
            let grip = match m.gear {
                Gear::Carry => chest + Point(3.2, 3.9),
                Gear::Pull(_) => chest + Point(5.3, 2.3),
                _ => {
                    let resting = chest + Point(3.5 - lift * 0.65, 3.3 - lift * 3.8);
                    let extended = chest + axis * (diff.length() - length).clamp(-2., 5.7);
                    resting * (1. - hit) + extended * hit
                }
            };
            pose.grip = grip;
            pose.tool_axis = axis;
            let tip_distance = length * (1. - hit)
                + hit
                    * ((diff.length() - (grip - chest).0 * axis.0 - (grip - chest).1 * axis.1)
                        .clamp(2., length));
            pose.tip = grip + axis * tip_distance;
            for side in 0..2 {
                let s = if side == 0 { 1. } else { -1. };
                let hand = match m.gear {
                    Gear::Carry => grip + Point(2.0 + s * 1.45, 1.4),
                    Gear::Pull(_) => grip + Point(s * 0.7, 0.5 * s),
                    _ => grip + axis * (s * 1.63),
                };
                pose.arms[side] =
                    solve(chest + Point(s * 0.56, 0.), hand, self.upper, self.fore, 1.);
            }
            pose
        }
    }
    type Color = [f32; 3];
    const DARK: Color = [0.012, 0.018, 0.03];
    const STEEL: Color = [0.25, 0.36, 0.39];
    const LIGHT: Color = [0.68, 0.83, 0.78];
    const LEATHER: Color = [0.20, 0.067, 0.03];
    const BRASS: Color = [0.88, 0.38, 0.046];
    const SKIN: Color = [0.69, 0.31, 0.14];
    pub struct Outfit {
        pub coat: Color,
        pub trousers: Color,
        pub hair: Color,
    }
    impl Default for Outfit {
        fn default() -> Self {
            Self {
                coat: [0.022, 0.22, 0.23],
                trousers: [0.043, 0.083, 0.115],
                hair: [0.091, 0.033, 0.021],
            }
        }
    }
    pub const MAX_STROKES: usize = 96;
    // Each segment is a capsule attached to two named joints or local sockets.
    pub struct Mesh {
        pub data: Vec<[f32; 4]>,
    }
    impl Mesh {
        fn line(&mut self, a: Point, b: Point, r: f32, c: Color) {
            self.data.push([a.0, a.1, b.0, b.1]);
            self.data.push([r, c[0], c[1], c[2]]);
        }
        fn limb(&mut self, l: Limb, r: f32, c: Color) {
            self.line(l.root, l.joint, r + 0.16, DARK);
            self.line(l.joint, l.tip, r + 0.04, DARK);
            self.line(l.root, l.joint, r, c);
            self.line(l.joint, l.tip, r - 0.13, c);
        }
        pub fn new(p: &Pose, m: &Motion, build: &Build, outfit: &Outfit) -> Self {
            let mut g = Self {
                data: Vec::with_capacity(MAX_STROKES * 2),
            };
            let h = p.pelvis;
            let c = p.chest;
            let b = p.backpack;
            g.limb(p.arms[0], 0.66, DARK);
            for side in 0..2 {
                let leg = p.legs[side];
                let foot = leg.tip;
                let col = if side == 0 {
                    [0.022, 0.039, 0.059]
                } else {
                    outfit.trousers
                };
                g.limb(leg, 0.88, col);
                let boot = foot + (leg.joint - foot) * 0.45;
                g.line(boot, foot, 0.78, DARK);
                g.line(boot, foot, 0.60, LEATHER);
                g.line(
                    foot + Point(-0.16, 0.16),
                    foot + Point(1.25, 0.21),
                    0.71,
                    DARK,
                );
                g.line(foot, foot + Point(1.18, 0.06), 0.46, LEATHER);
                g.line(boot, boot + Point(0.38, 0.), 0.19, BRASS);
                g.line(leg.joint, leg.joint + Point(0.18, -0.24), 0.66, DARK);
                g.line(
                    leg.joint + Point(0.26, 0.),
                    leg.joint + Point(0.32, -0.3),
                    0.41,
                    STEEL,
                );
            }
            g.line(b + Point(-0.38, -1.47), b + Point(-0.72, 1.62), 1.43, DARK);
            g.line(
                b + Point(-0.38, -1.47),
                b + Point(-0.72, 1.62),
                1.22,
                LEATHER,
            );
            g.line(b + Point(-1.15, -1.34), b + Point(-1.43, 0.5), 0.33, STEEL);
            g.line(b + Point(-1.65, 0.7), b + Point(0.2, 0.9), 0.18, BRASS);
            g.line(c, h, 1.84, DARK);
            g.line(c, h, 1.59, outfit.coat);
            g.line(
                h - Point(1.4, 0.3),
                h + Point(1.38, 0.10),
                1.05,
                outfit.trousers,
            );
            g.line(
                c + Point(0.6, 0.65),
                h + Point(0.75, -1.2),
                0.73,
                outfit.coat,
            );
            g.line(c + Point(-0.92, -0.3), h + Point(1.1, -1.2), 0.30, LEATHER);
            g.line(h + Point(-1.55, -0.85), h + Point(1.48, -0.85), 0.49, DARK);
            g.line(h + Point(0.8, -0.85), h + Point(1.35, -0.85), 0.32, BRASS);
            g.line(h + Point(-1.1, -0.36), h + Point(-1.3, 0.35), 0.63, LEATHER);
            let head = p.head;
            let unit = build.head / 3.2;
            let at = |x, y| head + Point(x, y) * unit;
            g.line(c, head, 0.88, DARK);
            g.line(at(-0.1, -0.52), at(0.26, 0.55), 1.28 * unit, DARK);
            g.line(at(0.25, -0.44), at(0.56, 0.57), 0.91 * unit, SKIN);
            g.line(at(0.85, 0.), at(1.49, 0.27), 0.24 * unit, SKIN);
            g.line(at(0.18, 0.99), at(0.91, 1.04), 0.39 * unit, LEATHER);
            g.line(at(0.65, -0.08), at(1.14, -0.12), 0.15 * unit, DARK);
            g.line(at(-0.61, -0.92), at(0.49, -1.06), 0.82 * unit, outfit.hair);
            g.line(at(-0.84, -0.77), at(-0.85, 0.16), 0.52 * unit, outfit.hair);
            g.line(at(-0.56, -1.46), at(1.12, -1.17), 0.33 * unit, outfit.hair);
            g.line(at(-0.89, -1.14), at(0.26, -1.65), 0.19 * unit, LEATHER);
            g.line(at(-0.41, 0.), at(-0.38, 0.24), 0.28 * unit, SKIN);
            let a = p.tool_axis;
            let n = a.perp();
            let grip = p.grip;
            match m.gear {
                Gear::Carry => {
                    g.line(p.arms[0].tip, p.arms[0].tip, 0.62, LEATHER);
                }
                Gear::Pull(end) => {
                    g.line(grip, end, 0.22, BRASS);
                }
                Gear::Pick | Gear::Shovel => {
                    let end = if matches!(m.gear, Gear::Pick) {
                        p.tip - a * 0.5
                    } else {
                        p.tip - a * 2.05
                    };
                    g.line(p.tip - a * 15.2, end, 0.40, DARK);
                    g.line(p.tip - a * 15.2, end, 0.25, [0.45, 0.18, 0.06]);
                    if matches!(m.gear, Gear::Pick) {
                        for s in [-1., 1.] {
                            let elbow = end + n * (s * 1.9) - a * 0.26;
                            g.line(end, elbow, 0.61, DARK);
                            g.line(elbow, elbow + n * s - a * 0.81, 0.31, LIGHT);
                            g.line(end, elbow, 0.42, STEEL);
                        }
                    } else {
                        g.line(end - a * 0.58, end + a * 1.42, 1.57, DARK);
                        g.line(end - a * 0.58, end + a * 1.42, 1.36, STEEL);
                        g.line(end - a * 1.29, end + a * 0.90, 0.29, LIGHT);
                        g.line(
                            end + a * 1.75 - n * 0.9,
                            end + a * 1.75 + n * 0.9,
                            0.32,
                            LIGHT,
                        );
                    }
                    g.line(p.arms[0].tip, p.arms[0].tip, 0.67, LEATHER);
                }
            }
            let arm = p.arms[1];
            g.limb(arm, 0.70, outfit.coat);
            g.line(arm.root, arm.root + Point(-0.12, 0.31), 0.98, DARK);
            g.line(arm.root, arm.root + Point(-0.12, 0.22), 0.78, STEEL);
            g.line(arm.root, arm.root, 0.33, BRASS);
            g.line(
                arm.joint + (arm.tip - arm.joint) * 0.53,
                arm.tip,
                0.65,
                LEATHER,
            );
            g.line(arm.tip, arm.tip, 0.75, DARK);
            g.line(arm.tip, arm.tip, 0.56, BRASS);
            assert!(g.data.len() <= MAX_STROKES * 2);
            g
        }
    }
    #[cfg(test)]
    mod tests {
        use super::*;
        #[test]
        fn joint_lengths() {
            let b = Build::default();
            for gear in [
                Gear::Pick,
                Gear::Shovel,
                Gear::Carry,
                Gear::Pull(Point(16., 15.)),
            ] {
                for n in 0..60 {
                    let m = Motion {
                        gear,
                        phase: n as f32 * 0.3,
                        stride: 1.,
                        airborne: n > 40,
                        swing: n as f32 / 60.,
                        ..Motion::default()
                    };
                    let p = b.pose(&m);
                    for (limbs, a, z) in [(p.arms, b.upper, b.fore), (p.legs, b.thigh, b.shin)] {
                        for l in limbs {
                            assert!(((l.joint - l.root).length() - a).abs() < 0.001);
                            assert!(((l.tip - l.joint).length() - z).abs() < 0.001)
                        }
                    }
                    Mesh::new(&p, &m, &b, &Outfit::default());
                }
            }
        }
    }
}
use crate::world::*;
use std::sync::Arc;
use wgpu::*;
use winit::window::Window;
pub struct Renderer {
    surface: Surface<'static>,
    device: Device,
    queue: Queue,
    config: SurfaceConfiguration,
    pipeline: RenderPipeline,
    group: BindGroup,
    texture: Texture,
    particles: Buffer,
    params: Buffer,
}
impl Renderer {
    pub async fn new(window: Arc<Window>) -> Self {
        let size = window.inner_size();
        let instance = Instance::default();
        let surface = instance.create_surface(window).unwrap();
        let adapter = instance
            .request_adapter(&RequestAdapterOptions {
                compatible_surface: Some(&surface),
                ..Default::default()
            })
            .await
            .expect("No GPU adapter");
        println!("{:?}", adapter.get_info());
        let (device, queue) = adapter
            .request_device(&DeviceDescriptor::default(), None)
            .await
            .unwrap();
        let mut config = surface
            .get_default_config(&adapter, size.width.max(1), size.height.max(1))
            .unwrap();
        config.usage |= TextureUsages::COPY_SRC;
        config.present_mode = PresentMode::AutoVsync;
        surface.configure(&device, &config);
        let texture = device.create_texture(&TextureDescriptor {
            label: None,
            size: Extent3d {
                width: W as _,
                height: H as _,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: TextureDimension::D2,
            format: TextureFormat::R8Uint,
            usage: TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST,
            view_formats: &[],
        });
        let params = device.create_buffer(&BufferDescriptor {
            label: None,
            size: 48 + 16 * (1 + 2 * crate::humanoid::MAX_STROKES as u64),
            usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let particles = device.create_buffer(&BufferDescriptor {
            label: Some("SPH positions and velocities"),
            size: 2 * 1024 * 1024,
            usage: BufferUsages::STORAGE | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let shader = device.create_shader_module(include_wgsl!("../src/world.wgsl"));
        let pipeline = device.create_render_pipeline(&RenderPipelineDescriptor {
            label: None,
            layout: None,
            vertex: VertexState {
                module: &shader,
                entry_point: "vs",
                buffers: &[],
            },
            fragment: Some(FragmentState {
                module: &shader,
                entry_point: "fs",
                targets: &[Some(config.format.into())],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
        });
        let group = device.create_bind_group(&BindGroupDescriptor {
            label: None,
            layout: &pipeline.get_bind_group_layout(0),
            entries: &[
                BindGroupEntry {
                    binding: 2,
                    resource: particles.as_entire_binding(),
                },
                BindGroupEntry {
                    binding: 0,
                    resource: BindingResource::TextureView(
                        &texture.create_view(&Default::default()),
                    ),
                },
                BindGroupEntry {
                    binding: 1,
                    resource: params.as_entire_binding(),
                },
            ],
        });
        Self {
            surface,
            device,
            queue,
            config,
            pipeline,
            group,
            particles,
            texture,
            params,
        }
    }
    pub fn resize(&mut self, w: u32, h: u32) {
        if w * h == 0 {
            return;
        }
        self.config.width = w;
        self.config.height = h;
        self.surface.configure(&self.device, &self.config);
    }
    pub fn draw(&self, world: &World, game: Option<&game::Game>, params: [f32; 12]) -> bool {
        let frame = match self.surface.get_current_texture() {
            Ok(f) => f,
            Err(SurfaceError::OutOfMemory) => panic!("GPU memory exhausted"),
            Err(_) => {
                self.surface.configure(&self.device, &self.config);
                return false;
            }
        };
        self.queue
            .write_buffer(&self.particles, 0, &world.particles());
        let pixels = world.pixels();
        if let Some(g) = game {
            let rig = g.skeleton();
            let bytes: Vec<u8> = rig
                .as_flattened()
                .iter()
                .flat_map(|f| f.to_ne_bytes())
                .collect();
            self.queue.write_buffer(&self.params, 48, &bytes);
        }
        self.queue.write_texture(
            self.texture.as_image_copy(),
            &pixels,
            ImageDataLayout {
                offset: 0,
                bytes_per_row: Some(W as _),
                rows_per_image: None,
            },
            self.texture.size(),
        );
        self.queue.write_buffer(
            &self.params,
            0,
            &params.map(f32::to_ne_bytes).as_flattened()[..],
        );
        let view = frame.texture.create_view(&Default::default());
        let mut encoder = self.device.create_command_encoder(&Default::default());
        {
            let mut pass = encoder.begin_render_pass(&RenderPassDescriptor {
                label: None,
                color_attachments: &[Some(RenderPassColorAttachment {
                    view: &view,
                    resolve_target: None,
                    ops: Operations {
                        load: LoadOp::Clear(Color::BLACK),
                        store: StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                occlusion_query_set: None,
                timestamp_writes: None,
            });
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &self.group, &[]);
            pass.draw(0..3, 0..1);
        }

        let buf = self.device.create_buffer(&BufferDescriptor {
            label: None,
            size: 1024 * 576 * 4,
            usage: BufferUsages::MAP_READ | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        encoder.copy_texture_to_buffer(
            frame.texture.as_image_copy(),
            ImageCopyBuffer {
                buffer: &buf,
                layout: ImageDataLayout {
                    offset: 0,
                    bytes_per_row: Some(4096),
                    rows_per_image: None,
                },
            },
            frame.texture.size(),
        );
        self.queue.submit([encoder.finish()]);
        buf.slice(..).map_async(MapMode::Read, |r| r.unwrap());
        self.device.poll(Maintain::Wait);
        std::fs::write(".local/check.bgra", &buf.slice(..).get_mapped_range()).unwrap();

        frame.present();
        true
    }
}

mod world {
    pub const W: usize = 1024;
    pub const H: usize = 576;
    const C: usize = 64;
    const COLS: usize = W / C;
    const N: usize = COLS * (H / C);
    pub const AIR: u8 = 0;
    pub const EARTH: u8 = 1;
    pub const SAND: u8 = 2;
    pub const WATER: u8 = 3;

    mod fluid {
        use super::*;

        // Distances are measured in terrain cells. One time unit is 1/120 s.
        const R: f32 = 10.;
        const STRIDE: usize = 105;
        const BINS: usize = STRIDE * 60;
        const NONE: usize = usize::MAX;
        #[derive(Clone, Copy, Default)]
        struct Particle {
            x: f32,
            y: f32,
            vx: f32,
            vy: f32,
        }
        impl Particle {
            fn bin(self) -> usize {
                (self.y * 0.1) as usize * STRIDE + (self.x * 0.1) as usize + STRIDE + 1
            }
        }
        struct Pair {
            a: usize,
            b: usize,
            nx: f32,
            ny: f32,
            q: f32,
        }
        #[derive(Default)]
        pub(super) struct Fluid {
            currents: Vec<[f32; 3]>,
            centers: Vec<u32>,
            p: Vec<Particle>,
            pairs: Vec<Pair>,
            next: Vec<usize>,
            heads: Vec<usize>,
            predicted: Vec<Particle>,
            density: Vec<[f32; 2]>,
            force: Vec<[f32; 2]>,
            normals: Vec<[f32; 2]>,
            pub erosion: Vec<(usize, i8, f32)>,
        }
        impl Fluid {
            pub fn new() -> Self {
                Self {
                    currents: vec![[0.; 3]; W * H / 16],
                    centers: vec![u32::MAX; W * H],
                    heads: vec![NONE; BINS],
                    ..Self::default()
                }
            }
            pub fn len(&self) -> usize {
                self.p.len()
            }
            pub fn seed(&mut self, mask: &[bool]) {
                for y in (2..H).step_by(5) {
                    for x in (2..W).step_by(5) {
                        if mask[y * W + x] {
                            self.p.push(Particle {
                                x: x as f32 + 0.5,
                                y: y as f32 + 0.5,
                                ..Particle::default()
                            })
                        }
                    }
                }
            }
            pub fn brush(&mut self, x: i32, y: i32, r: i32, m: u8, cells: &[u8]) {
                if m == AIR {
                    self.p.retain(|p| {
                        (p.x - x as f32).powi(2) + (p.y - y as f32).powi(2) > (r * r) as f32
                    });
                    return;
                }
                // Sample the brush at rest spacing and keep repeated strokes bounded.
                let mut occupied = vec![false; W.div_ceil(5) * H.div_ceil(5)];
                let bin = |x: usize, y: usize| y / 5 * W.div_ceil(5) + x / 5;
                for p in &self.p {
                    occupied[bin(p.x as usize, p.y as usize)] = true
                }
                for j in -r / 5..=r / 5 {
                    for i in -r / 5..=r / 5 {
                        let px = (x + i * 5) as usize;
                        let py = (y + j * 5) as usize;
                        if self.len() >= 30000 {
                            return;
                        }
                        if px >= W
                            || py >= H
                            || 25 * (i * i + j * j) > r * r
                            || occupied[bin(px, py)]
                            || cells[py * W + px] != AIR
                        {
                            continue;
                        }
                        self.p.push(Particle {
                            x: px as f32 + 0.5,
                            y: py as f32 + 0.5,
                            ..Particle::default()
                        })
                    }
                }
            }
            // This mask is only a contact sensor for sand, never water storage.
            pub fn contacts(&self, mask: &mut [bool]) {
                mask.fill(false);
                for p in &self.p {
                    let x = p.x as usize;
                    let y = p.y as usize;
                    for row in y.saturating_sub(2)..=(y + 2).min(H - 1) {
                        mask[row * W + x.saturating_sub(2)..=row * W + (x + 2).min(W - 1)]
                            .fill(true)
                    }
                }
            }
            // Prefix offsets followed by packed float4 records for the fragment shader.
            pub fn gpu_data(&self) -> Vec<u8> {
                let mut start = vec![0usize; BINS + 1];
                for p in &self.p {
                    start[p.bin() + 1] += 1
                }
                for i in 1..=BINS {
                    start[i] += start[i - 1]
                }
                let mut bytes = Vec::with_capacity((BINS + 1) * 4 + self.len() * 16);
                for &n in &start {
                    bytes.extend_from_slice(&(n as u32).to_ne_bytes())
                }
                let base = bytes.len();
                bytes.resize(base + self.len() * 16, 0);
                for p in &self.p {
                    let slot = &mut start[p.bin()];
                    let at = base + 16 * *slot;
                    *slot += 1;
                    bytes[at..at + 16].copy_from_slice(
                        [p.x, p.y, p.vx, p.vy].map(f32::to_ne_bytes).as_flattened(),
                    );
                }
                bytes
            }
            // A grain entering a particle centre displaces that parcel into the
            // vacated cell. Preserve the fractional position, even in a moving pile.
            pub fn displace(&mut self, from: usize, to: usize) {
                let mut k = self.centers[from] as usize;
                if k == u32::MAX as usize {
                    return;
                }
                self.centers.swap(from, to);
                while k != u32::MAX as usize {
                    let p = &mut self.p[k];
                    p.x = (to % W) as f32 + p.x.fract().min(0.9999);
                    p.y = (to / W) as f32 + p.y.fract().min(0.9999);
                    p.vx = 0.90 * p.vx + 0.08 * ((from % W) as f32 - (to % W) as f32);
                    p.vy = 0.90 * p.vy + 0.08 * ((from / W) as f32 - (to / W) as f32);
                    k = self.next[k];
                }
            }
            pub fn advance(&mut self, cells: &[u8]) {
                // A rigid fragment can enter water between SPH steps. Displace
                // covered centres to the closest exposed face before integration.
                for p in &mut self.p {
                    let x = p.x as usize;
                    let y = p.y as usize;
                    if cells[y * W + x] == AIR {
                        continue;
                    }
                    'search: for r in 1..=64usize {
                        for (a, b) in [
                            (x, y.wrapping_sub(r)),
                            (x + r, y),
                            (x.wrapping_sub(r), y),
                            (x, y + r),
                        ] {
                            if a < W && b < H && cells[b * W + a] == AIR {
                                p.x = a as f32 + 0.5;
                                p.y = b as f32 + 0.5;
                                p.vx += 0.15 * (a as f32 - x as f32).signum();
                                p.vy += 0.15 * (b as f32 - y as f32).signum();
                                break 'search;
                            }
                        }
                    }
                }
                self.erosion.clear();
                for _ in 0..2 {
                    self.neighbours();
                    self.forces();
                    for (p, rho) in self.p.iter_mut().zip(&self.density) {
                        Self::integrate(p, cells, &mut self.erosion, (rho[0] - 2.4).max(0.))
                    }
                }
                self.currents.fill([0.; 3]);
                self.centers.fill(u32::MAX);
                for (k, p) in self.p.iter().enumerate() {
                    let i = p.y as usize * W + p.x as usize;
                    let bin = &mut self.currents[(i / W / 4) * (W / 4) + (i % W) / 4];
                    bin[0] += p.vx;
                    bin[1] += p.vy;
                    bin[2] += 1.;
                    self.next[k] = self.centers[i] as usize;
                    self.centers[i] = k as u32;
                }
            }
            // Local average sampled only by mobile sediment. It does not feed
            // back into water-water pressure or surface tension.
            pub fn current(&self, x: usize, y: usize) -> (f32, f32) {
                let mut sum = [0.; 3];
                for row in (y / 4).saturating_sub(1)..=(y / 4 + 1).min(H / 4 - 1) {
                    for col in (x / 4).saturating_sub(1)..=(x / 4 + 1).min(W / 4 - 1) {
                        let v = self.currents[row * (W / 4) + col];
                        let weight = if row == y / 4 && col == x / 4 { 3. } else { 1. };
                        for k in 0..3 {
                            sum[k] += v[k] * weight
                        }
                    }
                }
                (sum[0] / sum[2].max(1.), sum[1] / sum[2].max(1.))
            }
            fn neighbours(&mut self) {
                self.pairs.clear();
                self.heads.fill(NONE);
                self.next.resize(self.p.len(), NONE);
                self.predicted.clear();
                self.density.clear();
                self.density.resize(self.p.len(), [1., 1.]);
                for (a, p) in self.p.iter_mut().enumerate() {
                    p.vy += 0.052;
                    let pred = Particle {
                        x: (p.x + p.vx * 0.65).clamp(0., W as f32 - 0.01),
                        y: (p.y + p.vy * 0.65).clamp(0., H as f32 - 0.01),
                        ..*p
                    };
                    self.predicted.push(pred);
                    let k = pred.bin();
                    for row in [k - STRIDE, k, k + STRIDE] {
                        for &first in &self.heads[row - 1..=row + 1] {
                            let mut b = first;
                            while b != NONE {
                                let other = self.predicted[b];
                                let dx = pred.x - other.x;
                                let dy = pred.y - other.y;
                                let rr = dx * dx + dy * dy;
                                if rr < R * R {
                                    let dist = rr.sqrt();
                                    let q = 1. - dist / R;
                                    for idx in [a, b] {
                                        self.density[idx][0] += q * q;
                                        self.density[idx][1] += q * q * q;
                                    }
                                    let (nx, ny) = if dist > 0.0001 {
                                        (dx / dist, dy / dist)
                                    } else {
                                        (1., 0.)
                                    };
                                    self.pairs.push(Pair { a, b, nx, ny, q })
                                }
                                b = self.next[b];
                            }
                        }
                    }
                    self.next[a] = self.heads[k];
                    self.heads[k] = a;
                }
            }
            // Symmetric SPH impulses. Kernel normalization is absorbed into stiffness.
            fn forces(&mut self) {
                // Estimate the free surface normal from the colour-field gradient.
                // Opposite neighbours cancel in the interior of the fluid.
                self.normals.clear();
                self.normals.resize(self.len(), [0.; 2]);
                for &Pair { a, b, nx, ny, q } in &self.pairs {
                    let w = q * q * (1. - q) * 4.;
                    self.normals[a][0] += nx * w;
                    self.normals[a][1] += ny * w;
                    self.normals[b][0] -= nx * w;
                    self.normals[b][1] -= ny * w;
                }
                self.force.clear();
                self.force.resize(self.len(), [0.; 2]);
                for &Pair { a, b, nx, ny, q } in &self.pairs {
                    let [ra, na] = self.density[a];
                    let [rb, nb] = self.density[b];
                    let pressure = ((ra + rb) * 0.5 - 2.40).max(-0.025);
                    // Finite-range cohesion and a curvature term smooth the interface.
                    // Apply equal and opposite impulses, including at the edge of a drop.
                    let surface = (3.2 - 0.5 * (ra + rb)).clamp(0., 1.);
                    let cohesion = surface * 0.072 * q * (1. - q).powi(2);
                    let curvature = 0.018 * q * surface;
                    let [ax, ay] = self.normals[a];
                    let [bx, by] = self.normals[b];
                    let impulse = q
                        * (pressure * (3.6 + 0.6 * pressure.max(0.)) + 0.20 * (na + nb) * q)
                        / (ra * rb);
                    let visc = 0.075 * (q * (2. - q)).powi(3);
                    let dx = nx * (impulse - cohesion) - curvature * (ax - bx)
                        + (self.p[b].vx - self.p[a].vx) * visc;
                    let dy = ny * (impulse - cohesion) - curvature * (ay - by)
                        + (self.p[b].vy - self.p[a].vy) * visc;
                    self.force[a][0] += dx;
                    self.force[a][1] += dy;
                    self.force[b][0] -= dx;
                    self.force[b][1] -= dy;
                }
                for (p, [fx, fy]) in self.p.iter_mut().zip(&self.force) {
                    p.vx = ((p.vx + fx) * 0.999).clamp(-5., 5.);
                    p.vy = ((p.vy + fy) * 0.999).clamp(-5., 5.);
                }
            }
            fn integrate(
                p: &mut Particle,
                cells: &[u8],
                erosion: &mut Vec<(usize, i8, f32)>,
                pressure: f32,
            ) {
                // Tangential entrainment reaches the bed within one particle radius,
                // even if the particle centre never collides with a sand cell.
                let speed = p.vx.abs();
                if speed > 0.40 {
                    let x = p.x as usize;
                    let y = p.y as usize;
                    let reach = (speed * 1.35).floor().min(4.) as i32;
                    let mut lifted = 0;
                    for offset in -reach..=reach {
                        let col = (x as i32 + offset) as usize;
                        if col >= W {
                            continue;
                        }
                        // Do not transmit drag through a divider between channels.
                        if (x.min(col)..=x.max(col)).any(|k| cells[y * W + k] != AIR) {
                            continue;
                        }
                        for row in y + 1..=(y + 3).min(H - 1) {
                            let i = row * W + col;
                            if cells[i] == AIR {
                                continue;
                            }
                            if loose(cells[i]) {
                                let shear = 0.82 * speed / (1. + 0.29 * offset.abs() as f32);
                                erosion.push((i, p.vx.signum() as i8, shear));
                                lifted += 1;
                            }
                            break;
                        }
                    }
                    p.vx *= 1. - 0.032 * lifted as f32;
                }
                // Sweep in sub-cell increments so even a thin wall catches the jet.
                let n = (p.vx.abs().max(p.vy.abs()) * 1.4).ceil().max(1.) as usize;
                for _ in 0..n {
                    for horizontal in [true, false] {
                        let (v, pos, limit) = if horizontal {
                            (p.vx, p.x, W)
                        } else {
                            (p.vy, p.y, H)
                        };
                        let next = pos + v / n as f32;
                        let mut hit = next < 0.5 || next >= limit as f32 - 0.5;
                        if !hit {
                            let (x, y) = if horizontal { (next, p.y) } else { (p.x, next) };
                            let i = y as usize * W + x as usize;
                            hit = cells[i] != AIR;
                            if hit && loose(cells[i]) {
                                // Normal impact and tangential drag both transmit impulse.
                                // Static pressure can load a bank but cannot scour a flat bed.
                                let shear = if horizontal {
                                    v.abs() + 0.24 * pressure
                                } else {
                                    p.vx.abs() * 0.7 + v.abs() * 0.32
                                };
                                if shear > 0.20 {
                                    let dir = if p.vx.abs() > 0.04 {
                                        p.vx.signum() as i8
                                    } else if p.x.fract() < 0.5 {
                                        -1
                                    } else {
                                        1
                                    };
                                    erosion.push((i, dir, shear * 1.65));
                                    p.vx *= 0.84;
                                    p.vy *= 0.90;
                                }
                            }
                        }
                        if horizontal {
                            if hit {
                                p.vx *= -0.24
                            } else {
                                p.x = next
                            }
                        } else if hit {
                            p.vy *= -0.24;
                            p.vx *= 0.987
                        } else {
                            p.y = next
                        }
                    }
                }
            }
        }

        #[cfg(test)]
        mod tests {
            use super::*;
            #[test]
            fn dam() {
                let mut w = World::dam();
                let initial = w.count();
                let downstream = |w: &World| w.fluid.p.iter().filter(|p| p.x > 530.).count();
                let old = downstream(&w);
                for _ in 0..300 {
                    w.step()
                }
                let stuck = w
                    .fluid
                    .p
                    .iter()
                    .filter(|p| w.cells[p.y as usize * W + p.x as usize] != AIR)
                    .count();
                println!("dam: {} -> {}, trapped {}", old, downstream(&w), stuck);
                assert_eq!(stuck, 0);
                assert_eq!(initial, w.count());
                assert!(downstream(&w) > old + 100);
            }
            #[test]
            fn demo_conserves_material() {
                let mut w = World::demo();
                let initial = w.count();
                for _ in 0..600 {
                    w.step()
                }
                let stuck = w
                    .fluid
                    .p
                    .iter()
                    .filter(|p| w.cells[p.y as usize * W + p.x as usize] != AIR)
                    .count();
                println!(
                    "demo trapped {}, max density {:?}",
                    stuck,
                    w.fluid.density.iter().map(|r| r[0]).fold(0f32, f32::max)
                );
                assert_eq!(stuck, 0);
                assert_eq!(initial, w.count());
                assert!(w
                    .fluid
                    .p
                    .iter()
                    .all(|p| (0.0..W as f32).contains(&p.x) && (0.0..H as f32).contains(&p.y)));
            }
            #[test]
            fn thin_wall() {
                let mut w = World::empty();
                for y in 0..H {
                    w.cells[y * W + 60] = EARTH
                }
                w.fluid.p.push(Particle {
                    x: 58.8,
                    y: 50.,
                    vx: 5.,
                    vy: 0.,
                });
                for _ in 0..120 {
                    w.step();
                    assert!(w.fluid.p[0].x < 60.)
                }
            }
            #[test]
            fn pressure_separates_pair() {
                let mut w = World::empty();
                for x in [50., 51.] {
                    w.fluid.p.push(Particle {
                        x,
                        y: 50.,
                        ..Particle::default()
                    })
                }
                w.step();
                assert!(w.fluid.p[0].vx < 0. && w.fluid.p[1].vx > 0.);
            }
            #[test]
            fn brush_and_erase() {
                let mut w = World::empty();
                w.paint(60, 60, 10, WATER);
                let n = w.fluid.len();
                assert!(n > 1);
                w.paint(60, 60, 10, WATER);
                assert_eq!(n, w.fluid.len());
                w.paint(60, 60, 11, AIR);
                assert_eq!(w.fluid.len(), 0);
            }

            #[test]
            fn shear_lifts_sand_and_slows_the_stream() {
                for speed in [0., 2.] {
                    let mut w = World::empty();
                    w.cells[50 * W..51 * W].fill(SAND);
                    w.cells[51 * W..52 * W].fill(EARTH);
                    w.wet[50 * W..51 * W].fill(180);
                    w.fluid.p.push(Particle {
                        x: 60.1,
                        y: 49.95,
                        vx: speed,
                        vy: 0.1,
                    });
                    let before = w.count();
                    w.step();
                    assert_eq!(w.cells[49 * W..50 * W].contains(&SAND), speed > 0.);
                    if speed > 0. {
                        assert!(w.fluid.p[0].vx < speed * 0.9)
                    }
                    assert_eq!(before, w.count());
                }
            }
            #[test]
            fn sinking_grain_displaces_water() {
                let mut w = World::empty();
                w.paint(50, 49, 0, SAND);
                w.fluid.p.push(Particle {
                    x: 50.5,
                    y: 50.2,
                    ..Particle::default()
                });
                w.step();
                assert_eq!(w.cells[50 * W + 50], SAND);
                assert!(w.fluid.p[0].y < 50.);
            }
            #[test]
            fn wet_pillar_slumps() {
                let mut w = World::empty();
                w.cells[90 * W..91 * W].fill(EARTH);
                for y in 40..90 {
                    w.cells[y * W + 90] = SAND;
                    w.wet[y * W + 90] = 180;
                }
                for _ in 0..90 {
                    w.step()
                }
                assert!(w.cells[40 * W..70 * W].iter().all(|&m| m == AIR));
                assert_eq!(w.count()[2], 50);
            }
            #[test]
            fn vessels_exchange_water_below_partition() {
                let mut w = World::empty();
                for y in 10..100 {
                    for x in 40..160 {
                        let i = y * W + x;
                        if x == 40 || x == 159 || y == 99 || ((94..105).contains(&x) && y < 79) {
                            w.cells[i] = EARTH
                        } else if y >= if x < 94 { 30 } else { 80 } {
                            w.water[i] = true
                        }
                    }
                }
                w.seed_water();
                let right = |w: &World| w.fluid.p.iter().filter(|p| p.x > 104.).count();
                let old = right(&w);
                for _ in 0..240 {
                    w.step()
                }
                println!("right {} -> {} of {}", old, right(&w), w.fluid.len());
                assert!(right(&w) > old + 20);
            }

            #[test]
            fn surface_cohesion_without_center_drift() {
                let mut w = World::empty();
                for x in [40., 48.] {
                    w.fluid.p.push(Particle {
                        x,
                        y: 40.,
                        ..Particle::default()
                    });
                }
                w.step();
                let p = &w.fluid.p;
                assert!(p[0].vx > 0. && p[1].vx < 0.);
                assert!((p[0].vx + p[1].vx).abs() < 0.0001);
            }

            #[test]
            fn current_pulls_bed_without_direct_collision() {
                for dir in [-1., 1.] {
                    let mut w = World::empty();
                    w.cells[50 * W..51 * W].fill(EARTH);
                    w.cells[50 * W + 60] = SAND;
                    w.cells[51 * W..52 * W].fill(EARTH);
                    w.fluid.p.push(Particle {
                        x: 60.1,
                        y: 47.2,
                        vx: dir * 1.4,
                        vy: 0.,
                    });
                    w.step();
                    assert_eq!(w.cells[49 * W + 60], SAND);
                    assert_eq!(w.flow[49 * W + 60].signum(), dir as i8);
                    w.step();
                    assert_eq!(
                        w.cells[(49 * W + 60) as usize + 1 - if dir < 0. { 2 } else { 0 }],
                        SAND
                    );
                }
            }
            #[test]
            fn jet_pushes_supported_bank() {
                let mut w = World::empty();
                w.cells[50 * W..51 * W].fill(EARTH);
                for y in 43..50 {
                    w.cells[y * W + 60..y * W + 66].fill(SAND)
                }
                w.fluid.p.push(Particle {
                    x: 59.2,
                    y: 47.4,
                    vx: 2.5,
                    vy: 0.,
                });
                let count = w.count();
                w.step();
                assert_eq!(w.cells[47 * W + 66], SAND);
                assert_eq!(w.count(), count);
            }

            #[test]
            fn faster_flow_lifts_more_grains() {
                let lifted = [0.55, 1.6, 3.8].map(|vx| {
                    let mut w = World::empty();
                    w.cells[50 * W..51 * W].fill(SAND);
                    w.cells[51 * W..52 * W].fill(EARTH);
                    w.wet[50 * W..51 * W].fill(180);
                    w.fluid.p.push(Particle {
                        x: 100.5,
                        y: 47.2,
                        vx,
                        vy: 0.,
                    });
                    let before = w.count();
                    w.step();
                    assert_eq!(before, w.count());
                    w.cells[..50 * W].iter().filter(|&&m| m == SAND).count()
                });
                println!("lifted grains: {lifted:?}");
                assert!(lifted[0] > 0 && lifted[0] < lifted[1] && lifted[1] < lifted[2]);
            }
        }

        #[cfg(test)]
        mod settling {
            use super::*;
            #[test]
            #[ignore = "long-running settling diagnostic"]
            fn measure() {
                for mut w in [World::dam(), World::demo()] {
                    for k in 1..=1200 {
                        w.step();
                        if k % 240 == 0 {
                            let mut speeds = w
                                .fluid
                                .p
                                .iter()
                                .map(|p| p.vx.hypot(p.vy))
                                .collect::<Vec<_>>();
                            speeds.sort_by(f32::total_cmp);
                            println!(
                        "{}: p50 {:.3} p95 {:.3} p99 {:.3} max {:.3} moving sand {} chunks {}",
                        k,
                        speeds[speeds.len() / 2],
                        speeds[speeds.len() * 95 / 100],
                        speeds[speeds.len() * 99 / 100],
                        speeds.last().unwrap(),
                        w.flow.iter().filter(|&&s| s != 0).count(),
                        w.awake()
                    );
                        }
                    }
                }
            }
        }
    }
    pub mod game {
        use super::*;
        use crate::humanoid::*;
        const DENSITY: [usize; 4] = [1, 1, 2, 3];
        const LIFT: usize = 160;
        const DRAG: usize = 220;
        const WATER_DENSITY: f32 = 1.;
        const PW: i32 = 8;
        const PH: i32 = 24;
        const REACH: i32 = 54;
        pub const NAMES: [&str; 4] = ["Земля", "Песок", "Камень", "Медь"];
        #[derive(Default)]
        pub struct Pack {
            pub units: [usize; 4],
        }
        impl Pack {
            pub fn volume(&self) -> usize {
                self.units.iter().sum()
            }
            pub fn mass(&self) -> usize {
                self.volume() + self.units[2] + 2 * self.units[3]
            }
            pub fn load(&self) -> f32 {
                (self.volume() as f32 / 1000.).max(self.mass() as f32 / 1500.)
            }
            fn add(&mut self, m: usize, n: usize) -> bool {
                if self.volume() + n > 1000 || self.mass() + n * DENSITY[m] > 1500 {
                    return false;
                }
                self.units[m] += n;
                true
            }
        }
        mod fragments {
            use super::*;

            #[derive(Clone, Copy)]
            struct Cell {
                x: i32,
                y: i32,
                m: u8,
                tone: u8,
            }
            fn fixed(m: u8) -> bool {
                matches!(m, EARTH | STONE | COPPER)
            }
            fn density(m: u8) -> usize {
                match m {
                    STONE => 2,
                    COPPER => 3,
                    _ => 1,
                }
            }
            fn tag(m: u8) -> u8 {
                match m {
                    STONE => BLOCK,
                    COPPER => ORE_BLOCK,
                    _ => EARTH_BLOCK,
                }
            }
            pub(super) struct Piece {
                pub x: i32,
                pub y: i32,
                pub width: i32,
                pub height: i32,
                shape: Vec<Cell>,
                mass: usize,
                vertical: f32,
                remainder: f32,
                fall: i32,
                asleep: bool,
            }
            impl Piece {
                fn from(mut shape: Vec<Cell>) -> Self {
                    let x = shape.iter().map(|c| c.x).min().unwrap();
                    let y = shape.iter().map(|c| c.y).min().unwrap();
                    let mut width = 0;
                    let mut height = 0;
                    let mut mass = 0;
                    for c in &mut shape {
                        c.x -= x;
                        c.y -= y;
                        width = width.max(c.x + 1);
                        height = height.max(c.y + 1);
                        mass += density(c.m);
                    }
                    Self {
                        x,
                        y,
                        width,
                        height,
                        shape,
                        mass,
                        vertical: 0.,
                        remainder: 0.,
                        fall: 0,
                        asleep: false,
                    }
                }
                pub fn center(&self) -> (i32, i32) {
                    (self.x + self.width / 2, self.y + self.height / 2)
                }
                pub fn volume(&self) -> usize {
                    self.shape.len()
                }
                pub fn mass(&self) -> usize {
                    self.mass
                }
                pub fn contains(&self, x: i32, y: i32) -> bool {
                    self.shape
                        .iter()
                        .any(|c| c.x + self.x == x && c.y + self.y == y)
                }
                pub fn submerged(&self, w: &World) -> f32 {
                    let mut wet = 0;
                    let mut exposed = 0;
                    for c in &self.shape {
                        let x = c.x + self.x;
                        let y = c.y + self.y;
                        for (a, b) in [(x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)] {
                            if inside(a, b) && w.cells[idx(a, b)] == AIR {
                                exposed += 1;
                                wet += w.water[idx(a, b)] as usize;
                            }
                        }
                    }
                    wet as f32 / exposed.max(1) as f32
                }
                pub fn apparent(&self, wet: f32) -> f32 {
                    self.mass as f32 - WATER_DENSITY * self.volume() as f32 * wet
                }
                fn mark(&self, w: &mut World, on: bool) {
                    for c in &self.shape {
                        let x = self.x + c.x;
                        let y = self.y + c.y;
                        w.set(x, y, if on { tag(c.m) } else { AIR });
                        if on {
                            w.tone[idx(x, y)] = c.tone;
                        }
                    }
                }
                // Move the same contour by one step. Never pass through a wall or actor.
                fn shift(&mut self, w: &mut World, dx: i32, dy: i32) -> bool {
                    self.mark(w, false);
                    let ok = self.shape.iter().all(|c| {
                        let x = self.x + c.x + dx;
                        let y = self.y + c.y + dy;
                        inside(x, y)
                            && w.cells[idx(x, y)] == AIR
                            && !w.occupied(x as usize, y as usize)
                    });
                    if ok {
                        self.x += dx;
                        self.y += dy;
                        self.asleep = false
                    }
                    self.mark(w, true);
                    ok
                }
            }
            // Connected components of a cut-out patch. Never weld disjoint islands.
            fn groups(cells: Vec<Cell>) -> Vec<Vec<Cell>> {
                let mut map: std::collections::HashMap<_, _> =
                    cells.iter().map(|c| ((c.x, c.y), *c)).collect();
                let mut result = Vec::new();
                for cell in cells {
                    if map.remove(&(cell.x, cell.y)).is_none() {
                        continue;
                    }
                    let mut part = vec![cell];
                    let mut k = 0;
                    while k < part.len() {
                        let Cell { x, y, .. } = part[k];
                        k += 1;
                        for key in [(x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)] {
                            if let Some(c) = map.remove(&key) {
                                part.push(c)
                            }
                        }
                    }
                    result.push(part)
                }
                result
            }
            impl Game {
                fn detach(&mut self, w: &mut World, cells: Vec<Cell>) {
                    if cells.is_empty() {
                        return;
                    }
                    let p = Piece::from(cells);
                    p.mark(w, true);
                    self.pieces.push(p)
                }
                // Search from freshly exposed edges. A component touching the world
                // border is anchored. Floating test platforms keep their largest remnant.
                pub fn supports(&mut self, w: &mut World, x: i32, y: i32, r: i32, editor: bool) {
                    let mut seen = vec![false; W * H];
                    let mut parts = Vec::new();
                    let mut anchored = false;
                    for j in y - r..=y + r {
                        for i in x - r..=x + r {
                            if !inside(i, j)
                                || !fixed(w.cells[idx(i, j)])
                                || std::mem::replace(&mut seen[idx(i, j)], true)
                            {
                                continue;
                            }
                            let mut stack = vec![(i, j)];
                            let mut patch = Vec::new();
                            let mut grounded = false;
                            while let Some((a, b)) = stack.pop() {
                                let k = idx(a, b);
                                patch.push(Cell {
                                    x: a,
                                    y: b,
                                    m: w.cells[k],
                                    tone: w.tone[k],
                                });
                                if a == 0 || a == W as i32 - 1 || b == H as i32 - 1 || b == 0 {
                                    grounded = true;
                                }
                                for (u, v) in [(a - 1, b), (a + 1, b), (a, b - 1), (a, b + 1)] {
                                    if inside(u, v)
                                        && fixed(w.cells[idx(u, v)])
                                        && !std::mem::replace(&mut seen[idx(u, v)], true)
                                    {
                                        stack.push((u, v))
                                    }
                                }
                            }
                            if grounded {
                                anchored = true
                            } else {
                                parts.push(patch)
                            }
                        }
                    }
                    if editor && !anchored && !parts.is_empty() {
                        let k = parts
                            .iter()
                            .enumerate()
                            .max_by_key(|(_, p)| p.len())
                            .unwrap()
                            .0;
                        parts.swap_remove(k);
                    }
                    for part in parts {
                        self.detach(w, part)
                    }
                }
                pub fn cut(&mut self, w: &mut World, x: i32, y: i32, r: i32, editor: bool) {
                    if !inside(x, y) {
                        return;
                    }
                    if let Some(k) = self.pieces.iter().position(|p| p.contains(x, y)) {
                        let p = self.pieces.swap_remove(k);
                        p.mark(w, false);
                        let mut quarters: [Vec<Cell>; 4] = Default::default();
                        for mut c in p.shape {
                            let part = usize::from(c.x >= p.width / 2)
                                + 2 * usize::from(c.y >= p.height / 2);
                            c.x += p.x;
                            c.y += p.y;
                            if p.mass > 0 && p.width <= 2 && p.height <= 2 {
                                w.set(
                                    c.x,
                                    c.y,
                                    match c.m {
                                        STONE => GRAVEL,
                                        COPPER => ORE_DUST,
                                        _ => SOIL,
                                    },
                                )
                            } else {
                                quarters[part].push(c)
                            }
                        }
                        for q in quarters {
                            for group in groups(q) {
                                self.detach(w, group)
                            }
                        }
                        return;
                    }
                    if !fixed(w.cells[idx(x, y)]) {
                        return;
                    }
                    // Extend the cut to a nearby free face. A circular undercut alone
                    // leaves lips above and below the fragment that lock it in place.
                    let open = |dx: i32, dy: i32| {
                        (1..=r + 1)
                            .find(|&d| {
                                let (u, v) = (x + dx * d, y + dy * d);
                                inside(u, v) && w.cells[idx(u, v)] == AIR
                            })
                            .unwrap_or(0)
                    };
                    let left = open(-1, 0);
                    let right = open(1, 0);
                    let above = open(0, -1);
                    let below = open(0, 1);
                    let mut patch = Vec::new();
                    for j in y - r..=y + r {
                        for i in x - r..=x + r {
                            if !inside(i, j) {
                                continue;
                            }
                            let k = idx(i, j);
                            let dx = if (x - left..=x + right).contains(&i) {
                                0
                            } else {
                                i - x
                            };
                            let dy = if (y - above..=y + below).contains(&j) {
                                0
                            } else {
                                j - y
                            };
                            if fixed(w.cells[k]) && dx * dx + dy * dy <= r * r {
                                patch.push(Cell {
                                    x: i,
                                    y: j,
                                    m: w.cells[k],
                                    tone: w.tone[k],
                                });
                            }
                        }
                    }
                    for part in groups(patch) {
                        if part.iter().any(|c| c.x == x && c.y == y) {
                            self.detach(w, part);
                            break;
                        }
                    }
                    self.supports(w, x, y, r + 1, editor);
                }
                pub(super) fn take(&mut self, w: &World, x: i32, y: i32) {
                    if self.held.take().is_some() || self.dragging.take().is_some() {
                        self.message = "";
                        return;
                    }
                    let Some(k) = self.pieces.iter().position(|p| p.contains(x, y)) else {
                        self.message = "Наведи на отколотый фрагмент";
                        return;
                    };
                    let p = &self.pieces[k];
                    if p.mass() <= LIFT {
                        self.held = Some(k)
                    } else if p.apparent(p.submerged(w)) <= DRAG as f32 {
                        self.dragging = Some(k)
                    } else {
                        self.message = "Слишком тяжело — расколи киркой"
                    }
                }
                pub(super) fn handle(&mut self, w: &mut World, dx: i32) {
                    let Some(k) = self.held.or(self.dragging) else {
                        return;
                    };
                    let (cx, cy) = self.center();
                    let p = &mut self.pieces[k];
                    let (a, b) = p.center();
                    if (a - cx).abs() > REACH + p.width / 2 || (b - cy).abs() > REACH + p.height / 2
                    {
                        self.held = None;
                        self.dragging = None;
                        return;
                    }
                    if self.held.is_some() {
                        let tx = if a < cx {
                            self.x - p.width - 1
                        } else {
                            self.x + PW + 1
                        };
                        let ty = cy - p.height / 2 - 2;
                        for _ in 0..3 {
                            if p.y != ty {
                                p.shift(w, 0, (ty - p.y).signum());
                            }
                            if p.x != tx {
                                p.shift(w, (tx - p.x).signum(), 0);
                            }
                        }
                        p.vertical = 0.;
                        p.fall = 0;
                        p.remainder = 0.;
                    } else if dx != 0 {
                        p.shift(w, dx.signum(), 0);
                    }
                }
                pub fn bodies(&mut self, w: &mut World) {
                    for (k, p) in self.pieces.iter_mut().enumerate() {
                        if self.held == Some(k) {
                            continue;
                        }
                        if p.asleep
                            && !p.shape.iter().any(|c| {
                                w.active[(p.y + c.y) as usize / C * COLS + (p.x + c.x) as usize / C]
                            })
                        {
                            continue;
                        }
                        let wet = p.submerged(w);
                        let acceleration = 0.22 * p.apparent(wet) / p.mass() as f32;
                        p.vertical =
                            ((p.vertical + acceleration) * (1. - wet * 0.24)).clamp(-1., 1.);
                        p.remainder += p.vertical;
                        let dy = p.remainder.trunc() as i32;
                        if dy == 0 {
                            continue;
                        }
                        p.remainder -= dy as f32;
                        if p.shift(w, 0, dy) {
                            p.fall += dy;
                            continue;
                        }
                        if p.fall > 7
                            && p.shape
                                .iter()
                                .any(|c| w.occupied((p.x + c.x) as usize, (p.y + c.y + 1) as usize))
                        {
                            self.message = "Придавило! Освободи проход";
                        }
                        p.vertical = 0.;
                        p.remainder = 0.;
                        p.fall = 0;
                        p.asleep = true;
                    }
                }
                pub fn info(&self, w: &World, x: i32, y: i32) -> String {
                    let selected = self
                        .held
                        .or(self.dragging)
                        .map(|k| &self.pieces[k])
                        .or_else(|| self.pieces.iter().find(|p| p.contains(x, y)));
                    let Some(p) = selected else {
                        return self.message.into();
                    };
                    let wet = p.submerged(w);
                    let action = if self.held.is_some() {
                        "E отпустить"
                    } else if self.dragging.is_some() {
                        "Волоком · E отпустить"
                    } else if p.mass() <= LIFT {
                        "E поднять"
                    } else if p.apparent(wet) <= DRAG as f32 {
                        "E тащить"
                    } else {
                        "Нужна кирка"
                    };
                    format!(
                        "{} кл. · масса {} · плотность {:.2} · вес {:.0} · {}",
                        p.volume(),
                        p.mass(),
                        p.mass() as f32 / p.volume() as f32,
                        p.apparent(wet),
                        action
                    )
                }
            }
        }
        use fragments::Piece;
        fn idx(x: i32, y: i32) -> usize {
            y as usize * W + x as usize
        }
        fn inside(x: i32, y: i32) -> bool {
            (0..W as i32).contains(&x) && (0..H as i32).contains(&y)
        }
        impl World {
            fn set(&mut self, x: i32, y: i32, m: u8) {
                let i = idx(x, y);
                self.cells[i] = m;
                self.flow[i] = 0;
                self.wet[i] = 0;
                self.tone[i] = Self::shade(i, self.tick);
                self.wake(x as usize, y as usize);
            }
            fn clear_rect(&self, x: i32, y: i32, w: i32, h: i32) -> bool {
                inside(x, y)
                    && inside(x + w - 1, y + h - 1)
                    && (y..y + h).all(|j| {
                        self.cells[idx(x, j)..idx(x, j) + w as usize]
                            .iter()
                            .all(|&m| m == AIR)
                    })
            }
            pub fn quarry() -> Self {
                let mut w = Self::empty();
                for y in 0..H {
                    for x in 0..W {
                        let i = y * W + x;
                        let dx = (x as i32 - 440).abs();
                        let hill = if dx < 230 {
                            0
                        } else {
                            (14. * (x as f32 / 36.).sin()) as i32
                        };
                        let floor = 256 + hill;
                        let m = if (548..636).contains(&x) && (256..296).contains(&y) {
                            if y >= 261 {
                                w.water[i] = true;
                            }
                            AIR
                        } else if (488..528).contains(&x) && (232..288).contains(&y) {
                            if (496..520).contains(&x) && (240..264).contains(&y) {
                                COPPER
                            } else {
                                STONE
                            }
                        } else if (x as i32 - 370).abs() + (y as i32 - 255).abs() < 23 {
                            SAND
                        } else if y >= 336 {
                            STONE
                        } else if (y as i32) >= floor {
                            EARTH
                        } else {
                            AIR
                        };
                        w.cells[i] = m;
                        w.tone[i] = Self::shade(i, 0);
                    }
                }
                w.seed_water();
                w
            }
        }
        #[derive(Default)]
        pub struct Input {
            pub walk_left: bool,
            pub walk_right: bool,
            pub jump: bool,
            pub take: bool,
            pub use_tool: bool,
            pub dump: bool,
        }
        pub struct Game {
            pub motion: Motion,
            pub build: Build,
            pub outfit: Outfit,
            pub x: i32,
            pub y: i32,
            vy: f32,
            frac: f32,
            walk: f32,
            face: i32,
            pub pack: Pack,
            pub pick: bool,
            pub selected: usize,
            pieces: Vec<Piece>,
            held: Option<usize>,
            dragging: Option<usize>,
            cooldown: u8,
            stroke: Option<(i32, i32, bool, u8)>,
            pub message: &'static str,
        }
        impl Game {
            pub fn new() -> Self {
                Self {
                    motion: Motion::default(),
                    build: Build::default(),
                    outfit: Outfit::default(),
                    x: 436,
                    y: 232,
                    vy: 0.,
                    frac: 0.,
                    walk: 0.,
                    face: 1,
                    pack: Pack::default(),
                    pick: false,
                    selected: 0,
                    pieces: vec![],
                    held: None,
                    dragging: None,
                    cooldown: 0,
                    stroke: None,
                    message: "",
                }
            }
            pub fn center(&self) -> (i32, i32) {
                (self.x + PW / 2, self.y + PH / 2)
            }
            fn overlaps(&self, x: i32, y: i32, n: i32) -> bool {
                x < self.x + PW && x + n > self.x && y < self.y + PH && y + n > self.y
            }
            pub fn reachable(&self, x: i32, y: i32) -> bool {
                let (a, b) = self.center();
                inside(x, y) && (x - a).pow(2) + (y - b).pow(2) <= REACH * REACH
            }
            fn walk(&mut self, w: &World, input: &Input) {
                let dir = input.walk_right as i32 - input.walk_left as i32;
                let speed = if let Some(k) = self.dragging {
                    let p = &self.pieces[k];
                    (1. - 0.78 * p.apparent(p.submerged(w)) / DRAG as f32).clamp(0.2, 0.8)
                } else if self.pack.load() > 0.75 || self.held.is_some() {
                    0.66
                } else {
                    1.
                };
                self.walk += dir as f32 * 1.15 * speed;
                let steps = self.walk.trunc() as i32;
                self.walk -= steps as f32;
                for _ in 0..steps.abs() {
                    let x = self.x + steps.signum();
                    if let Some(h) = (0..=3).find(|&h| {
                        w.clear_rect(x, self.y - h, PW, PH)
                            && w.clear_rect(self.x, self.y - h, PW, PH)
                    }) {
                        self.x = x;
                        self.y -= h;
                    } else {
                        break;
                    }
                }
                let grounded = !w.clear_rect(self.x, self.y + 1, PW, PH);
                if input.jump && grounded && self.dragging.is_none() {
                    self.vy = -4.7 * speed;
                    self.frac = 0.
                }
                self.vy = (self.vy + 0.22).min(6.);
                self.frac += self.vy;
                let dy = self.frac.trunc() as i32;
                self.frac -= dy as f32;
                for _ in 0..dy.abs() {
                    if w.clear_rect(self.x, self.y + dy.signum(), PW, PH) {
                        self.y += dy.signum()
                    } else {
                        self.vy = 0.;
                        self.frac = 0.;
                        break;
                    }
                }
            }
            // Traverse tile boundaries from the shoulder. A ray crossing a corner
            // tests both adjoining tiles before continuing into the diagonal one.
            fn ray(&self, w: &World, x: i32, y: i32) -> Option<(i32, i32)> {
                if !inside(x, y) {
                    return None;
                }
                let (cx, _) = self.center();
                let mut a = cx + if x < cx { -2 } else { 2 };
                let mut b = self.y + 9;
                let (dx, dy) = (x - a, y - b);
                let (sx, sy) = (dx.signum(), dy.signum());
                let (mut ix, mut iy) = (0, 0);
                while a != x || b != y {
                    let d = (2 * ix + 1) * dy.abs() - (2 * iy + 1) * dx.abs();
                    if d == 0 {
                        for (u, v) in [(a + sx, b), (a, b + sy)] {
                            if w.cells[idx(u, v)] != AIR {
                                return Some((u, v));
                            }
                        }
                    }
                    if d <= 0 {
                        a += sx;
                        ix += 1
                    }
                    if d >= 0 {
                        b += sy;
                        iy += 1
                    }
                    if w.cells[idx(a, b)] != AIR {
                        return Some((a, b));
                    }
                }
                None
            }
            fn target(&self, w: &World, x: i32, y: i32, pick: bool) -> Option<(i32, i32)> {
                let (a, b) = self.ray(w, x, y)?;
                let dx = (a as f32 + 0.5 - self.center().0 as f32).abs() - 2.;
                let dy = b as f32 + 0.5 - (self.y + 9) as f32;
                (dx.hypot(dy) <= if pick { 17.4 } else { 18.1 }).then_some((a, b))
            }
            pub fn aim_valid(&self, w: &World, x: i32, y: i32) -> bool {
                self.target(w, x, y, self.pick)
                    .is_some_and(|(a, b)| (a - x).abs() <= 3 && (b - y).abs() <= 3)
            }
            fn shovel(&mut self, w: &mut World, x: i32, y: i32) {
                if !matches!(w.cells[idx(x, y)], EARTH | SOIL | SAND | GRAVEL | ORE_DUST) {
                    self.message = "Нужна кирка";
                    return;
                }
                let mut surface = vec![];
                for dy in -4..=4 {
                    for dx in -4..=4 {
                        let (a, b) = (x + dx, y + dy);
                        if dx * dx + dy * dy > 16 || !self.reachable(a, b) {
                            continue;
                        }
                        let m = match w.cells[idx(a, b)] {
                            EARTH | SOIL => 0,
                            SAND => 1,
                            GRAVEL => 2,
                            ORE_DUST => 3,
                            _ => continue,
                        };
                        if self.target(w, a, b, false) == Some((a, b)) {
                            surface.push((a, b, m))
                        }
                    }
                }
                for (a, b, m) in surface {
                    if !self.pack.add(m, 1) {
                        self.message = "Рюкзак полон";
                        return;
                    }
                    self.selected = m;
                    w.set(a, b, AIR);
                }
            }
            fn free(&self, w: &World, x: i32, y: i32, n: i32) -> bool {
                !self.overlaps(x, y, n) && w.clear_rect(x, y, n, n)
            }
            fn unload(&mut self, w: &mut World, x: i32, y: i32) {
                let m = self.selected;
                if self.pack.units[m] == 0 {
                    self.message = "Нет материала";
                    return;
                }
                for b in (y - 2..=y + 2).rev() {
                    for a in x - 3..=x + 3 {
                        if self.pack.units[m] == 0 {
                            return;
                        }
                        if self.reachable(a, b) && self.free(w, a, b, 1) {
                            w.set(a, b, [SOIL, SAND, GRAVEL, ORE_DUST][m]);
                            self.pack.units[m] -= 1;
                        }
                    }
                }
            }
            pub fn step(&mut self, w: &mut World, input: &mut Input, x: i32, y: i32) {
                let old = (self.x, self.y);
                self.walk(w, input);
                w.actor = Some((self.x, self.y));
                if old != (self.x, self.y) {
                    for dx in [0, PW - 1] {
                        for dy in [0, 23] {
                            w.wake((old.0 + dx) as usize, (old.1 + dy) as usize)
                        }
                    }
                }
                self.face = if x < self.center().0 { -1 } else { 1 };
                self.cooldown = self.cooldown.saturating_sub(1);
                if input.take {
                    self.stroke = None;
                    if self.dragging.is_some()
                        || self.held.is_some()
                        || (self.reachable(x, y)
                            && self.ray(w, x, y).is_some_and(|(a, b)| {
                                self.pieces
                                    .iter()
                                    .any(|p| p.contains(a, b) && p.contains(x, y))
                            }))
                    {
                        self.take(w, x, y)
                    } else {
                        self.message = "Фрагмент недоступен"
                    }
                } else if self.dragging.is_none() && self.held.is_none() && self.stroke.is_none() {
                    if input.dump && self.cooldown == 0 {
                        if self.reachable(x, y) && self.ray(w, x, y).is_none() {
                            self.unload(w, x, y)
                        } else {
                            self.message = "Нет свободного пути"
                        }
                        self.cooldown = 6;
                    } else if input.use_tool {
                        self.message = "";
                        self.stroke = Some((x, y, self.pick, 0))
                    }
                }
                self.motion.swing = 0.;
                if self.stroke.is_none() {
                    self.motion.contact = None;
                }
                if let Some((tx, ty, pick, age)) = self.stroke {
                    let duration = if pick { 48 } else { 36 };
                    let impact = if pick { 30 } else { 22 };
                    self.face = if tx < self.center().0 { -1 } else { 1 };
                    let target = self.target(w, tx, ty, pick);
                    let (a, b) = target.unwrap_or((tx, ty));
                    let local = Point(
                        (a as f32 + 0.5 - self.center().0 as f32) * self.face as f32,
                        b as f32 + 0.5 - self.y as f32,
                    );
                    if age <= impact {
                        self.motion.contact = Some(local);
                    }
                    self.motion.swing = age as f32 / duration as f32;
                    if age == impact {
                        if let Some((a, b)) = target {
                            if pick {
                                self.cut(w, a, b, 5, false)
                            } else {
                                self.shovel(w, a, b);
                                self.supports(w, a, b, 5, false);
                            }
                        } else {
                            self.message = "Инструмент не достаёт"
                        }
                    }
                    self.stroke = (age + 1 < duration).then_some((tx, ty, pick, age + 1));
                }
                input.take = false;
                input.jump = false;
                self.handle(w, self.x - old.0);
                self.bodies(w);
                if let Some(k) = self.dragging.or(self.held) {
                    self.face = if self.pieces[k].x < self.center().0 {
                        -1
                    } else {
                        1
                    }
                }
                let (cx, cy) = self.center();
                let m = &mut self.motion;
                m.time += 0.055;

                for side in 0..2 {
                    let tx = cx + self.face * if side == 0 { 2 } else { -2 };
                    let offset = (-2..=2)
                        .find(|&d| {
                            inside(tx, self.y + PH + d) && w.cells[idx(tx, self.y + PH + d)] != AIR
                        })
                        .unwrap_or(0);
                    m.feet[side] += (offset as f32 - m.feet[side]) * 0.55;
                }
                m.phase += (self.x - old.0) as f32 * self.face as f32 * 0.16;
                m.stride += (if self.x != old.0 { 1. } else { 0. } - m.stride) * 0.35;
                m.airborne = w.clear_rect(self.x, self.y + 1, PW, PH);
                m.aim = ((y - cy) as f32)
                    .atan2((x - cx).abs() as f32)
                    .clamp(-1.3, 1.3);
                m.load = self.pack.load();
                m.gear = if let Some(k) = self.dragging {
                    let p = &self.pieces[k];
                    Gear::Pull(Point(
                        ((p.x + p.width / 2 - cx) * self.face) as f32,
                        (p.y + p.height / 2 - self.y) as f32,
                    ))
                } else if self.held.is_some() {
                    Gear::Carry
                } else if self.stroke.map_or(self.pick, |s| s.2) {
                    Gear::Pick
                } else {
                    Gear::Shovel
                };
            }
            pub fn carrying(&self) -> bool {
                self.held.is_some()
            }
        }
        impl Game {
            pub fn skeleton(&self) -> Vec<[f32; 4]> {
                let pose = self.build.pose(&self.motion);
                let mesh = Mesh::new(&pose, &self.motion, &self.build, &self.outfit);
                let mut data = vec![[
                    self.center().0 as f32,
                    self.y as f32,
                    self.face as f32,
                    (mesh.data.len() / 2) as f32,
                ]];
                data.extend(mesh.data);
                data
            }
        }
        #[cfg(test)]
        mod tests {
            use super::*;
            fn total(w: &World, g: &Game) -> usize {
                w.cells.iter().filter(|&&m| m != AIR).count() + g.pack.volume()
            }
            #[test]
            fn pit_transport_and_dump() {
                let mut w = World::quarry();
                let mut g = Game::new();
                let before = total(&w, &g);
                let mut input = Input {
                    use_tool: true,
                    ..Default::default()
                };
                for _ in 0..22 {
                    g.step(&mut w, &mut input, 448, 256);
                    w.step();
                }
                assert_eq!(g.pack.volume(), 0);
                g.step(&mut w, &mut input, 448, 256);
                w.step();
                assert!(g.pack.volume() > 0);
                assert_eq!(w.cells[idx(448, 256)], AIR);
                let tip = g.build.pose(&g.motion).tip;
                assert!((tip.0 - 8.5).abs() < 0.01 && (tip.1 - 24.5).abs() < 0.01);
                input.use_tool = false;
                input.walk_left = true;
                for _ in 0..15 {
                    g.step(&mut w, &mut input, 400, 230);
                    w.step()
                }
                input.walk_left = false;
                input.dump = true;
                for _ in 0..60 {
                    g.step(&mut w, &mut input, 394, 225);
                    w.step()
                }
                assert_eq!(g.pack.volume(), 0);
                assert!(w.cells.contains(&SOIL));
                assert_eq!(before, total(&w, &g));
            }
            #[test]
            fn misses_when_walking_away() {
                let mut w = World::quarry();
                let mut g = Game::new();
                let mut input = Input {
                    use_tool: true,
                    ..Default::default()
                };
                g.step(&mut w, &mut input, 448, 256);
                input.use_tool = false;
                input.walk_left = true;
                for _ in 0..28 {
                    g.step(&mut w, &mut input, 448, 256)
                }
                assert_eq!(g.pack.volume(), 0);
                assert_eq!(w.cells[idx(448, 256)], EARTH);
            }
            #[test]
            fn shovel_cannot_dig_through_stone() {
                let mut w = World::quarry();
                let mut g = Game::new();
                for y in 229..256 {
                    w.set(446, y, STONE);
                    w.set(448, y, EARTH)
                }
                let mut input = Input {
                    use_tool: true,
                    ..Default::default()
                };
                for _ in 0..40 {
                    g.step(&mut w, &mut input, 448, 241)
                }
                assert_eq!(g.pack.volume(), 0);
                assert_eq!(w.cells[idx(448, 241)], EARTH);
            }
            #[test]
            fn environment_fragment() {
                let mut w = World::quarry();
                let mut g = Game::new();
                let before = total(&w, &g);
                g.cut(&mut w, 490, 244, 5, false);
                assert_eq!(g.pieces.len(), 1);
                let mass = g.pieces[0].mass();
                assert!(mass > 0 && mass <= LIFT);
                g.take(&w, 490, 244);
                assert!(g.carrying());
                for _ in 0..18 {
                    g.handle(&mut w, 0)
                }
                assert_eq!(g.pieces[0].x, g.x + PW + 1);
                assert_eq!(g.pack.volume(), 0);
                assert_eq!(before, total(&w, &g));
                g.take(&w, 0, 0);
                assert!(!g.carrying());
                let (x, y) = g.pieces[0].center();
                g.cut(&mut w, x, y, 5, false);
                assert!(g.pieces.len() > 1);
                assert_eq!(before, total(&w, &g));
            }
            #[test]
            fn unsupported_l_shape() {
                let mut w = World::empty();
                let mut g = Game::new();
                for y in 20..40 {
                    w.set(120, y, EARTH)
                }
                for x in 121..126 {
                    w.set(x, 39, STONE)
                }
                g.supports(&mut w, 120, 20, 1, false);
                assert_eq!(g.pieces[0].mass(), 30);
                assert_eq!(g.pieces[0].volume(), 25);
                for _ in 0..10 {
                    g.bodies(&mut w);
                }
                assert!(g.pieces[0].y > 20);
                assert_eq!(total(&w, &g), 25);
            }
            #[test]
            fn heavy_ore_is_dragged() {
                let mut w = World::empty();
                let mut g = Game::new();
                for x in 460..468 {
                    for y in 248..256 {
                        w.set(x, y, COPPER)
                    }
                }
                g.supports(&mut w, 460, 248, 1, false);
                assert_eq!(g.pieces[0].mass(), 192);
                assert_eq!(g.pieces[0].apparent(1.), 128.);
                g.take(&w, 460, 248);
                assert!(g.dragging.is_some());
                g.handle(&mut w, -1);
                assert_eq!(g.pieces[0].x, 459);
            }
            #[test]
            fn both_limits_and_heavy_jump() {
                for (m, n) in [(2, 46), (3, 31)] {
                    let mut pack = Pack::default();
                    for _ in 0..n {
                        assert!(pack.add(m, 16))
                    }
                    assert!(!pack.add(m, 16))
                }
                let w = World::quarry();
                let mut a = Game::new();
                let mut b = Game::new();
                assert!(b.pack.add(0, 1000));
                assert!(!b.pack.add(0, 1));
                let mut input = Input {
                    jump: true,
                    ..Default::default()
                };
                for _ in 0..12 {
                    a.walk(&w, &input);
                    b.walk(&w, &input);
                    input.jump = false
                }
                assert!(a.y < b.y && b.y < 232);
            }
            #[test]
            fn reach_and_collision() {
                let mut w = World::quarry();
                let mut g = Game::new();
                let mut input = Input {
                    walk_right: true,
                    use_tool: true,
                    ..Default::default()
                };
                for _ in 0..50 {
                    g.step(&mut w, &mut input, 900, 300)
                }
                assert_eq!(g.x + PW, 488);
                assert_eq!(g.pack.volume(), 0);
            }
        }
    }
    const STONE: u8 = 6;
    const COPPER: u8 = 7;
    const SOIL: u8 = 8;
    const GRAVEL: u8 = 9;
    const ORE_DUST: u8 = 10;
    const BLOCK: u8 = 11;
    const ORE_BLOCK: u8 = 12;
    const EARTH_BLOCK: u8 = 13;
    fn loose(m: u8) -> bool {
        matches!(m, SAND | SOIL | GRAVEL | ORE_DUST)
    }

    use fluid::Fluid;
    pub struct World {
        pub actor: Option<(i32, i32)>,
        fluid: Fluid,
        cells: Vec<u8>,
        water: Vec<bool>,
        tone: Vec<u8>,
        wet: Vec<u8>,
        flow: Vec<i8>,
        moved: Vec<u32>,
        active: [bool; N],

        tick: u32,
    }
    impl World {
        fn empty() -> Self {
            Self {
                actor: None,
                fluid: Fluid::new(),
                cells: vec![AIR; W * H],
                water: vec![false; W * H],
                tone: vec![0; W * H],
                wet: vec![0; W * H],
                flow: vec![0; W * H],
                moved: vec![0; W * H],
                active: [true; N],

                tick: 0,
            }
        }
        pub fn demo() -> Self {
            let mut s = Self::empty();
            for y in 0..H {
                for x in 0..W {
                    let floor = 490. + 25. * (x as f32 / 53.).sin() + 6. * (x as f32 / 13.).cos();
                    s.cells[y * W + x] = if y as f32 >= floor
                        || (290..306).contains(&y) && (140..410).contains(&x)
                        || (330..346).contains(&y) && (610..890).contains(&x)
                        || (398..490).contains(&y) && (500..524).contains(&x)
                    {
                        EARTH
                    } else if (80..420).contains(&x) && (48..246).contains(&y) {
                        SAND
                    } else if (590..950).contains(&x) && (50..278).contains(&y) || y > 430 {
                        WATER
                    } else {
                        AIR
                    };
                }
            }
            // A small sluice in the centre of the close-up view.
            for x in 420..600 {
                let bed = 318 + (x - 420) / 6;
                for y in 260..bed + 10 {
                    s.cells[y * W + x] = if y >= bed + 6 || x == 420 {
                        EARTH
                    } else if y >= bed {
                        SAND
                    } else if x < 472 && y > 270 {
                        WATER
                    } else {
                        AIR
                    };
                }
            }
            s.seed_water();
            s
        }

        pub fn dam() -> Self {
            let mut w = Self::empty();
            for y in 176..402 {
                for x in 290..734 {
                    let i = y * W + x;
                    if x < 296 || x >= 728 || y >= 396 || ((493..507).contains(&x) && y < 356) {
                        w.cells[i] = EARTH;
                    } else if (493..507).contains(&x) || (y >= 386 && x < 670) {
                        w.cells[i] = SAND;
                        w.tone[i] = Self::shade(i, 0);
                        w.wet[i] = 180;
                    } else if (x < 493 && y >= 193) || y >= 380 {
                        w.water[i] = true
                    }
                }
            }
            w.seed_water();
            w
        }

        fn seed_water(&mut self) {
            for i in 0..W * H {
                if self.cells[i] == SAND {
                    self.tone[i] = Self::shade(i, 0)
                }
                if self.cells[i] == WATER {
                    self.water[i] = true;
                    self.cells[i] = AIR
                }
            }
            self.fluid.seed(&self.water);
            self.fluid.contacts(&mut self.water);
        }
        pub fn particles(&self) -> Vec<u8> {
            self.fluid.gpu_data()
        }
        fn shade(i: usize, tick: u32) -> u8 {
            let v = (i as u32).wrapping_add(tick.wrapping_mul(16777619));
            let h = (v ^ (v >> 16)).wrapping_mul(0x7feb352d);
            ((h ^ (h >> 15)).wrapping_mul(0x846ca68b) >> 27) as u8
        }
        // Three low bits encode the material, five high bits follow the grain.
        pub fn pixels(&self) -> Vec<u8> {
            (0..W * H)
                .map(|i| {
                    if self.cells[i] == SAND {
                        let m = if self.flow[i] != 0 {
                            5
                        } else if self.wet[i] > 0 {
                            4
                        } else {
                            SAND
                        };
                        m | (self.tone[i] << 3)
                    } else {
                        match self.cells[i] {
                            SOIL => 3 | ((self.tone[i] % 4) << 3),
                            GRAVEL => STONE | 8,
                            ORE_DUST => COPPER | 8,
                            BLOCK => STONE | 16,
                            EARTH_BLOCK => EARTH | 16,
                            ORE_BLOCK => COPPER | 16,
                            m => m,
                        }
                    }
                })
                .collect()
        }
        pub fn count(&self) -> [usize; 4] {
            let mut a = [0; 4];
            for i in 0..W * H {
                a[(self.cells[i] as usize).min(2)] += 1;
            }
            a[3] = self.fluid.len();
            a
        }
        pub fn awake(&self) -> usize {
            self.active.iter().filter(|&&v| v).count()
        }
        fn wake(&mut self, x: usize, y: usize) {
            for cy in y.saturating_sub(1) / C..=(y + 1).min(H - 1) / C {
                for cx in x.saturating_sub(1) / C..=(x + 1).min(W - 1) / C {
                    self.active[cy * COLS + cx] = true;
                }
            }
        }
        pub fn paint(&mut self, x: i32, y: i32, r: i32, m: u8) {
            if m == WATER || m == AIR {
                self.fluid.brush(x, y, r, m, &self.cells);
                self.fluid.contacts(&mut self.water);
                if m == WATER {
                    return;
                }
            }
            for j in (y - r).max(0)..=(y + r).min(H as i32 - 1) {
                for i in (x - r).max(0)..=(x + r).min(W as i32 - 1) {
                    let k = j as usize * W + i as usize;
                    if matches!(self.cells[k], BLOCK | ORE_BLOCK | EARTH_BLOCK) {
                        continue;
                    }
                    if (i - x).pow(2) + (j - y).pow(2) <= r * r
                        && (m == AIR || self.cells[k] == AIR && !self.water[k])
                    {
                        self.cells[k] = m;

                        self.tone[k] = if m == SAND {
                            Self::shade(k, self.tick)
                        } else {
                            0
                        };
                        self.flow[k] = 0;
                        self.wet[k] = 0;
                        self.wake(i as usize, j as usize);
                    }
                }
            }
        }

        fn near_water(&self, i: usize, x: usize) -> bool {
            (i >= W && self.water[i - W])
                || (i + W < W * H && self.water[i + W])
                || (x > 0 && self.water[i - 1])
                || (x + 1 < W && self.water[i + 1])
        }
        fn occupied(&self, x: usize, y: usize) -> bool {
            self.actor.is_some_and(|(a, b)| {
                (a..a + 8).contains(&(x as i32)) && (b..b + 24).contains(&(y as i32))
            })
        }
        fn grain(&mut self, i: usize, x: usize, y: usize, d: i32) {
            if self.near_water(i, x) {
                self.active[y / C * COLS + x / C] = true;
                self.wet[i] = self.wet[i].saturating_add(24).min(180);
            } else if self.wet[i] > 0 {
                self.wet[i] -= 1;
                self.active[y / C * COLS + x / C] = true;
            }
            // A lifted grain travels through water before sinking again.
            let mut drift = self.flow[i];
            self.flow[i] = 0;
            let mut dest = None;
            let suspended = y + 1 < H && self.cells[i + W] == AIR && self.water[i + W];
            if drift != 0 || suspended {
                let (vx, vy) = self.fluid.current(x, y);
                if vx.abs() > 0.32 {
                    drift = vx.signum() as i8 * ((vx.abs() * 7.) as i8).clamp(3, 16);
                } else if drift.abs() > 4 && self.near_water(i, x) {
                    drift = drift.signum() * 4;
                }
                let nx = x.wrapping_add_signed(drift.signum() as isize);
                let rise = vy < -0.46 && y > 0;
                let settle = suspended && (vy > 0.4 || self.tick.is_multiple_of(5));
                let ny = if rise {
                    y - 1
                } else if settle {
                    y + 1
                } else {
                    y
                };
                if nx < W
                    && (nx != x || rise)
                    && !self.occupied(nx, ny)
                    && self.cells[ny * W + nx] == AIR
                    && (ny == y || self.cells[ny * W + x] == AIR || self.cells[y * W + nx] == AIR)
                    && (self.water[ny * W + nx] || self.near_water(i, x) || drift.abs() > 4)
                {
                    dest = Some((nx, ny, drift - drift.signum()));
                }
            }
            // Submerged grains settle more slowly under drag.
            if dest.is_none()
                && y + 1 < H
                && self.water[i + W]
                && self.tick.wrapping_add(i as u32) % 2 == 0
            {
                self.wake(x, y);
                return;
            }
            if dest.is_none() && y + 1 < H {
                for dx in [0, d, -d] {
                    let nx = (x as i32 + dx) as usize;
                    if nx >= W {
                        continue;
                    }
                    let j = (y + 1) * W + nx;
                    if self.occupied(nx, y + 1)
                        || self.cells[j] != AIR
                        || (dx != 0
                            && self.cells[y * W + nx] == EARTH
                            && self.cells[i + W] == EARTH)
                    {
                        continue;
                    }
                    // Damp grains stick briefly. Submerged slopes slump more quickly.
                    if dx != 0 && self.wet[i] > 0 && self.cells[i + W] != AIR {
                        let delay = if self.water[j] { 2 } else { 5 };
                        if !(self.tick.wrapping_add(i as u32)).is_multiple_of(delay) {
                            self.wake(x, y);
                            continue;
                        }
                    }
                    dest = Some((nx, y + 1, 0));
                    break;
                }
            }
            if let Some((nx, ny, speed)) = dest {
                let j = ny * W + nx;
                if self.occupied(j % W, j / W) {
                    return;
                }
                if self.fluid.len() > 0 {
                    self.fluid.displace(j, i);
                }
                self.cells.swap(i, j);
                self.wet.swap(i, j);
                self.tone.swap(i, j);
                self.flow[j] = speed;
                self.moved[j] = self.tick;
                self.wake(x, y);
                self.wake(nx, ny);
            }
        }
        pub fn step(&mut self) {
            self.tick = self.tick.wrapping_add(1);
            if self.tick == 0 {
                self.moved.fill(0);
                self.tick = 1
            }
            if self.fluid.len() > 0 {
                self.fluid.advance(&self.cells);
                for (i, &wet) in self.water.iter().enumerate() {
                    if wet {
                        self.active[i / W / C * COLS + i % W / C] = true
                    }
                }
                self.fluid.contacts(&mut self.water);
                while let Some((i, d, load)) = self.fluid.erosion.pop() {
                    if !loose(self.cells[i]) || self.moved[i] == self.tick {
                        continue;
                    }
                    // Damp sand has greater cohesion than dry or saturated grains.
                    let resistance = match self.wet[i] {
                        0..=20 => 0.34,
                        21..=139 => 0.49,
                        _ => 0.23,
                    };
                    if load < resistance {
                        continue;
                    }
                    let x = i % W;
                    let mut j = i.wrapping_add_signed(d as isize);
                    if j >= W * H || j / W != i / W {
                        continue;
                    }
                    if self.cells[j] != AIR
                        || (i >= W
                            && self.cells[i - W] == AIR
                            && i + W < W * H
                            && self.cells[i + W] == EARTH)
                    {
                        if i >= W && self.cells[i - W] == AIR {
                            j = i - W
                        } else {
                            // Transmit horizontal load through a short sand plug.
                            // Move the exposed downstream grain, never tunnel through earth.
                            let limit = ((load - resistance) * 13.) as usize;
                            for _ in 0..limit.min(24) {
                                if self.cells[j] != SAND {
                                    break;
                                }
                                let next = j.wrapping_add_signed(d as isize);
                                if next >= W * H || next / W != i / W {
                                    break;
                                }
                                if self.cells[next] == AIR {
                                    self.flow[j] = d * 12;
                                    self.wake(j % W, j / W);
                                    break;
                                }
                                j = next;
                            }
                            continue;
                        }
                    }
                    if self.occupied(j % W, j / W) {
                        continue;
                    }
                    if self.fluid.len() > 0 {
                        self.fluid.displace(j, i);
                    }
                    self.cells.swap(i, j);
                    self.tone.swap(i, j);
                    self.wet[i] = 0;
                    self.wet[j] = 180;
                    self.flow[i] = 0;
                    self.flow[j] = d * ((load * 9.) as i8).clamp(6, 20);
                    self.moved[j] = self.tick;
                    self.wake(x, i / W);
                    self.wake(j % W, j / W);
                }
            }
            let active = std::mem::replace(&mut self.active, [false; N]);
            for cy in (0..H / C).rev() {
                for y in (cy * C..(cy + 1) * C).rev() {
                    let reverse = (y as u32 ^ self.tick) & 1 == 0;
                    for col in 0..COLS {
                        let cx = if reverse { COLS - 1 - col } else { col };
                        if !active[cy * COLS + cx] {
                            continue;
                        }
                        for offset in 0..C {
                            let x = cx * C + if reverse { C - 1 - offset } else { offset };
                            let i = y * W + x;
                            if !loose(self.cells[i]) || self.moved[i] == self.tick {
                                continue;
                            }
                            let d = if (i as u32 ^ self.tick).wrapping_mul(2654435761) >> 31 == 0 {
                                1
                            } else {
                                -1
                            };
                            self.grain(i, x, y, d)
                        }
                    }
                }
            }
            if self.fluid.len() > 0 {
                self.fluid.contacts(&mut self.water);
            }
        }
    }
    #[cfg(test)]
    mod tests {
        use super::*;
        #[test]
        fn sleep_and_wake() {
            let mut w = World::empty();
            w.step();
            assert_eq!(w.awake(), 0);
            w.paint(64, 63, 0, SAND);
            w.step();
            assert_eq!(w.cells[64 * W + 64], SAND);
            for _ in 0..H {
                w.step()
            }
            assert_eq!(w.awake(), 0);
            assert_eq!(w.count()[SAND as usize], 1);
        }
    }
}
fn main() {
    let ev = winit::event_loop::EventLoop::new().unwrap();
    let win = Arc::new(
        winit::window::WindowBuilder::new()
            .with_visible(false)
            .with_inner_size(winit::dpi::PhysicalSize::new(1024, 576))
            .build(&ev)
            .unwrap(),
    );
    let renderer = pollster::block_on(Renderer::new(win));

    for pose in 0..4 {
        let mut w = World::quarry();
        let mut g = game::Game::new();
        let mut input = game::Input::default();
        let mut step = |input: &mut game::Input, g: &mut game::Game, x, y| {
            g.step(&mut w, input, x, y);
            w.step();
        };
        if pose == 0 {
            step(&mut input, &mut g, 464, 251);
        }
        if pose == 1 {
            input.use_tool = true;
            for _ in 0..23 {
                step(&mut input, &mut g, 448, 256)
            }
        }
        if pose >= 2 {
            input.walk_right = true;
            for _ in 0..31 {
                step(&mut input, &mut g, 490, 246)
            }
            input.walk_right = false;
            g.pick = true;
            input.use_tool = true;
            step(&mut input, &mut g, 490, 245);
            for _ in 0..30 {
                step(&mut input, &mut g, 490, 245)
            }
            if pose == 2 {
            } else {
                input.take = true;
                input.use_tool = false;
                step(&mut input, &mut g, 490, 245);
                for _ in 0..16 {
                    step(&mut input, &mut g, 490, 245);
                }
            }
        }
        let cx = g.center().0 as f32;
        renderer.draw(
            &w,
            Some(&g),
            [
                cx - 36.,
                223.,
                13.5,
                0.,
                -100.,
                -100.,
                1.,
                0.,
                1.,
                0.,
                0.,
                0.,
            ],
        );
        std::fs::copy(".local/check.bgra", format!(".local/pose{pose}.bgra")).unwrap();
    }
}
