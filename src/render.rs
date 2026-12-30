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
            format: TextureFormat::Rg8Uint,
            usage: TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST,
            view_formats: &[],
        });
        let params = device.create_buffer(&BufferDescriptor {
            label: None,
            size: 48
                + 16 * (1 + 2
                    * (crate::humanoid::MAX_STROKES + crate::world::game::MAX_GRAINS) as u64),
            usage: BufferUsages::UNIFORM | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let particles = device.create_buffer(&BufferDescriptor {
            label: Some("SPH positions and velocities"),
            size: 2 * 1024 * 1024,
            usage: BufferUsages::STORAGE | BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let shader = device.create_shader_module(include_wgsl!("world.wgsl"));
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
        let pixels: Vec<u8> = world
            .pixels()
            .into_iter()
            .enumerate()
            .flat_map(|(i, color)| [color, world.surface_flags(i)])
            .collect();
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
                bytes_per_row: Some((2 * W) as _),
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
        self.queue.submit([encoder.finish()]);
        frame.present();
        true
    }
}
