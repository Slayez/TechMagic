use crate::world::{H, W};
pub struct Camera {
    pub x: f32,
    pub y: f32,
    pub scale: f32,
}
impl Camera {
    pub fn start(w: u32, h: u32) -> Self {
        let mut cam = Self::fit(w, h);
        cam.zoom((w as f32 / 2., h as f32 / 2.), 2f32.log(1.2));
        cam
    }
    pub fn fit(w: u32, h: u32) -> Self {
        let scale = (w as f32 / W as f32).min(h as f32 / H as f32).max(0.1);
        Self {
            x: (W as f32 - w as f32 / scale) / 2.,
            y: (H as f32 - h as f32 / scale) / 2.,
            scale,
        }
    }
    pub fn at(&self, (x, y): (f32, f32)) -> (f32, f32) {
        (self.x + x / self.scale, self.y + y / self.scale)
    }
    pub fn zoom(&mut self, p: (f32, f32), delta: f32) {
        let before = self.at(p);
        self.scale = (self.scale * 1.2f32.powf(delta)).clamp(0.25, 32.);
        let after = self.at(p);
        self.x += before.0 - after.0;
        self.y += before.1 - after.1;
    }
}
