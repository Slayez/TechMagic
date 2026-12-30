pub const W: usize = 1024;
pub const H: usize = 576;
const C: usize = 64;
const COLS: usize = W / C;
const N: usize = COLS * (H / C);
pub const AIR: u8 = 0;
pub const EARTH: u8 = 1;
pub const SAND: u8 = 2;
pub const WATER: u8 = 3;

mod fluid;
pub mod game;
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
    edges: Vec<u8>,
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
            edges: vec![0; W * H],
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
                        GRAVEL => STONE | (self.tone[i]<<3),
                        ORE_DUST => COPPER | (self.tone[i]<<3),
                        STONE | BLOCK => STONE | (self.tone[i] << 3),
                        EARTH | EARTH_BLOCK => EARTH | (self.tone[i] << 3),
                        COPPER | ORE_BLOCK => COPPER | (self.tone[i] << 3),
                        m => m,
                    }
                }
            })
            .collect()
    }
    // Low bits are the four cut edges. The two state flags distinguish
    // the entire moving body (including interior cells) from loose grains.
    pub fn surface_flags(&self,i:usize)->u8{
        match self.cells[i] {
            BLOCK|ORE_BLOCK|EARTH_BLOCK=>16|self.edges[i],
            m if loose(m)=>32,
            _=>0,
        }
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
                    || (dx != 0 && self.cells[y * W + nx] == EARTH && self.cells[i + W] == EARTH)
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
