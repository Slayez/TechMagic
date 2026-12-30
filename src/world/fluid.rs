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
            self.p
                .retain(|p| (p.x - x as f32).powi(2) + (p.y - y as f32).powi(2) > (r * r) as f32);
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
                mask[row * W + x.saturating_sub(2)..=row * W + (x + 2).min(W - 1)].fill(true)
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
            bytes[at..at + 16]
                .copy_from_slice([p.x, p.y, p.vx, p.vy].map(f32::to_ne_bytes).as_flattened());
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
            let impulse =
                q * (pressure * (3.6 + 0.6 * pressure.max(0.)) + 0.20 * (na + nb) * q) / (ra * rb);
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
