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
mod fragments;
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
pub const MAX_GRAINS: usize = 64;
struct FlyingGrain {
    x: i32,
    y: i32,
    material: usize,
    age: u8,
    delay: u8,
}
const FLIGHT: u8 = 24;
pub struct Game {
    grains: Vec<FlyingGrain>,
    pub motion: Motion,
    pub build: Build,
    pub outfit: Outfit,
    pub x: i32,
    pub y: i32,
    vy: f32,
    frac: f32,
    walk: f32,
    previous: Point,
    pub interpolation: f32,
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
            grains: Vec::new(),
            motion: Motion::default(),
            build: Build::default(),
            outfit: Outfit::default(),
            x: 436,
            y: 232,
            vy: 0.,
            frac: 0.,
            walk: 0.,
            previous: Point(440., 244.),
            interpolation: 1.,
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
                w.clear_rect(x, self.y - h, PW, PH) && w.clear_rect(self.x, self.y - h, PW, PH)
            }) {
                self.x = x;
                self.y -= h;
            } else {
                self.walk = 0.;
                break;
            }
        }
        let grounded = !w.clear_rect(self.x, self.y + 1, PW, PH);
        if grounded && self.vy >= 0. && !(input.jump && self.dragging.is_none()) {
            self.frac = 0.;
            self.vy = 0.;
            return;
        }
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
    fn reachable_tip(&self, x: i32, y: i32, pick: bool) -> bool {
        let goal = Point(
            (x as f32 + 0.5 - self.center().0 as f32).abs(),
            y as f32 + 0.5 - self.y as f32,
        );
        (goal - self.build.stance(goal).1).length() <= if pick { 17.5 } else { 18.2 }
    }
    fn target(&self, w: &World, x: i32, y: i32, pick: bool) -> Option<(i32, i32)> {
        let radius = if pick { 5 } else { 6 };
        let mut best = None;
        let mut distance = radius * radius + 1;
        for dy in -radius..=radius {
            for dx in -radius..=radius {
                let d = dx * dx + dy * dy;
                let (a, b) = (x + dx, y + dy);
                if d >= distance || !inside(a, b) {
                    continue;
                }
                let m = w.cells[idx(a, b)];
                let valid = if pick {
                    matches!(m, STONE | COPPER | EARTH | BLOCK | ORE_BLOCK | EARTH_BLOCK)
                } else {
                    loose(m) || matches!(m, EARTH | EARTH_BLOCK)
                };
                if valid && self.reachable_tip(a, b, pick) && self.ray(w, a, b) == Some((a, b)) {
                    best = Some((a, b));
                    distance = d;
                }
            }
        }
        best
    }
    pub fn aim_valid(&self, w: &World, x: i32, y: i32) -> bool {
        self.target(w, x, y, self.pick).is_some()
    }
    fn pickup_target(&self, w: &World, x: i32, y: i32) -> Option<(i32, i32)> {
        // Snap to the visible side of a pile, never through terrain.
        let fragment =
            |a, b| inside(a, b) && matches!(w.cells[idx(a, b)], BLOCK | EARTH_BLOCK | ORE_BLOCK);
        for (dx, dy) in [
            (0, 0),
            (0, -1),
            (-1, 0),
            (1, 0),
            (0, 1),
            (-1, -1),
            (1, -1),
            (-1, 1),
            (1, 1),
        ] {
            let (u, v) = (x + dx, y + dy);
            if !fragment(u, v) {
                continue;
            }
            if let Some((a, b)) = self.ray(w, u, v) {
                if self.reachable(a, b) && fragment(a, b) {
                    return Some((a, b));
                }
            }
        }
        None
    }
    fn collect(&mut self, x: i32, y: i32, material: usize) -> bool {
        if !self.pack.add(material, 1) {
            self.message = "Рюкзак полон";
            return false;
        }
        self.selected = material;
        self.grains.push(FlyingGrain {
            x,
            y,
            material,
            age: 0,
            delay: World::shade(idx(x, y), 0) % 8,
        });
        true
    }
    fn shovel(&mut self, w: &mut World, x: i32, y: i32) {
        if !matches!(
            w.cells[idx(x, y)],
            EARTH | EARTH_BLOCK | SOIL | SAND | GRAVEL | ORE_DUST
        ) {
            self.message = "Нужна кирка";
            return;
        }
        let granular = loose(w.cells[idx(x, y)]);
        let mut trimmed = false;
        'layers: for _ in 0..9 {
            let mut surface = vec![];
            for dy in -4..=4 {
                for dx in -4..=4 {
                    let (a, b) = (x + dx, y + dy);
                    if dx * dx + dy * dy > 16 || !self.reachable(a, b) {
                        continue;
                    }
                    if granular && !loose(w.cells[idx(a, b)]) {
                        continue;
                    }
                    let m = match w.cells[idx(a, b)] {
                        EARTH | EARTH_BLOCK | SOIL => 0,
                        SAND => 1,
                        GRAVEL => 2,
                        ORE_DUST => 3,
                        _ => continue,
                    };
                    if self.reachable_tip(a, b, false) && self.ray(w, a, b) == Some((a, b)) {
                        surface.push((a, b, m))
                    }
                }
            }
            if surface.is_empty() {
                break;
            }
            for (a, b, m) in surface {
                if !self.collect(a, b, m) {
                    break 'layers;
                }
                trimmed |= w.cells[idx(a, b)] == EARTH_BLOCK;
                w.edges[idx(a, b)] = 0;
                w.set(a, b, AIR);
            }
        }
        if trimmed {
            self.trim_clods(w)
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
        self.grains.retain_mut(|g| {
            g.age += 1;
            g.age < FLIGHT + g.delay
        });
        let old = (self.x, self.y);
        self.previous = self.visual_center();
        self.walk(w, input);
        w.actor = Some((self.x, self.y));
        if old != (self.x, self.y) {
            for dx in [0, PW - 1] {
                for dy in [0, 23] {
                    w.wake((old.0 + dx) as usize, (old.1 + dy) as usize)
                }
            }
        }
        if (x - self.center().0).abs() > 1 {
            self.face = if x < self.center().0 { -1 } else { 1 };
        }
        self.cooldown = self.cooldown.saturating_sub(1);
        if input.take {
            self.stroke = None;
            if self.dragging.is_some() || self.held.is_some() {
                self.take(w, x, y);
            } else if let Some((a, b)) = self.pickup_target(w, x, y) {
                self.take(w, a, b);
            } else {
                self.message = "Фрагмент недоступен";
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
            let target = self.target(w, tx, ty, pick);
            let (a, b) = target.unwrap_or((tx, ty));
            self.face = if a < self.center().0 { -1 } else { 1 };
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
                        self.cut(w, a, b, 9, false)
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
        let travel = self.visual_center().0 - self.previous.0;
        let m = &mut self.motion;
        m.time += 0.055;

        for side in 0..2 {
            let tx = cx + self.face * if side == 0 { 2 } else { -2 };
            let offset = (-2..=2)
                .find(|&d| inside(tx, self.y + PH + d) && w.cells[idx(tx, self.y + PH + d)] != AIR)
                .unwrap_or(0);
            m.feet[side] += (offset as f32 - m.feet[side]) * 0.55;
        }
        m.phase += travel * self.face as f32 * 0.24;
        m.stride += (if travel.abs() > 0.01 { 1. } else { 0. } - m.stride) * 0.35;
        m.airborne = w.clear_rect(self.x, self.y + 1, PW, PH);
        let aim = ((y - cy) as f32)
            .atan2((x - cx).abs() as f32)
            .clamp(-1.3, 1.3);
        m.aim += (aim - m.aim) * 0.24;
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
    fn visual_center(&self) -> Point {
        let (x, y) = self.center();
        Point(x as f32 + self.walk, y as f32 + self.frac)
    }
    pub fn render_center(&self) -> Point {
        self.previous * (1. - self.interpolation) + self.visual_center() * self.interpolation
    }
    pub fn skeleton(&self) -> Vec<[f32; 4]> {
        let pose = self.build.pose(&self.motion);
        let mesh = Mesh::new(&pose, &self.motion, &self.build, &self.outfit);
        let mut data = vec![[
            self.render_center().0,
            self.render_center().1 - PH as f32 / 2.,
            self.face as f32,
            (mesh.data.len() / 2) as f32,
        ]];
        data.extend(mesh.data);
        // Anchor the start in the world and follow the animated backpack socket.
        for g in self.grains.iter().take(MAX_GRAINS) {
            let t = g.age.saturating_sub(g.delay) as f32 / FLIGHT as f32;
            let start = Point(
                ((g.x - self.center().0) as f32 + 0.5) * self.face as f32,
                (g.y - self.y) as f32 + 0.5,
            );
            let at = |t: f32| {
                let arc = 4. * t * (1. - t);
                let u = t * t;
                Point(
                    start.0 * (1. - u) + pose.backpack.0 * u + arc * (g.delay as f32 - 3.5),
                    start.1 * (1. - u) + pose.backpack.1 * u - arc * (6. + g.delay as f32),
                )
            };
            let a = at((t - 0.035).max(0.));
            let b = at(t);
            let [r, g, bcol] = [
                [0.57, 0.31, 0.14],
                [1., 0.79, 0.37],
                [0.53, 0.60, 0.67],
                [0.92, 0.42, 0.16],
            ][g.material];
            data.push([a.0, a.1, b.0, b.1]);
            data.push([0.48 - 0.25 * t * t, r, g, bcol]);
            data[0][3] += 1.;
        }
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
    fn shovel_collects_earth_on_contact() {
        let mut w = World::quarry();
        let mut g = Game::new();
        let mut input = Input {
            use_tool: true,
            ..Default::default()
        };
        let before = total(&w, &g);
        for _ in 0..22 {
            g.step(&mut w, &mut input, 448, 256);
            w.step();
        }
        assert_eq!(g.pieces.len(), 0);
        input.use_tool = false;
        for _ in 0..5 {
            g.step(&mut w, &mut input, 448, 256);
            w.step();
        }
        assert!(g.pieces.is_empty());
        assert!(g.pack.units[0] > 0);
        assert_eq!(total(&w, &g), before);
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
    fn loose_scoop_without_shift() {
        let mut w = World::quarry();
        let mut g = Game::new();
        for x in 447..451 {
            for y in 241..244 {
                w.set(x, y, [SOIL, SAND, GRAVEL, ORE_DUST][(x - 447) as usize]);
            }
        }
        let before = total(&w, &g);
        let mut input = Input {
            use_tool: true,
            ..Default::default()
        };
        for _ in 0..23 {
            g.step(&mut w, &mut input, 450, 242);
        }
        assert_eq!(g.pack.units, [3; 4]);
        assert_eq!(total(&w, &g), before);
    }
    #[test]
    fn small_chip_stays_solid_and_can_be_grabbed_near_edge() {
        let mut w = World::empty();
        let mut g = Game::new();
        w.set(450, 241, COPPER);
        let pixel = w.pixels()[idx(450, 241)];
        g.cut(&mut w, 450, 241, 5, false);
        assert_eq!(w.pixels()[idx(450, 241)], pixel);
        assert_eq!(w.cells[idx(450, 241)], ORE_BLOCK);
        assert_eq!(g.pickup_target(&w, 451, 241), Some((450, 241)));
        w.set(446, 241, STONE);
        assert_eq!(g.pickup_target(&w, 451, 241), None);
    }
    #[test]
    fn crush_collects_to_mass_limit_and_animates() {
        let mut w = World::empty();
        let mut g = Game::new();
        g.pack.units[3] = 499;
        for x in 450..454 {
            w.set(x, 241, COPPER);
        }
        g.supports(&mut w, 450, 241, 1, false);
        let before = total(&w, &g);
        g.cut(&mut w, 450, 241, 5, false);
        assert_eq!(g.pack.units[3], 500);
        assert_eq!(g.grains.len(), 1);
        assert_eq!(w.cells.iter().filter(|&&m| m == ORE_DUST).count(), 3);
        assert_eq!(total(&w, &g), before);
        let start = g.skeleton();
        g.grains[0].age = 18;
        assert_ne!(start[start.len() - 2], g.skeleton()[start.len() - 2]);
        for _ in 0..32 {
            g.step(&mut w, &mut Input::default(), 450, 241);
        }
        assert!(g.grains.is_empty());
    }
    #[test]
    fn large_fragment_splits_before_crushing() {
        let mut w = World::empty();
        let mut g = Game::new();
        for x in 450..486 {
            w.set(x, 241, STONE);
        }
        g.supports(&mut w, 450, 241, 1, false);
        g.cut(&mut w, 450, 241, 5, false);
        assert!(g.pieces.len() > 1);
        assert_eq!(g.pack.volume(), 0);
        g.cut(&mut w, 450, 241, 5, false);
        assert!(g.pack.units[2] > 0);
        assert_eq!(total(&w, &g), 36);
    }
    #[test]
    fn overhang_tips_without_losing_cells() {
        let mut w = World::empty();
        let mut g = Game::new();
        for x in 100..106 {
            w.set(x, 40, STONE);
        }
        g.supports(&mut w, 100, 40, 1, false);
        w.set(100, 41, STONE);
        for _ in 0..6 {
            g.bodies(&mut w);
        }
        assert_eq!(g.pieces[0].height, 6);
        assert_eq!(total(&w, &g), 7);
    }
    #[test]
    fn scoop_clod_at_capacity_preserves_remaining_piece() {
        let mut w = World::empty();
        let mut g = Game::new();
        for x in 447..450 {
            w.set(x, 241, EARTH);
        }
        g.supports(&mut w, 447, 241, 1, false);
        assert_eq!(w.edges[idx(448, 241)], 12);
        g.pack.units[0] = 999;
        let before = total(&w, &g);
        g.shovel(&mut w, 447, 241);
        assert_eq!(g.pack.units[0], 1000);
        assert_eq!(w.edges[idx(447, 241)], 0);
        assert_eq!(w.edges[idx(448, 241)], 13);
        assert_eq!(g.pieces[0].volume(), 2);
        assert_eq!(total(&w, &g), before);
        g.pack.units[0] = 0;
        g.shovel(&mut w, 448, 241);
        assert!(g.pieces.is_empty());
        assert_eq!(g.pack.units[0], 2);
    }
    #[test]
    fn crack_between_touching_fragments() {
        let mut w = World::quarry();
        let mut g = Game::new();
        g.cut(&mut w, 488, 244, 5, false);
        let mut seams = 0;
        for y in 239..250 {
            for x in 488..494 {
                let owner = |a| g.pieces.iter().position(|p| p.contains(a, y));
                if owner(x).is_some() && owner(x + 1).is_some() && owner(x) != owner(x + 1) {
                    assert_ne!(w.edges[idx(x, y)] & 2, 0);
                    assert_ne!(w.edges[idx(x + 1, y)] & 1, 0);
                    seams += 1;
                }
            }
        }
        assert!(seams > 0);
    }
    #[test]
    fn slope_cursor_reaches_sand_and_tool_matches_contact() {
        let mut w = World::empty();
        let mut g = Game::new();
        for dx in -30i32..=30 {
            for y in 256 + (dx.abs() - 4).max(0)..300 {
                w.set(440 + dx, y, SAND);
            }
        }
        let (x, y) = (451, 264);
        assert!(g.aim_valid(&w, x, y));
        let mut input = Input {
            use_tool: true,
            ..Default::default()
        };
        for _ in 0..23 {
            g.step(&mut w, &mut input, x, y);
        }
        let pose = g.build.pose(&g.motion);
        assert!((pose.tip - g.motion.contact.unwrap()).length() < 0.01);
        assert!(g.pack.units[1] > 0);
    }
    #[test]
    fn quarry_pick_hits_five_cells_off_surface_and_makes_large_chips() {
        let mut w = World::quarry();
        let mut g = Game::new();
        g.x = 472;
        g.pick = true;
        assert!(g.aim_valid(&w, 483, 244));
        assert!(!g.aim_valid(&w, 482, 244));
        let mut input = Input {
            use_tool: true,
            ..Default::default()
        };
        for _ in 0..31 {
            g.step(&mut w, &mut input, 483, 244);
        }
        assert!(g.pieces.len() >= 2);
        assert!(g.pieces.iter().any(|p| p.volume() > 35));
        assert!(g.pieces.iter().map(|p| p.volume()).sum::<usize>() > 110);
        assert!((g.build.pose(&g.motion).tip - g.motion.contact.unwrap()).length() < 0.01);
    }
    #[test]
    fn thirty_five_cells_crush_instead_of_splitting() {
        let mut w = World::empty();
        let mut g = Game::new();
        for x in 450..457 {
            for y in 240..245 {
                w.set(x, y, STONE);
            }
        }
        assert_eq!(w.surface_flags(idx(452, 242)), 0);
        g.supports(&mut w, 450, 240, 1, false);
        assert_eq!(w.surface_flags(idx(452, 242)), 16);
        g.pack.units[0] = 999;
        g.cut(&mut w, 450, 240, 9, false);
        assert_eq!(g.pack.units[2], 1);
        assert_eq!(w.surface_flags(idx(452, 242)), 32);
        assert!(g.pieces.is_empty());
    }
    #[test]
    fn walking_camera_has_constant_horizontal_speed_and_no_floor_bounce() {
        let mut w = World::quarry();
        let mut g = Game::new();
        let mut input = Input {
            walk_right: true,
            ..Default::default()
        };
        let mut last = g.render_center();
        for _ in 0..24 {
            g.step(&mut w, &mut input, 480, 243);
            for t in [0.5, 1.] {
                g.interpolation = t;
                let center = g.render_center();
                assert_eq!(center.1, 244.);
                assert!((center.0 - last.0 - 0.575).abs() < 0.001);
                last = center;
            }
        }
    }
    #[test]
    fn environment_fragment() {
        let mut w = World::quarry();
        let mut g = Game::new();
        let before = total(&w, &g);
        g.cut(&mut w, 490, 244, 5, false);
        assert!(g.pieces.len() >= 2);
        let mass = g.pieces[0].mass();
        assert!(mass > 0 && mass <= LIFT);
        let (a, b) = g.pickup_target(&w, 490, 244).unwrap();
        g.take(&w, a, b);
        assert!(g.carrying());
        for _ in 0..18 {
            g.handle(&mut w, 0)
        }
        assert_eq!(g.pieces[0].x, g.x + PW + 1);
        assert_eq!(g.pack.volume(), 0);
        assert_eq!(before, total(&w, &g));
        g.take(&w, 0, 0);
        assert!(!g.carrying());
        let count = g.pieces.len();
        let (x, y) = g.pieces[0].center();
        g.cut(&mut w, x, y, 5, false);
        assert!(g.pieces.len() > count || g.pack.volume() > 0);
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
