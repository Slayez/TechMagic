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
    edges: Vec<u8>,
    mass: usize,
    vertical: f32,
    remainder: f32,
    fall: i32,
    asleep: bool,
    outward: (i32, i32, i32),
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
        let occupied: std::collections::HashSet<_> = shape.iter().map(|c| (c.x, c.y)).collect();
        let edges = shape
            .iter()
            .map(|c| {
                [(-1, 0), (1, 0), (0, -1), (0, 1)]
                    .into_iter()
                    .enumerate()
                    .fold(0, |mask, (i, (dx, dy))| {
                        if occupied.contains(&(c.x + dx, c.y + dy)) {
                            mask
                        } else {
                            mask | (1 << i)
                        }
                    })
            })
            .collect();
        Self {
            x,
            y,
            width,
            height,
            shape,
            edges,
            mass,
            vertical: 0.,
            remainder: 0.,
            fall: 0,
            asleep: false,
            outward: (0, 0, 0),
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
        for (c, &edge) in self.shape.iter().zip(&self.edges) {
            let x = self.x + c.x;
            let y = self.y + c.y;
            w.set(x, y, if on { tag(c.m) } else { AIR });
            w.edges[idx(x, y)] = if on { edge } else { 0 };
            if on {
                w.tone[idx(x, y)] = c.tone;
            }
        }
    }
    // A grid quarter-turn preserves every source cell. Check the swept arc
    // before committing, and only tip when the centre of mass descends.
    fn tip(&mut self, w: &mut World) -> bool {
        if self.width.max(self.height) > 18 || self.volume() < 2 {
            return false;
        }
        self.mark(w, false);
        let mut left = (i32::MAX, 0);
        let mut right = (i32::MIN, 0);
        let mut moment = 0;
        let free = |x: i32, y: i32| {
            inside(x, y) && w.cells[idx(x, y)] == AIR && !w.occupied(x as usize, y as usize)
        };
        for c in &self.shape {
            let (x, y) = (self.x + c.x, self.y + c.y);
            moment += x * density(c.m) as i32;
            if !free(x, y + 1) {
                left = left.min((x, y));
                right = right.max((x, y));
            }
        }
        let mass = self.mass as i32;
        let mut turned = false;
        if left.0 <= right.0 {
            let (pivot, dir) = if moment > right.0 * mass {
                (right, 1)
            } else {
                (left, -1)
            };
            let (a, b) = pivot;
            if 2 * dir * (moment - a * mass) > mass {
                let mut rotated = Vec::new();
                let mut drop = 0;
                for c in &self.shape {
                    let (u, v) = (self.x + c.x - a, self.y + c.y - b);
                    let x = a + dir * (1 - v);
                    let y = b + dir * u;
                    drop += (y - self.y - c.y) * density(c.m) as i32;
                    if !free(x, y) {
                        break;
                    }
                    rotated.push(Cell { x, y, ..*c });
                }
                if drop > 0
                    && rotated.len() == self.volume()
                    && (1..32).all(|i| {
                        let (sin, cos) =
                            (dir as f32 * i as f32 * std::f32::consts::FRAC_PI_2 / 32.).sin_cos();
                        self.shape.iter().all(|c| {
                            let edge = dir as f32 * 0.5;
                            let (u, v) = (
                                (self.x + c.x - a) as f32 - edge,
                                (self.y + c.y - b) as f32 - 0.5,
                            );
                            free(
                                a + (edge + u * cos - v * sin).round() as i32,
                                b + (0.5 + u * sin + v * cos).round() as i32,
                            )
                        })
                    })
                {
                    *self = Self::from(rotated);
                    turned = true;
                }
            }
        }
        self.mark(w, true);
        turned
    }
    // Move the same contour by one step. Never pass through a wall or actor.
    fn shift(&mut self, w: &mut World, dx: i32, dy: i32) -> bool {
        self.mark(w, false);
        let ok = self.shape.iter().all(|c| {
            let x = self.x + c.x + dx;
            let y = self.y + c.y + dy;
            inside(x, y) && w.cells[idx(x, y)] == AIR && !w.occupied(x as usize, y as usize)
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
    let mut map: std::collections::HashMap<_, _> = cells.iter().map(|c| ((c.x, c.y), *c)).collect();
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
    // Voronoi sites on actual material. The first site follows the tool.
    fn split(&mut self, w: &mut World, cells: Vec<Cell>, x: i32, y: i32) {
        let count = cells.len().div_ceil(52).clamp(2, 7).min(cells.len());
        let mut sites = vec![(x, y)];
        let distance = |c: &Cell, (a, b): (i32, i32)| (c.x - a).pow(2) + (c.y - b).pow(2);
        while sites.len() < count {
            let c = cells
                .iter()
                .max_by_key(|c| {
                    let d = sites.iter().map(|&site| distance(c, site)).min().unwrap();
                    i64::from(d) * (24 + i64::from(World::shade(idx(c.x, c.y), w.tick)))
                })
                .unwrap();
            sites.push((c.x, c.y));
        }
        let mut regions = vec![Vec::new(); count];
        for c in cells {
            let k = (0..count).min_by_key(|&k| distance(&c, sites[k])).unwrap();
            regions[k].push(c);
        }
        for region in regions {
            for part in groups(region) {
                self.detach(w, part)
            }
        }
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
    // Rebuild only bodies touched by the scoop, preserving any embedded rock.
    pub(super) fn trim_clods(&mut self, w: &mut World) {
        for k in (0..self.pieces.len()).rev() {
            let p = &self.pieces[k];
            if !p
                .shape
                .iter()
                .any(|c| w.cells[idx(p.x + c.x, p.y + c.y)] == AIR)
            {
                continue;
            }
            let p = self.pieces.swap_remove(k);
            let remaining = p
                .shape
                .into_iter()
                .filter_map(|mut c| {
                    c.x += p.x;
                    c.y += p.y;
                    (w.cells[idx(c.x, c.y)] != AIR).then_some(c)
                })
                .collect();
            for part in groups(remaining) {
                self.detach(w, part)
            }
        }
    }
    pub fn cut(&mut self, w: &mut World, x: i32, y: i32, r: i32, editor: bool) {
        if !inside(x, y) {
            return;
        }
        if let Some(k) = self.pieces.iter().position(|p| p.contains(x, y)) {
            let p = self.pieces.swap_remove(k);
            p.mark(w, false);
            let mut cells = p.shape;
            for c in &mut cells {
                c.x += p.x;
                c.y += p.y;
            }
            const CRUSH_LIMIT: usize = 35;
            if cells.len() <= CRUSH_LIMIT {
                for c in cells {
                    let (m, grain) = match c.m {
                        STONE => (2, GRAVEL),
                        COPPER => (3, ORE_DUST),
                        _ => (0, SOIL),
                    };
                    if editor || !self.collect(c.x, c.y, m) {
                        w.set(c.x, c.y, grain);
                        w.tone[idx(c.x, c.y)] = c.tone;
                    }
                }
            } else {
                self.split(w, cells, x, y);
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
                if part.len() < 9 {
                    self.detach(w, part);
                } else {
                    let first = self.pieces.len();
                    let face = [(left, -1, 0), (right, 1, 0), (above, 0, -1), (below, 0, 1)]
                        .into_iter()
                        .filter(|v| v.0 > 0)
                        .min_by_key(|v| v.0);
                    if let Some((d, dx, dy)) = face {
                        let (u, v) = (x + dx * (d - 1), y + dy * (d - 1));
                        if part.iter().any(|c| (c.x, c.y) == (u, v)) {
                            self.split(w, part, u, v);
                            self.pieces[first].outward = (dx, dy, r + 1);
                        } else {
                            self.split(w, part, x, y)
                        }
                    } else {
                        self.split(w, part, x, y)
                    }
                }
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
        self.message = "";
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
        if (a - cx).abs() > REACH + p.width / 2 || (b - cy).abs() > REACH + p.height / 2 {
            self.held = None;
            self.dragging = None;
            return;
        }
        p.outward.2 = 0;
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
            let (dx, dy, n) = p.outward;
            if n > 0 {
                p.outward.2 = if p.shift(w, dx, dy) { n - 1 } else { 0 };
                if p.outward.2 > 0 {
                    continue;
                }
            }
            if p.asleep
                && !p
                    .shape
                    .iter()
                    .any(|c| w.active[(p.y + c.y) as usize / C * COLS + (p.x + c.x) as usize / C])
            {
                continue;
            }
            let wet = p.submerged(w);
            let acceleration = 0.22 * p.apparent(wet) / p.mass() as f32;
            p.vertical = ((p.vertical + acceleration) * (1. - wet * 0.24)).clamp(-1., 1.);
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
            p.asleep = !(dy > 0 && self.dragging != Some(k) && p.tip(w));
        }
    }
    pub fn info(&self, w: &World, x: i32, y: i32) -> String {
        let selected = self
            .held
            .or(self.dragging)
            .map(|k| &self.pieces[k])
            .or_else(|| {
                self.pickup_target(w, x, y)
                    .and_then(|(a, b)| self.pieces.iter().find(|p| p.contains(a, b)))
            });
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
