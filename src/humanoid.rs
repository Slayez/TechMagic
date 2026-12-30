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
    pub fn length(self) -> f32 {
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
    // Share the impact stance with the tool hit test. Lower the hips for
    // downward work and rotate the spine toward the point of contact.
    pub fn stance(&self, goal: Point) -> (Point, Point) {
        let low = ((goal.1 - 9.) / 17.).clamp(0., 1.);
        let forward = (goal.0 / 16.).clamp(0., 1.);
        let angle = 0.16 + 0.56 * forward + 0.51 * low;
        let hip = Point(1.55 * forward, 12.6 + 5.9 * low);
        (hip, hip + Point(angle.sin(), -angle.cos()) * self.torso)
    }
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
        let goal = m.contact.unwrap_or(Point(14., 14.));
        let (hip, shoulder) = self.stance(goal);
        let pelvis = Point(0., 12.1 + bob + swing * 0.65 + m.load * 0.38) * (1. - hit) + hip * hit;
        let spine = Point(lean + 0.13 * m.aim.sin(), -1.).unit();
        let chest = (pelvis + spine * self.torso) * (1. - hit) + shoulder * hit;
        let head = chest
            + Point(
                0.28 + 0.48 * m.aim.cos(),
                -1.04 - self.head * 0.5 + 0.46 * m.aim.sin(),
            );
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
                    23. + m.feet[side] - (-s * m.phase.sin()).max(0.) * 2.15 * m.stride,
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
        let idle = -0.86 + m.aim * 0.61 + 0.1 * m.stride * m.phase.sin();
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
                let extended = chest + axis * (diff.length() - length).clamp(3.4, 5.7);
                resting * (1. - hit) + extended * hit
            }
        };
        pose.grip = grip;
        pose.tool_axis = axis;
        let tip_distance = length * (1. - hit)
            + hit
                * ((diff.length() - (grip - chest).0 * axis.0 - (grip - chest).1 * axis.1)
                    .clamp(-3.4, length));
        pose.tip = grip + axis * tip_distance;
        for side in 0..2 {
            let s = if side == 0 { 1. } else { -1. };
            let hand = match m.gear {
                Gear::Carry => grip + Point(2.0 + s * 1.45, 1.4),
                Gear::Pull(_) => grip + Point(s * 0.7, 0.5 * s),
                _ => grip + axis * (s * 1.63),
            };
            pose.arms[side] = solve(chest + Point(s * 0.56, 0.), hand, self.upper, self.fore, 1.);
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
    fn forward_swing_foot_lifts_while_support_foot_moves_back() {
        let build = Build::default();
        let feet = |phase| {
            build
                .pose(&Motion {
                    phase,
                    stride: 1.,
                    ..Default::default()
                })
                .legs
        };
        let before = feet(1.3);
        let after = feet(1.8);
        assert!(after[0].tip.0 < before[0].tip.0);
        assert!(after[1].tip.0 > before[1].tip.0);
        assert!(after[1].tip.1 + 1. < after[0].tip.1);
    }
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
