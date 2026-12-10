//! Unit quaternions for the IMU replay.
//!
//! Convention: a node's quaternion `q` takes vectors from the node's body
//! frame to its world frame, `v_world = q * v_body * q^-1`. Components are
//! stored `w, x, y, z` (scalar first), the order the CSV columns use.

use std::ops::Mul;

/// A 3-vector.
pub type Vec3 = [f32; 3];

/// A rotation as a quaternion (`w` is the scalar part).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quat {
    /// Scalar part.
    pub w: f32,
    /// x of the vector part.
    pub x: f32,
    /// y of the vector part.
    pub y: f32,
    /// z of the vector part.
    pub z: f32,
}

impl Default for Quat {
    fn default() -> Self {
        Self::IDENTITY
    }
}

/// Dot product.
pub fn dot(a: Vec3, b: Vec3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Cross product.
pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Length of a vector.
pub fn norm(a: Vec3) -> f32 {
    dot(a, a).sqrt()
}

/// `a` scaled to length 1, or `None` when it is (nearly) zero.
pub fn normalize(a: Vec3) -> Option<Vec3> {
    let n = norm(a);
    (n > 1e-6).then(|| [a[0] / n, a[1] / n, a[2] / n])
}

/// The part of `a` at right angles to the unit vector `n`, scaled to length 1.
pub fn orthogonal_to(a: Vec3, n: Vec3) -> Option<Vec3> {
    let d = dot(a, n);
    normalize([a[0] - n[0] * d, a[1] - n[1] * d, a[2] - n[2] * d])
}

impl Quat {
    /// No rotation.
    pub const IDENTITY: Quat = Quat {
        w: 1.0,
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    /// From `[w, x, y, z]`, scaled to unit length. `None` for a zero or
    /// non-finite quaternion.
    pub fn from_wxyz(q: [f32; 4]) -> Option<Quat> {
        let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
        if !n.is_finite() || n < 1e-6 {
            return None;
        }
        Some(Quat {
            w: q[0] / n,
            x: q[1] / n,
            y: q[2] / n,
            z: q[3] / n,
        })
    }

    /// `[w, x, y, z]`.
    pub fn to_wxyz(self) -> [f32; 4] {
        [self.w, self.x, self.y, self.z]
    }

    /// Rotation of `angle_rad` about the unit vector `axis`.
    pub fn from_axis_angle(axis: Vec3, angle_rad: f32) -> Quat {
        let (s, c) = (angle_rad / 2.0).sin_cos();
        Quat {
            w: c,
            x: axis[0] * s,
            y: axis[1] * s,
            z: axis[2] * s,
        }
    }

    /// Rotation by the rotation vector `v` (axis times angle in radians).
    pub fn from_rotation_vector(v: Vec3) -> Quat {
        match normalize(v) {
            Some(axis) => Quat::from_axis_angle(axis, norm(v)),
            None => Quat::IDENTITY,
        }
    }

    /// Rotation vector (axis times angle in radians, angle in `[0, pi]`).
    pub fn to_rotation_vector(self) -> Vec3 {
        let q = self.positive();
        let s = (q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
        if s < 1e-7 {
            return [2.0 * q.x, 2.0 * q.y, 2.0 * q.z];
        }
        let angle = 2.0 * s.atan2(q.w);
        [q.x / s * angle, q.y / s * angle, q.z / s * angle]
    }

    /// The inverse rotation (the conjugate, for a unit quaternion).
    pub fn inverse(self) -> Quat {
        Quat {
            w: self.w,
            x: -self.x,
            y: -self.y,
            z: -self.z,
        }
    }

    /// Same rotation with `w >= 0`.
    pub fn positive(self) -> Quat {
        if self.w < 0.0 {
            Quat {
                w: -self.w,
                x: -self.x,
                y: -self.y,
                z: -self.z,
            }
        } else {
            self
        }
    }

    /// 4D dot product.
    pub fn dot(self, o: Quat) -> f32 {
        self.w * o.w + self.x * o.x + self.y * o.y + self.z * o.z
    }

    /// Scaled back to unit length (guards against drift from repeated products).
    pub fn normalized(self) -> Quat {
        Quat::from_wxyz(self.to_wxyz()).unwrap_or(Quat::IDENTITY)
    }

    /// Rotate a vector.
    pub fn rotate(self, v: Vec3) -> Vec3 {
        let u = [self.x, self.y, self.z];
        let t = cross(u, v);
        let t = [2.0 * t[0], 2.0 * t[1], 2.0 * t[2]];
        let c = cross(u, t);
        [
            v[0] + self.w * t[0] + c[0],
            v[1] + self.w * t[1] + c[1],
            v[2] + self.w * t[2] + c[2],
        ]
    }

    /// Rotation matrix, row major (`m[row][col]`).
    pub fn to_matrix(self) -> [[f32; 3]; 3] {
        let Quat { w, x, y, z } = self;
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - w * z),
                2.0 * (x * z + w * y),
            ],
            [
                2.0 * (x * y + w * z),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - w * x),
            ],
            [
                2.0 * (x * z - w * y),
                2.0 * (y * z + w * x),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ]
    }

    /// Angle of this rotation in radians, in `[0, pi]`.
    pub fn angle(self) -> f32 {
        2.0 * self.w.abs().clamp(0.0, 1.0).acos()
    }

    /// Spherical interpolation from `self` (at 0) to `o` (at 1) along the
    /// shorter arc.
    pub fn slerp(self, o: Quat, t: f32) -> Quat {
        let mut o = o;
        let mut d = self.dot(o);
        if d < 0.0 {
            o = Quat {
                w: -o.w,
                x: -o.x,
                y: -o.y,
                z: -o.z,
            };
            d = -d;
        }
        if d > 0.9995 {
            return Quat {
                w: self.w + (o.w - self.w) * t,
                x: self.x + (o.x - self.x) * t,
                y: self.y + (o.y - self.y) * t,
                z: self.z + (o.z - self.z) * t,
            }
            .normalized();
        }
        let theta = d.clamp(-1.0, 1.0).acos();
        let s = theta.sin();
        let a = ((1.0 - t) * theta).sin() / s;
        let b = (t * theta).sin() / s;
        Quat {
            w: a * self.w + b * o.w,
            x: a * self.x + b * o.x,
            y: a * self.y + b * o.y,
            z: a * self.z + b * o.z,
        }
    }

    /// Signed angle (radians, in `(-pi, pi]`) of the twist of this rotation
    /// about the unit vector `axis`, from the swing-twist decomposition
    /// `self = swing * twist`.
    pub fn twist_angle(self, axis: Vec3) -> f32 {
        let p = dot([self.x, self.y, self.z], axis);
        let a = 2.0 * p.atan2(self.w);
        // Bring into (-pi, pi].
        if a > std::f32::consts::PI {
            a - 2.0 * std::f32::consts::PI
        } else if a <= -std::f32::consts::PI {
            a + 2.0 * std::f32::consts::PI
        } else {
            a
        }
    }

    /// Split into `(swing, twist_angle)` with `self = swing * twist`, where
    /// `twist` turns `twist_angle` radians about `axis` and `swing` turns
    /// about an axis at right angles to it.
    pub fn swing_twist(self, axis: Vec3) -> (Quat, f32) {
        let angle = self.twist_angle(axis);
        let twist = Quat::from_axis_angle(axis, angle);
        ((self * twist.inverse()).normalized(), angle)
    }

    /// Average of nearby rotations (sign-aligned component mean, then scaled
    /// to unit length). Good for the still segments used in calibration.
    pub fn mean(qs: &[Quat]) -> Option<Quat> {
        let first = *qs.first()?;
        let mut acc = [0.0f32; 4];
        for q in qs {
            let q = if q.dot(first) < 0.0 {
                Quat {
                    w: -q.w,
                    x: -q.x,
                    y: -q.y,
                    z: -q.z,
                }
            } else {
                *q
            };
            acc[0] += q.w;
            acc[1] += q.x;
            acc[2] += q.y;
            acc[3] += q.z;
        }
        Quat::from_wxyz(acc)
    }
}

impl Mul for Quat {
    type Output = Quat;

    fn mul(self, o: Quat) -> Quat {
        Quat {
            w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::FRAC_PI_2;

    fn close(a: Vec3, b: Vec3) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-5)
    }

    #[test]
    fn rotates_x_to_y_about_z() {
        let q = Quat::from_axis_angle([0.0, 0.0, 1.0], FRAC_PI_2);
        assert!(close(q.rotate([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]));
    }

    #[test]
    fn product_applies_right_then_left() {
        let a = Quat::from_axis_angle([0.0, 0.0, 1.0], FRAC_PI_2);
        let b = Quat::from_axis_angle([1.0, 0.0, 0.0], FRAC_PI_2);
        let v = [0.0, 1.0, 0.0];
        assert!(close((a * b).rotate(v), a.rotate(b.rotate(v))));
    }

    #[test]
    fn swing_twist_recovers_both_parts() {
        let twist = Quat::from_axis_angle([1.0, 0.0, 0.0], 0.7);
        let swing = Quat::from_axis_angle([0.0, 0.0, 1.0], -0.3);
        let (s, a) = (swing * twist).swing_twist([1.0, 0.0, 0.0]);
        assert!((a - 0.7).abs() < 1e-5);
        assert!((s.twist_angle([0.0, 0.0, 1.0]) + 0.3).abs() < 1e-5);
    }

    #[test]
    fn slerp_halfway() {
        let a = Quat::IDENTITY;
        let b = Quat::from_axis_angle([0.0, 1.0, 0.0], 1.0);
        let m = a.slerp(b, 0.5);
        assert!((m.angle() - 0.5).abs() < 1e-5);
        // Takes the short way even when the sign is flipped.
        let neg = Quat {
            w: -b.w,
            x: -b.x,
            y: -b.y,
            z: -b.z,
        };
        assert!((a.slerp(neg, 0.5).angle() - 0.5).abs() < 1e-5);
    }

    #[test]
    fn rotation_vector_round_trip() {
        let v = [0.2, -0.4, 0.1];
        let back = Quat::from_rotation_vector(v).to_rotation_vector();
        assert!(close(v, back));
    }

    #[test]
    fn rejects_zero_quaternion() {
        assert!(Quat::from_wxyz([0.0; 4]).is_none());
        assert!(Quat::from_wxyz([f32::NAN, 0.0, 0.0, 1.0]).is_none());
    }
}
