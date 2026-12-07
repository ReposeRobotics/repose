//! Vector-norm clamping and SO(3) rotation-vector helpers for Cartesian action deltas.

/// Shortens `v` to `max` along its direction; returns whether it did.
pub(super) fn limit_norm(v: &mut [f64; 3], max: f64) -> bool {
    // `hypot` does not overflow for large finite components.
    let norm = v[0].hypot(v[1]).hypot(v[2]);
    if norm > max {
        let s = max / norm;
        for x in v.iter_mut() {
            *x *= s;
        }
        true
    } else {
        false
    }
}

/// `Rz(yaw) * Ry(pitch) * Rx(roll)`.
pub(super) fn rpy_matrix(roll: f64, pitch: f64, yaw: f64) -> [[f64; 3]; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

/// Rotation vector (matrix logarithm) of a rotation matrix.
pub(super) fn rotation_vector_of(r: &[[f64; 3]; 3]) -> [f64; 3] {
    let w = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
    let cos = ((r[0][0] + r[1][1] + r[2][2] - 1.0) * 0.5).clamp(-1.0, 1.0);
    let angle = cos.acos();
    if angle < 1e-9 {
        return w.map(|x| 0.5 * x);
    }
    if core::f64::consts::PI - angle > 1e-6 {
        let k = angle / (2.0 * angle.sin());
        return w.map(|x| k * x);
    }
    // Near a half turn `w` vanishes: take the axis from the symmetric part,
    // using the largest diagonal element for conditioning.
    let mut i = 0;
    for d in 1..3 {
        if r[d][d] > r[i][i] {
            i = d;
        }
    }
    let a_i = ((r[i][i] + 1.0) * 0.5).max(0.0).sqrt();
    let mut axis = [0.0; 3];
    for (j, a) in axis.iter_mut().enumerate() {
        *a = if j == i {
            a_i
        } else {
            (r[i][j] + r[j][i]) / (4.0 * a_i)
        };
    }
    let norm = axis[0].hypot(axis[1]).hypot(axis[2]);
    // Just short of a half turn `w` still carries the sense of rotation
    // (`w = 2 sin(angle) axis`); orient the axis with it so a rotation of
    // almost -pi is not turned into one of almost +pi.
    let sense = if axis[0] * w[0] + axis[1] * w[1] + axis[2] * w[2] < 0.0 {
        -1.0
    } else {
        1.0
    };
    axis.map(|a| sense * a / norm * angle)
}
