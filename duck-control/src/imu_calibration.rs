//! Infer sensor-to-body mounting from three stationary gravity directions.
use crate::io::Result;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct MountSamples {
    pub upright: Option<[f64; 3]>,
    pub forward: Option<[f64; 3]>,
    pub left: Option<[f64; 3]>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MountPose {
    Upright,
    Forward,
    Left,
}

impl MountSamples {
    /// Record a stationary sensor-frame gravity direction. Earlier recaptures clear
    /// dependent poses; rejected captures leave the previous samples untouched.
    pub fn record(&mut self, pose: MountPose, gravity: [f64; 3]) -> Result<()> {
        let gravity = normalize_gravity(gravity)?;
        match pose {
            MountPose::Upright => {
                self.upright = Some(gravity);
                self.forward = None;
                self.left = None;
            }
            MountPose::Forward => {
                let upright = required(self.upright, "capture upright first")?;
                basis(upright, gravity)?;
                self.forward = Some(gravity);
                self.left = None;
            }
            MountPose::Left => {
                let mut candidate = self.clone();
                candidate.left = Some(gravity);
                candidate.infer_mount()?;
                self.left = Some(gravity);
            }
        }
        Ok(())
    }

    /// Return a normalized scalar-first quaternion rotating sensor vectors into
    /// body coordinates (+X forward, +Y left, +Z up). Gravity determines relative
    /// mounting only: no absolute world heading is required or inferred.
    pub fn infer_mount(&self) -> Result<[f64; 4]> {
        let upright = required(self.upright, "capture upright first")?;
        let forward = required(self.forward, "capture forward tilt first")?;
        let left = required(self.left, "capture left tilt first")?;
        let rows = basis(upright, forward)?;
        let angle = dot(upright, left).clamp(-1., 1.).acos();
        check_tilt(angle, 15., "left tilt must be between 15 and 75 degrees")?;
        // Ignore the vertical component, and tolerate some forward lean while
        // requiring the left gesture to confirm the inferred handedness.
        let lateral_alignment = dot(left, rows[1]) / angle.sin();
        if lateral_alignment < 0.7 {
            return Err(invalid(
                "left tilt does not confirm the forward capture; repeat forward and left tilts",
            ));
        }
        Ok(matrix_quaternion(rows))
    }
}

fn invalid(message: &str) -> crate::io::IoError {
    crate::io::IoError::Calibration(format!("IMU mounting: {message}"))
}

fn normalize_gravity(v: [f64; 3]) -> Result<[f64; 3]> {
    let norm = dot(v, v).sqrt();
    if !v.into_iter().all(f64::is_finite) || !(0.5..=1.5).contains(&norm) {
        return Err(invalid(
            "gravity must be finite and approximately unit length",
        ));
    }
    Ok(v.map(|x| x / norm))
}

fn required(value: Option<[f64; 3]>, message: &str) -> Result<[f64; 3]> {
    normalize_gravity(value.ok_or_else(|| invalid(message))?)
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter().zip(b).map(|(a, b)| a * b).sum()
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn check_tilt(angle: f64, minimum: f64, message: &str) -> Result<()> {
    if angle < minimum.to_radians() - 1e-9 || angle > 75_f64.to_radians() + 1e-9 {
        return Err(invalid(message));
    }
    Ok(())
}

fn basis(upright: [f64; 3], forward: [f64; 3]) -> Result<[[f64; 3]; 3]> {
    let upright = normalize_gravity(upright)?;
    let forward = normalize_gravity(forward)?;
    let projection = dot(forward, upright).clamp(-1., 1.);
    check_tilt(
        projection.acos(),
        20.,
        "forward tilt must be between 20 and 75 degrees",
    )?;
    let horizontal = std::array::from_fn(|i| forward[i] - projection * upright[i]);
    let norm = dot(horizontal, horizontal).sqrt();
    let raw_forward = horizontal.map(|x| x / norm);
    let raw_up = upright.map(|x| -x);
    let raw_left = cross(raw_up, raw_forward);
    Ok([raw_forward, raw_left, raw_up])
}

// Largest-component conversion remains well-conditioned for rotations near 180°.
fn matrix_quaternion(m: [[f64; 3]; 3]) -> [f64; 4] {
    let candidates = [
        1. + m[0][0] + m[1][1] + m[2][2],
        1. + m[0][0] - m[1][1] - m[2][2],
        1. - m[0][0] + m[1][1] - m[2][2],
        1. - m[0][0] - m[1][1] + m[2][2],
    ];
    let largest = (0..4)
        .max_by(|&a, &b| candidates[a].total_cmp(&candidates[b]))
        .unwrap();
    let component = candidates[largest].max(0.).sqrt() / 2.;
    let divisor = 4. * component;
    let mut q = match largest {
        0 => [
            component,
            (m[2][1] - m[1][2]) / divisor,
            (m[0][2] - m[2][0]) / divisor,
            (m[1][0] - m[0][1]) / divisor,
        ],
        1 => [
            (m[2][1] - m[1][2]) / divisor,
            component,
            (m[0][1] + m[1][0]) / divisor,
            (m[0][2] + m[2][0]) / divisor,
        ],
        2 => [
            (m[0][2] - m[2][0]) / divisor,
            (m[0][1] + m[1][0]) / divisor,
            component,
            (m[1][2] + m[2][1]) / divisor,
        ],
        _ => [
            (m[1][0] - m[0][1]) / divisor,
            (m[0][2] + m[2][0]) / divisor,
            (m[1][2] + m[2][1]) / divisor,
            component,
        ],
    };
    let norm = q.into_iter().map(|x| x * x).sum::<f64>().sqrt();
    let sign = if q[0] < 0. { -1. } else { 1. };
    for value in &mut q {
        *value *= sign / norm;
    }
    q
}

#[cfg(test)]
mod tests {
    use super::*;
    fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
        a.into_iter().zip(b).map(|(a, b)| a * b).sum()
    }
    fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    }
    fn sensor(rows: [[f64; 3]; 3], body: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| (0..3).map(|j| rows[j][i] * body[j]).sum())
    }
    fn rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
        let t = cross([q[1], q[2], q[3]], v).map(|x| 2. * x);
        let c = cross([q[1], q[2], q[3]], t);
        std::array::from_fn(|i| v[i] + q[0] * t[i] + c[i])
    }
    fn capture(rows: [[f64; 3]; 3]) -> MountSamples {
        let mut samples = MountSamples::default();
        samples
            .record(MountPose::Upright, sensor(rows, [0., 0., -1.]))
            .unwrap();
        samples
            .record(MountPose::Forward, sensor(rows, [0.6, 0., -0.8]))
            .unwrap();
        samples
            .record(MountPose::Left, sensor(rows, [0.12, 0.6, -0.790949]))
            .unwrap();
        samples
    }
    #[test]
    fn infers_all_24_proper_axis_mounts() {
        let axes = [
            [1., 0., 0.],
            [-1., 0., 0.],
            [0., 1., 0.],
            [0., -1., 0.],
            [0., 0., 1.],
            [0., 0., -1.],
        ];
        let mut count = 0;
        for f in axes {
            for l in axes {
                if dot(f, l) != 0. {
                    continue;
                }
                let rows = [f, l, cross(f, l)];
                let samples = capture(rows);
                let q = samples.infer_mount().unwrap();
                assert!(
                    (dot([q[1], q[2], q[3]], [q[1], q[2], q[3]]) + q[0] * q[0] - 1.).abs() < 1e-10
                );
                for (i, axis) in axes.into_iter().step_by(2).enumerate() {
                    let actual = rotate(q, sensor(rows, axis));
                    for (j, value) in actual.into_iter().enumerate() {
                        assert!((value - if i == j { 1. } else { 0. }).abs() < 1e-9);
                    }
                }
                count += 1;
            }
        }
        assert_eq!(count, 24);
    }
    #[test]
    fn infers_arbitrary_mounts_with_small_capture_noise() {
        for angle in [0.13_f64, 0.7, 1.9, 3.13] {
            let axis = [1. / 3., 2. / 3., 2. / 3.];
            let q = [
                (angle / 2.).cos(),
                axis[0] * (angle / 2.).sin(),
                axis[1] * (angle / 2.).sin(),
                axis[2] * (angle / 2.).sin(),
            ];
            let rows = std::array::from_fn(|i| {
                let mut v = [0.; 3];
                v[i] = 1.;
                rotate([q[0], -q[1], -q[2], -q[3]], v)
            });
            let mut samples = capture(rows);
            samples.upright.as_mut().unwrap()[0] += 0.002;
            samples.forward.as_mut().unwrap()[1] -= 0.003;
            let inferred = samples.infer_mount().unwrap();
            let agreement = inferred
                .into_iter()
                .zip(q)
                .map(|(a, b)| a * b)
                .sum::<f64>()
                .abs();
            assert!(agreement > 0.9999, "{agreement}");
        }
    }
    #[test]
    fn accepts_real_captures_and_recovers_cyclic_mount() {
        let samples = MountSamples {
            upright: Some([0.006649, -0.999967, 0.004673]),
            forward: Some([0.038439, -0.557252, 0.829453]),
            left: Some([0.541338, -0.796078, 0.270577]),
        };
        let q = samples.infer_mount().unwrap();
        assert!(q.into_iter().all(|x| (x - 0.5).abs() < 0.03), "{q:?}");
    }
    #[test]
    fn rejects_incomplete_invalid_and_inconsistent_captures() {
        assert!(MountSamples::default().infer_mount().is_err());
        let base = capture([[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]);
        for bad in [
            [f64::NAN, 0., -1.],
            [f64::INFINITY, 0., -1.],
            [0.; 3],
            [0., 0., -10.],
        ] {
            let mut samples = base.clone();
            samples.upright = Some(bad);
            assert!(samples.infer_mount().is_err());
        }
        for bad in [
            [0., 0., -1.],
            [0.1, 0., -0.994987],
            [1., 0., 0.],
            [0., 0.6, -0.8],
        ] {
            let mut samples = base.clone();
            samples.forward = Some(bad);
            assert!(samples.infer_mount().is_err(), "{bad:?}");
        }
        for bad in [
            [0., -0.6, -0.8],
            [0.6, 0., -0.8],
            [0., 0.1, -0.994987],
            [0., 1., 0.],
            [0.6, 0.2, -0.774597],
        ] {
            let mut samples = base.clone();
            samples.left = Some(bad);
            assert!(samples.infer_mount().is_err(), "{bad:?}");
        }
        let mut backward = base;
        backward.forward = Some([-0.6, 0., -0.8]);
        assert!(backward.infer_mount().is_err());
    }
    #[test]
    fn record_checks_sequence_normalizes_and_invalidates_later_samples() {
        let mut samples = MountSamples::default();
        assert!(samples.record(MountPose::Forward, [0.6, 0., -0.8]).is_err());
        assert!(samples.record(MountPose::Left, [0., 0.6, -0.8]).is_err());
        samples.record(MountPose::Upright, [0., 0., -1.2]).unwrap();
        assert_eq!(samples.upright, Some([0., 0., -1.]));
        samples.record(MountPose::Forward, [0.6, 0., -0.8]).unwrap();
        assert!(samples.record(MountPose::Left, [0., -0.6, -0.8]).is_err());
        samples.record(MountPose::Left, [0., 0.6, -0.8]).unwrap();
        assert!(samples.record(MountPose::Forward, [0.; 3]).is_err());
        assert!(samples.left.is_some());
        samples.record(MountPose::Forward, [0.8, 0., -0.6]).unwrap();
        assert!(samples.left.is_none());
        samples.record(MountPose::Upright, [0., 0., -1.]).unwrap();
        assert!(samples.forward.is_none());
        assert!(samples.left.is_none());
        assert_eq!(
            serde_json::to_string(&MountPose::Forward).unwrap(),
            "\"forward\""
        );
    }
}
