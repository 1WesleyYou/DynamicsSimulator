pub mod nn;

use std::f32::consts::PI;

use chrono::Utc;
use std::fs::{File, OpenOptions};
use std::io::{self, Write};
use std::path::Path;

use libm::{self};

pub mod common {
    #[derive(Clone, Copy)]

    // pub const NUM_MODULE: i32 = 2;  // todo: modify this

    pub struct board_tar {
        pub m1: f32,
        pub m2: f32,
        pub m3: f32,
    }

    impl board_tar {
        pub fn new(m1_: f32, m2_: f32, m3_: f32) -> Self {
            board_tar {
                m1: (m1_),
                m2: (m2_),
                m3: (m3_),
            }
        }
    }
}

pub mod mag_length {

    pub fn length_from_angle(x: f32) -> f32 {
        let length = -0.0004_f32 * x * x - 0.1274_f32 * x + 104.86_f32;
        // println!("Length: {}, Angle: {}", length, x / 3.1415926 * 180.0);
        length
    }
}

// Reverse Kinematic Calculation
// position -> angle
// INPUT: target absolute position [x,y,z], unit: mm
//
pub fn mpcr_kinematic(inputs: Vec<f32>) -> Vec<f32> {
    // use common::NUM_MODULE;

    const MIN: f32 = 1e-6;
    let r = 34.6e-3f32;
    let c_n = 6.0f32;
    let bottom_height = 34e-3f32; // initial height of the platform
    let top_height = 25e-3f32; // extruded height of the platform
    let phi;
    let l1: f32;
    let l2: f32;
    let l3: f32;
    let x = inputs[0] / 1000.0; // unit: m
    let y = inputs[1] / 1000.0;
    let mut z = inputs[2] / 1000.0 - bottom_height;
    if x.abs() < MIN && y.abs() < MIN {
        // both x,y too small, hard to calculate PI
        // x,y too small, then output the input[2]
        z = z - top_height;
        l1 = z * 1000.0;
        l2 = z * 1000.0;
        l3 = z * 1000.0;
        return vec![l1, l2, l3];
    }
    // get arctan(y/x), if x too small, then consider +-90 deg
    if x.abs() < MIN {
        if y < 0.0 {
            phi = -PI / 2.0;
        } else {
            phi = PI / 2.0;
        }
    } else {
        phi = libm::atan2f(y, x);
    }
    // reach the readme for more information
    let theta = solve_theta(Into::<f64>::into(x), Into::<f64>::into(y), Into::<f64>::into(z), Into::<f64>::into(top_height), Into::<f64>::into(phi));
    let x1 = x - top_height * theta.sin() * phi.cos();
    let y1 = y - top_height * theta.sin() * phi.sin();
    let z1 = z - top_height * theta.cos();

    let r1 = (x1 * x1 + y1 * y1).sqrt();

    let rho = (x1 * x1 + y1 * y1 + z1 * z1) / (2.0 * r1);

    l1 = 2.0
        * c_n
        * libm::sinf(theta / 2.0 / c_n)  // each piece has theta/c_n angle
        * (rho - r * libm::cosf(2.0 * PI / 3.0 * 0.0 + PI / 2.0 - phi));
    l2 = 2.0
        * c_n
        * libm::sinf(theta / 2.0 / c_n)
        * (rho - r * libm::cosf(2.0 * PI / 3.0 * 1.0 + PI / 2.0 - phi));
    l3 = 2.0
        * c_n
        * libm::sinf(theta / 2.0 / c_n)
        * (rho - r * libm::cosf(2.0 * PI / 3.0 * 2.0 + PI / 2.0 - phi));

    // println!("Lengths: {} {} {}", l1, l2, l3);
    // output unit: mm
    vec![l1 * 1000.0, l2 * 1000.0, l3 * 1000.0]
}

fn residual(theta: f64, x: f64, y: f64, z: f64, e: f64, phi: f64) -> f64 {
    const MIN: f64 = 1e-6;
    let x1:f64 = (x - e * theta.sin() * phi.cos()).into();
    let y1:f64 = (y - e * theta.sin() * phi.sin()).into();
    let z1:f64 = (z - e * theta.cos()).into();

    let r1:f64 = (x1 * x1 + y1 * y1).sqrt();
    if r1 < MIN {
        return theta;
    }
    let rho:f64 = (x1 * x1 + y1 * y1 + z1 * z1) / (2.0 * r1);

    // Compute the argument of acos and clamp it within [-1,1] for safety.
    let arg:f64 = 1.0 - r1 / rho;
    let arg_clamped:f64 = arg.max(-1.0).min(1.0);
    Into::<f64>::into(theta)- arg_clamped.acos()
}

fn solve_theta(x: f64, y: f64, z: f64, e: f64, phi: f64) -> f32 {
    const TOL: f64 = 1e-6;
    let max_iter = 100;
    let mut theta = std::f64::consts::FRAC_PI_4; // initial guess: π/4

    for _ in 0..max_iter {
        let f_val:f64 = residual(theta, x, y, z, e, phi).into();
        let dtheta:f64 = 1e-6 as f64;
        let f_prime:f64 = (residual(theta + dtheta, x, y, z, e, phi) - f_val) / dtheta;
        if f_prime.abs() < 1e-12 {
            break;
        }
        let delta = f_val / f_prime;
        theta -= delta;
        if delta.abs() < TOL {
            break;
        }
    }
	theta as f32
}

pub fn mpcr_orientation(rpy: Vec<f32>, length: f32) -> Vec<f32> {
    // rpy is [roll, pitch, yaw] in radians.
    // length is the center-line length (assumed to be in meters).
    let roll = rpy[0] / 180.0 * PI;
    let pitch = rpy[1] / 180.0 * PI;
    let _yaw = rpy[2] / 180.0 * PI;

    // Given the convention, we take:
    // let phi = yaw; // yaw is directly phi.

    // Compute theta from roll and pitch using: cos(theta) = cos(roll)*cos(pitch)
    let mut cos_theta = libm::cosf(roll) * libm::cosf(pitch);
    // Clamp cos_theta to the valid range [-1, 1] to avoid domain errors.
    if cos_theta > 1.0 {
        cos_theta = 1.0;
    } else if cos_theta < -1.0 {
        cos_theta = -1.0;
    }
    let theta = libm::acosf(cos_theta);

    // println!("Theta: {}", theta);

    // Optional: Verify consistency with the relation: cos(phi) = sin(roll)/sin(theta)
    // (This only makes sense when theta is not near zero.)
    let expected_cos_phi = if theta > 1e-6 {
        libm::sinf(roll) / libm::sinf(theta)
    } else {
        1.0
    };

    // println!("Phi with Y {}", libm::acosf(expected_cos_phi));

    let phi = (2.0 * PI - _yaw) + libm::acosf(expected_cos_phi) - (2.0 / 3.0 * PI);

    // Use the center-line length to compute rho:
    // Given l = rho * theta, then rho = l/theta (provided theta != 0)
    let rho = if theta > 1e-6 {
        length / 1000.0 / theta
    } else {
        0.0
    };

    // println!("{}, {}, {}", phi, theta, rho);

    // Return the mechanism orientation parameters as a vector: [rho, phi, theta].
    // rho is in the same unit as 'length' (e.g. meters), and phi, theta are in radians.
    let cos_phi = libm::cosf(phi);
    let sin_phi = libm::sinf(phi);
    let cos_theta = libm::cosf(theta);
    let sin_theta = libm::sinf(theta);
    let x = rho * cos_phi * (1.0 - cos_theta);
    let y = rho * sin_phi * (1.0 - cos_theta);
    let z = rho * sin_theta;

    if z == 0.0 {
        // essentially vertical
        return vec![0.0, 0.0, length];
    }

    // Return the computed Cartesian coordinates in millimeters.
    vec![x * 1000.0, y * 1000.0, z * 1000.0]
}

// legacy code
// not taking care of extruded height
// pub fn mpcr_kinematic(inputs: Vec<f32>) -> Vec<f32> {
//     // use common::NUM_MODULE;

//     const MIN: f32 = 1e-6;
//     let r = 34.6e-3f32;
//     let c_n = 6.0f32;
//     let phi;
//     let l1: f32;
//     let l2: f32;
//     let l3: f32;
//     let x = inputs[0] / 1000.0; // unit: m
//     let y = inputs[1] / 1000.0;
//     let mut z = inputs[2] / 1000.0;
//     if x.abs() < MIN && y.abs() < MIN {
//         // both x,y too small, hard to calculate PI
//         // x,y too small, then output the input[2]
//         z = z - top_height;
//         l1 = z * 1000.0;
//         l2 = z * 1000.0;
//         l3 = z * 1000.0;
//         return vec![l1, l2, l3];
//     }
//     // get arctan(y/x), if x too small, then consider +-90 deg
//     if x.abs() < MIN {
//         if y < 0.0 {
//             phi = -PI / 2.0;
//         } else {
//             phi = PI / 2.0;
//         }
//     } else {
//         phi = libm::atan2f(y, x);
//     }
//     // reach the readme for more information
//     let rho = (x * x + y * y + z * z) / (2.0 * libm::sqrtf(x * x + y * y));
//     let theta = libm::acosf(1.0 - libm::sqrtf(x * x + y * y) / rho) / 2.0;
//     l1 = 2.0
//         * c_n
//         * libm::sinf(theta / c_n)  // each piece has theta/c_n angle
//         * (rho - r * libm::cosf(2.0 * PI / 3.0 * 0.0 + PI / 2.0 - phi));
//     l2 = 2.0
//         * c_n
//         * libm::sinf(theta / c_n)
//         * (rho - r * libm::cosf(2.0 * PI / 3.0 * 1.0 + PI / 2.0 - phi));
//     l3 = 2.0
//         * c_n
//         * libm::sinf(theta / c_n)
//         * (rho - r * libm::cosf(2.0 * PI / 3.0 * 2.0 + PI / 2.0 - phi));

//     // println!("Lengths: {} {} {}", l1, l2, l3);
//     // output unit: mm
//     vec![l1 * 1000.0, l2 * 1000.0, l3 * 1000.0]
// }

pub fn log_motion(
    file_path: &str,
    roll: f32,
    pitch: f32,
    yaw: f32,
    actuator1: f32,
    actuator2: f32,
    actuator3: f32,
    create_new: bool,
) -> io::Result<()> {
    // Check if file exists to determine if we need to write a header
    let file_exists = Path::new(file_path).exists();

    // Open the file in append mode, create if it doesn't exist
    let mut file = if create_new || !file_exists {
        // Create or truncate the file
        let mut f = File::create(file_path)?;

        // Write the header row
        writeln!(
            f,
            "timestamp_utc,roll,pitch,yaw,actuator1,actuator2,actuator3"
        )?;
        f
    } else {
        // Open in append mode
        OpenOptions::new()
            .write(true)
            .append(true)
            .open(file_path)?
    };

    // Get current UTC timestamp as ISO 8601 / RFC 3339 format
    let timestamp = Utc::now().to_rfc3339();

    // Write the data
    writeln!(
        file,
        "{},{},{},{},{},{},{}",
        timestamp, roll, pitch, yaw, actuator1, actuator2, actuator3
    )?;

    // Ensure data is written to disk
    file.flush()?;

    Ok(())
}


// pub fn forward_kinematics(
//     L: &Vec<f32>,
// ) -> Vec<f32> {
//     pub const RIGID_LEN0: f32 = 38.0; // unit mm
//     pub const RIGID_LEN1: f32 = 47.0; // unit mm
//     pub const RIGID_LEN2: f32 = 29.0; // unit mm
//     pub const R: f32 = 34.64; // unit mm

//     let n = L.len()/3;
//     for i in 0..n {
//         let mut rho = 0.0;
//         let mut beta = 0.0;
//         let l1[i] = L[0+i];
//         let l2[i] = L[1+i];
//         let l3[i] = L[2+i];
//         let l_avg = (l1[i] + l2 + l3) / 3.0;
//         // beta
//         let mut tmp = l1 * l1 + l2 * l2 + l3 * l3 - l1 * l2 - l1 * l3 - l2 * l3;
//         if tmp < 0.0 {
//             println!("l1={}, l2={}, l3={}, tmp={}", l1, l2, l3, tmp);
//             tmp = 0.0;
//         } else {
//             beta = 2.0 * tmp.sqrt() / (3.0 * Self::R);
//         }
//         // phi
//         let phi = -((3.0 * (l2 - l3)).atan2((3.0f32.sqrt()) * (l2 + l3 - 2.0 * l1)));
//         if l_avg == 0.0 {
//             panic!("Invalid input for L2Q, l_avg is zero");
//         } else {
//             rho = beta / l_avg;
//         }
//         let mut r1 = vec![rho, phi, beta];
//     }

//     fn q2rotation_matrix(&self, input: &Vec<f32>) -> ndarray::Array2<f32> {
//         let beta = input[2];
//         let phi = input[1];
//         let a = beta.cos() * phi.cos().powi(2) + phi.sin().powi(2);
//         let b = (-1.0 + beta.cos()) * phi.cos() * phi.sin();
//         let c = phi.cos() * beta.sin();
//         let d = beta.sin() * phi.sin();
//         let e = beta.cos();
//         let f = beta.cos() * phi.sin().powi(2) + phi.cos().powi(2);

//         array![[a, b, c], [b, f, d], [-c, -d, e]]
//     }

//     fn q2displacement(&self, input: &Vec<f32>) -> Vec<f32> {
//         let rho = input[0];
//         let phi = input[1];
//         let beta = input[2];

//         if rho.abs() < 1e-6 && beta.abs() < 1e-6 {
//             vec![0.0, 0.0, 100.0]
//         } else {
//             let base = vec![
//                 (1.0 - beta.cos()) * phi.cos(),
//                 (1.0 - beta.cos()) * phi.sin(),
//                 beta.sin(),
//             ];
//             let ptr: Vec<f32> = base.iter().map(|v| v * (1.0 / rho)).collect();
//             ptr
//         }
//     }

//     fn l2trans_matrix(&self, input: &Vec<f32>) -> Array2<f32> {
//         let q = self.l2q(input);
//         let ptr = self.q2displacement(&q); // Vec<f32>, 长度 3
//         let rot = self.q2rotation_matrix(&q); // Array2<f32>, 3x3

//         // 初始化 4x4 矩阵为零
//         let mut trs = Array2::<f32>::zeros((4, 4));

//         // 填 rot 到左上角 3x3
//         for i in 0..3 {
//             for j in 0..3 {
//                 trs[[i, j]] = rot[[i, j]];
//             }
//         }

//         // 填 ptr 到第 4 列前 3 行
//         for i in 0..3 {
//             trs[[i, 3]] = ptr[i];
//         }

//         // 填最后一行
//         trs[[3, 3]] = 1.0;

//         trs
//     }
// }
