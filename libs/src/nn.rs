use ndarray::{s, Array, Array1, Array2};
use ort::session::Session;
use serde::Deserialize;
use libm::{atan2f, cosf, sinf, sqrtf};
use std::time::Instant;

// --- Physical Constants and Model Configuration ---
pub const CABLE_LENGTH_MIN: f32 = 54.0;
pub const CABLE_LENGTH_MAX: f32 = 104.0;
pub const RIGID_CONNECTOR_LENGTH: f32 = 34.0;

#[derive(Deserialize, Debug, Clone)]
pub struct Scalers {
    pub x_mean: Vec<f32>, pub x_scale: Vec<f32>,
    pub y_mean: Vec<f32>, pub y_scale: Vec<f32>,
}

// --- Core Kinematic Models ---

/// Physical model for a single segment (PCC). (Original logic preserved)
pub fn mpcr_forward(inputs: Vec<f32>) -> Vec<f32> {
    let (l1, l2, l3) = (inputs[0] / 1000.0, inputs[1] / 1000.0, inputs[2] / 1000.0);
    let (r, c_n, bottom_h, top_h) = (34.6e-3, 6.0, 38e-3, 42e-3);
    let (a1, a2, a3) = (std::f32::consts::PI / 2.0, std::f32::consts::PI * 7.0 / 6.0, std::f32::consts::PI * 11.0 / 6.0);

    if (l1 - l2).abs() < 1e-4 && (l1 - l3).abs() < 1e-4 {
        return vec![0.0, 0.0, (l1 + bottom_h + top_h) * 1000.0];
    }

    let k = (l1 - l2) / (l1 - l3);
    let phi = atan2f(k + 1.0, 1.73205 * (k - 1.0));
    let mut rho = r * (l1 * cosf(a2 - phi) - l2 * cosf(a1 - phi)) / (l1 - l2);
    if rho.is_infinite() || rho.is_nan() {
        rho = r * (l1 * cosf(a3 - phi) - l3 * cosf(a1 - phi)) / (l1 - l3);
    }
    
    let sin_theta_over_cn = (l1 / (2.0 * c_n * (rho - r * cosf(a1 - phi)))).clamp(-1.0, 1.0);
    let theta = 2.0 * c_n * libm::asinf(sin_theta_over_cn);
    
    vec![
        (rho * phi.cos() * (1.0 - theta.cos()) + top_h * theta.sin() * phi.cos()) * 1000.0,
        (rho * phi.sin() * (1.0 - theta.cos()) + top_h * theta.sin() * phi.sin()) * 1000.0,
        (rho * theta.sin() + top_h * theta.cos() + bottom_h) * 1000.0,
    ]
}

/// Generic linear system solver using Gaussian Elimination.
fn solve_linear_system(a: &Array2<f32>, b: &Array1<f32>) -> Vec<f32> {
    let n = b.len();
    let mut aug = Array2::<f32>::zeros((n, n + 1));
    aug.slice_mut(s![.., 0..n]).assign(a);
    aug.slice_mut(s![.., n]).assign(b);

    for k in 0..n { // Forward elimination with partial pivoting
        let mut max_row = k;
        for i in k + 1..n {
            if aug[[i, k]].abs() > aug[[max_row, k]].abs() { max_row = i; }
        }
        if max_row != k {
            let (mut row_k, mut row_max) = aug.multi_slice_mut((s![k, ..], s![max_row, ..]));
            ndarray::Zip::from(&mut row_k).and(&mut row_max).for_each(std::mem::swap);
        }

        if aug[[k, k]].abs() < 1e-12 { return vec![0.0; n]; }

        for i in k + 1..n {
            let factor = aug[[i, k]] / aug[[k, k]];
            let (row_k, mut row_i) = aug.multi_slice_mut((s![k, ..], s![i, ..]));
            row_i.scaled_add(-factor, &row_k);
        }
    }

    let mut x = vec![0.0; n]; // Back substitution
    for i in (0..n).rev() {
        let mut sum = aug[[i, n]];
        for j in i + 1..n { sum -= aug[[i, j]] * x[j]; }
        x[i] = sum / aug[[i, i]];
    }
    x
}

// --- Single Segment Robot ---

pub struct SingleSegment<'a> {
    pub scalers: &'a Scalers,
    pub model: &'a Session,
}

impl<'a> SingleSegment<'a> {
    pub fn new(scalers: &'a Scalers, model: &'a Session) -> Self { Self { scalers, model } }

    fn normalize(&self, input: &Vec<f32>) -> Vec<f32> {
        input.iter().zip(&self.scalers.x_mean).zip(&self.scalers.x_scale)
            .map(|((&x, &m), &s)| (x - m) / s).collect()
    }

    fn unnormalize(&self, output: &Vec<f32>) -> Vec<f32> {
        output.iter().zip(&self.scalers.y_mean).zip(&self.scalers.y_scale)
            .map(|((&y, &m), &s)| y * s + m).collect()
    }

    pub fn forward_kinematics(&self, cable_lengths: &Vec<f32>) -> Vec<f32> {
        let pcc_output = mpcr_forward(cable_lengths.clone());
        let input_scaled = self.normalize(cable_lengths);
        let input_array = Array::from_shape_vec((1, 3), input_scaled).unwrap();
        let outputs = self.model.run(ort::inputs![input_array].unwrap()).unwrap();
        let residual_scaled: Vec<f32> = outputs["residual"].try_extract_tensor::<f32>().unwrap().view().iter().cloned().collect();
        let residual = self.unnormalize(&residual_scaled);
        pcc_output.iter().zip(residual.iter()).map(|(a, b)| a + b).collect()
    }

    pub fn forward_orientation(&self, l: &Vec<f32>) -> Array2<f32> {
        let expr = l[0] * l[0] + l[1] * l[1] + l[2] * l[2] - l[0] * l[1] - l[0] * l[2] - l[1] * l[2];
        let beta = if expr > 0.0 { 2.0 * expr.sqrt() / (3.0 * 20.0 * sqrtf(3.0)) } else { 0.0 };
        let phi = -atan2f(3.0 * (l[1] - l[2]), sqrtf(3.0) * (l[1] + l[2] - 2.0 * l[0]));
        let (c_b, s_b, c_p, s_p) = (cosf(beta), sinf(beta), cosf(phi), sinf(phi));
        Array::from_shape_vec((3, 3), vec![
            c_b * c_p * c_p + s_p * s_p, (c_b - 1.0) * c_p * s_p,   s_b * c_p,
            (c_b - 1.0) * c_p * s_p,   c_b * s_p * s_p + c_p * c_p, s_b * s_p,
            -s_b * c_p,                -s_b * s_p,                  c_b,
        ]).unwrap()
    }

    pub fn compute_position_jacobian(&self, cable_lengths: &Vec<f32>, eps: f32) -> Array2<f32> {
        let mut jacobian = Array2::zeros((3, 3));
        for i in 0..3 {
            let (mut l_p, mut l_m) = (cable_lengths.clone(), cable_lengths.clone());
            l_p[i] += eps; l_m[i] -= eps;
            let (pos_p, pos_m) = (self.forward_kinematics(&l_p), self.forward_kinematics(&l_m));
            for j in 0..3 { jacobian[[j, i]] = (pos_p[j] - pos_m[j]) / (2.0 * eps); }
        }
        jacobian
    }
    
    pub fn solve_ik(&self, target_pos: &Vec<f32>, initial_guess: &Vec<f32>) -> Vec<f32> {
        let mut lengths = initial_guess.clone();
        let mut best_lengths = lengths.clone();
        let mut best_error = f32::INFINITY;

        for iter in 0..150 {
            lengths.iter_mut().for_each(|l| *l = l.clamp(CABLE_LENGTH_MIN, CABLE_LENGTH_MAX));
            
            let current_pos = self.forward_kinematics(&lengths);
            let error_vec: Vec<f32> = target_pos.iter().zip(&current_pos).map(|(t, c)| t - c).collect();
            let error_norm = error_vec.iter().map(|&e| e * e).sum::<f32>().sqrt();

            if error_norm < best_error {
                best_error = error_norm;
                best_lengths = lengths.clone();
            }
            if error_norm < 0.1 { return lengths; }
            if iter > 20 && error_norm > 2.0 * best_error { break; }

            let jacobian = self.compute_position_jacobian(&lengths, 0.01);
            let jt = jacobian.t();
            let mut jtj = jt.dot(&jacobian);
            jtj.diag_mut().iter_mut().for_each(|d| *d += 1e-6); // Damping

            let step = solve_linear_system(&jtj, &jt.dot(&Array1::from(error_vec)));
            lengths.iter_mut().zip(step).for_each(|(l, s)| *l += s * 0.8);
        }
        best_lengths
    }
}

// --- Two-Segment Robot ---

pub struct TwoSegmentRobot<'a> {
    pub segment1: SingleSegment<'a>,
    pub segment2: SingleSegment<'a>,
}

impl<'a> TwoSegmentRobot<'a> {
    pub fn new(scalers: &'a Scalers, model: &'a Session) -> Self {
        Self { segment1: SingleSegment::new(scalers, model), segment2: SingleSegment::new(scalers, model) }
    }

    fn create_transform(rot: &Array2<f32>, pos: &Vec<f32>) -> Array2<f32> {
        let mut trs = Array2::eye(4);
        trs.slice_mut(s![0..3, 0..3]).assign(rot);
        trs.slice_mut(s![0..3, 3]).assign(&Array1::from(pos.clone()));
        trs
    }

    pub fn forward_kinematics(&self, l1: &Vec<f32>, l2: &Vec<f32>) -> Vec<f32> {
        let (pos1, rot1) = (self.segment1.forward_kinematics(l1), self.segment1.forward_orientation(l1));
        let (pos2, rot2) = (self.segment2.forward_kinematics(l2), self.segment2.forward_orientation(l2));

        let ext1 = rot1.dot(&Array1::from(vec![0.0, 0.0, -8.0]));
        let pos1_adj: Vec<f32> = pos1.iter().zip(ext1.iter()).map(|(p, e)| p + e).collect();
        let pos2_adj: Vec<f32> = pos2.iter().zip(&[0.0, 0.0, -4.0]).map(|(p, e)| p + e).collect();

        let trs1 = Self::create_transform(&rot1, &pos1_adj);
        let trs2 = Self::create_transform(&rot2, &pos2_adj);
        let trs_final = trs1.dot(&trs2);

        [trs_final.slice(s![0..3, 3]).to_vec(), trs_final.slice(s![0..3, 2]).to_vec()].concat()
    }

    pub fn compute_jacobian(&self, l1: &Vec<f32>, l2: &Vec<f32>, eps: f32) -> Array2<f32> {
        let mut jacobian = Array2::zeros((6, 6));
        let mut combined = l1.clone(); combined.extend(l2.clone());

        for i in 0..6 {
            let (mut l_p, mut l_m) = (combined.clone(), combined.clone());
            l_p[i] += eps; l_m[i] -= eps;
            let (p_plus, p_minus) = (l_p.split_at(3), l_m.split_at(3));
            let pose_p = self.forward_kinematics(&p_plus.0.to_vec(), &p_plus.1.to_vec());
            let pose_m = self.forward_kinematics(&p_minus.0.to_vec(), &p_minus.1.to_vec());
            for j in 0..6 { jacobian[[j, i]] = (pose_p[j] - pose_m[j]) / (2.0 * eps); }
        }
        jacobian
    }
}

// --- Jacobian-Based Inverse Kinematics Solver ---

pub struct JacobianSolver<'a> {
    robot: &'a TwoSegmentRobot<'a>,
    max_iterations: usize,
    pos_tol: f32, ori_tol: f32,
    lambda_init: f32, lambda_factor: f32, lambda_min: f32, lambda_max: f32,
}

impl<'a> JacobianSolver<'a> {
    pub fn new(robot: &'a TwoSegmentRobot) -> Self {
        Self { robot, max_iterations: 200, pos_tol: 0.1, ori_tol: 0.01, lambda_init: 0.1, lambda_factor: 2.0, lambda_min: 1e-6, lambda_max: 1000.0 }
    }

    fn compute_error(&self, current_lengths: &Vec<f32>, target_pose: &Vec<f32>) -> (Vec<f32>, f32) {
        let (l1, l2) = current_lengths.split_at(3);
        let current_pose = self.robot.forward_kinematics(&l1.to_vec(), &l2.to_vec());
        let error: Vec<f32> = target_pose.iter().zip(current_pose).enumerate()
            .map(|(i, (t, c))| (t - c) * if i >= 3 { 10.0 } else { 1.0 }).collect();
        let norm = error.iter().map(|&e| e * e).sum::<f32>().sqrt();
        (error, norm)
    }

    pub fn solve_ik(&self, target_pose: &Vec<f32>, initial_guess: &Vec<f32>) -> Vec<f32> {
        let mut lengths = initial_guess.clone();
        let mut best_lengths = lengths.clone();
        let mut best_error = f32::INFINITY;
        let mut lambda = self.lambda_init;

        for _ in 0..self.max_iterations {
            lengths.iter_mut().for_each(|l| *l = l.clamp(CABLE_LENGTH_MIN, CABLE_LENGTH_MAX));
            
            let (error_vec, error_norm) = self.compute_error(&lengths, target_pose);

            if error_norm < best_error {
                best_error = error_norm;
                best_lengths = lengths.clone();
            }

            let pos_err = (error_vec[0].powi(2) + error_vec[1].powi(2) + error_vec[2].powi(2)).sqrt();
            let ori_err = (error_vec[3].powi(2) + error_vec[4].powi(2) + error_vec[5].powi(2)).sqrt() / 10.0;
            if pos_err < self.pos_tol && ori_err < self.ori_tol { return lengths; }

            let (l1, l2) = lengths.split_at(3);
            let jacobian = self.robot.compute_jacobian(&l1.to_vec(), &l2.to_vec(), 0.01);
            
            // Levenberg-Marquardt Step
            let jt = jacobian.t();
            let jtj = jt.dot(&jacobian);
            let mut damped_jtj = jtj.clone();
            for i in 0..6 { damped_jtj[[i, i]] += lambda * jtj[[i, i]].max(1e-6); }
            let step = solve_linear_system(&damped_jtj, &jt.dot(&Array1::from(error_vec)));
            
            let new_lengths: Vec<f32> = lengths.iter().zip(&step).map(|(l, s)| l + s).collect();
            let (_, new_error_norm) = self.compute_error(&new_lengths, target_pose);

            if new_error_norm < error_norm {
                lengths = new_lengths;
                lambda = (lambda / self.lambda_factor).max(self.lambda_min);
            } else {
                lambda = (lambda * self.lambda_factor).min(self.lambda_max);
                if lambda >= self.lambda_max { break; }
            }
        }
        best_lengths
    }
}

// --- Solution Reporting and Test Functions ---

pub struct IKSolutionResult {
    pub position_error: f32, pub orientation_error: f32, pub solve_time_ms: f32,
    pub target_pose: Vec<f32>, pub solution_lengths: Vec<f32>, pub achieved_pose: Vec<f32>,
}

impl IKSolutionResult {
    pub fn new(target: Vec<f32>, solution: Vec<f32>, achieved: Vec<f32>, time: f32) -> Self {
        let pos_err = ((target[0]-achieved[0]).powi(2) + (target[1]-achieved[1]).powi(2) + (target[2]-achieved[2]).powi(2)).sqrt();
        let ori_err = if target.len() >= 6 { ((target[3]-achieved[3]).powi(2) + (target[4]-achieved[4]).powi(2) + (target[5]-achieved[5]).powi(2)).sqrt() } else { 0.0 };
        Self { position_error: pos_err, orientation_error: ori_err, solve_time_ms: time, target_pose: target, solution_lengths: solution, achieved_pose: achieved }
    }

    pub fn print_summary(&self) {
        let is_single = self.solution_lengths.len() == 3;
        let p = &self.target_pose;
        let a = &self.achieved_pose;
        let l = &self.solution_lengths;

        println!("IK Solution Summary ({} Segment)", if is_single { "Single" } else { "Two" });
        if is_single {
            println!("Target:   [{:6.1}, {:6.1}, {:6.1}]", p[0], p[1], p[2]);
            println!("Achieved: [{:6.1}, {:6.1}, {:6.1}]", a[0], a[1], a[2]);
            println!("Solution: [{:5.1}, {:5.1}, {:5.1}]", l[0], l[1], l[2]);
        } else {
            println!("Target:   [{:6.1}, {:6.1}, {:6.1}] [{:5.2}, {:5.2}, {:5.2}]", p[0], p[1], p[2], p[3], p[4], p[5]);
            println!("Achieved: [{:6.1}, {:6.1}, {:6.1}] [{:5.2}, {:5.2}, {:5.2}]", a[0], a[1], a[2], a[3], a[4], a[5]);
            println!("Solution: [{:5.1}, {:5.1}, {:5.1}] [{:5.1}, {:5.1}, {:5.1}]", l[0], l[1], l[2], l[3], l[4], l[5]);
        }
        println!("Errors:   Position: {:6.3}mm, Orientation: {:6.4}rad", self.position_error, self.orientation_error);
        
        let pos_ok = self.position_error < 1.0;
        let ori_ok = self.orientation_error < if is_single { 0.1 } else { 0.05 };
        let time_ok = self.solve_time_ms < 100.0;
        println!("Status:   Pos: {}, Ori: {}, Time: {} -> Overall: {}\n",
            if pos_ok { "✓" } else { "✗" }, if ori_ok { "✓" } else { "✗" }, if time_ok { "✓" } else { "✗" },
            if pos_ok && ori_ok && time_ok { "✓ PASS" } else { "✗ FAIL" });
    }
}

// Main optimization function for a single segment
pub fn optimize_nn(target: &Vec<f32>, initial_guess: &Vec<f32>) -> Vec<f32> {
    let model = Session::builder().unwrap().commit_from_file("libs/residual_model.onnx").unwrap();
    let scalers: Scalers = serde_json::from_reader(std::fs::File::open("libs/scalers.json").unwrap()).unwrap();
    let segment = SingleSegment::new(&scalers, &model);
    
    let start_time = Instant::now();
    let solution = segment.solve_ik(&target.iter().take(3).cloned().collect(), initial_guess);
    let elapsed_ms = start_time.elapsed().as_millis() as f32;

    let achieved_pos = segment.forward_kinematics(&solution);
    let rot = segment.forward_orientation(&solution);
    let achieved_pose = [achieved_pos, vec![rot[[0, 2]], rot[[1, 2]], rot[[2, 2]]]].concat();
    
    let result = IKSolutionResult::new(target.clone(), solution.clone(), achieved_pose, elapsed_ms);
    #[cfg(debug_assertions)] result.print_summary();
    solution
}

// Main optimization function for two segments
pub fn optimize_nn2(target: &Vec<f32>, initial_guess: &Vec<f32>) -> Vec<f32> {
    let model = Session::builder().unwrap().commit_from_file("libs/residual_model.onnx").unwrap();
    let scalers: Scalers = serde_json::from_reader(std::fs::File::open("libs/scalers.json").unwrap()).unwrap();
    let robot = TwoSegmentRobot::new(&scalers, &model);
    let solver = JacobianSolver::new(&robot);

    let start_time = Instant::now();
    let solution = solver.solve_ik(target, initial_guess);
    let elapsed_ms = start_time.elapsed().as_millis() as f32;
    
    let (l1, l2) = solution.split_at(3);
    let achieved_pose = robot.forward_kinematics(&l1.to_vec(), &l2.to_vec());
    
    let result = IKSolutionResult::new(target.clone(), solution.clone(), achieved_pose, elapsed_ms);
    result.print_summary();
    solution
}