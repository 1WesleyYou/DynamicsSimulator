use ndarray::{Array1, Array2};
use ndarray_linalg::Inverse;

//
// ============================
//  KOOPMAN OPERATOR MODULE
// ============================
// This module implements an EDMD-based Koopman trainer following Bruder’s approach.
// It uses a quadratic lifting function to approximate the nonlinear system dynamics.
pub mod koopman {
    use ndarray::{s, Array1, Array2, Axis};
    use ndarray_linalg::LeastSquaresSvd;
    use std::{
        fs::File,
        io::{self, Read, Write},
        path::Path,
        thread,
        time::Duration,
    };

    /// EDMDKoopmanTrainer collects snapshot data and computes a finite-dimensional
    /// Koopman operator using a quadratic lifting function.
    /// The lifting function is defined as: ψ(x, u) = [ x; u; x²; u² ].
    #[derive(Debug, Clone)]
    pub struct EDMDKoopmanTrainer {
        // Collected snapshot data: each tuple is (x, u, x_next) where x and u are column vectors.
        pub snapshots: Vec<(Array2<f32>, Array2<f32>, Array2<f32>)>,
        pub state_dim: usize, // n
        pub input_dim: usize, // m
        // Basis dimension: here we use a quadratic basis so that:
        //   basis_dim = 2 * (state_dim + input_dim)
        pub basis_dim: usize,
        // The Koopman operator in the lifted space (basis_dim x basis_dim)
        pub k: Option<Array2<f32>>,
    }

    impl EDMDKoopmanTrainer {
        /// Create a new EDMDKoopmanTrainer for a system with given state and input dimensions.
        pub fn new(state_dim: usize, input_dim: usize) -> Self {
            let basis_dim = 2 * (state_dim + input_dim);
            EDMDKoopmanTrainer {
                snapshots: Vec::new(),
                state_dim,
                input_dim,
                basis_dim,
                k: None,
            }
        }

        /// Lifting function: maps (x, u) to the lifted observable ψ(x, u).
        /// Our chosen basis is: ψ(x, u) = [ x; u; x²; u² ]
        pub fn lift(&self, x: &Array2<f32>, u: &Array2<f32>) -> Array2<f32> {
            let n = self.state_dim;
            let m = self.input_dim;
            let total_dim = self.basis_dim;
            let mut psi = Array2::<f32>::zeros((total_dim, 1));
            // Linear terms: state x.
            for i in 0..n {
                psi[[i, 0]] = x[[i, 0]];
            }
            // Linear terms: input u.
            for j in 0..m {
                psi[[n + j, 0]] = u[[j, 0]];
            }
            // Quadratic terms: x².
            for i in 0..n {
                psi[[n + m + i, 0]] = x[[i, 0]].powi(2);
            }
            // Quadratic terms: u².
            for j in 0..m {
                psi[[n + m + n + j, 0]] = u[[j, 0]].powi(2);
            }
            psi
        }

        /// Add a snapshot (x, u, x_next) to the training set.
        pub fn add_snapshot(&mut self, x: &Array2<f32>, u: &Array2<f32>, x_next: &Array2<f32>) {
            self.snapshots.push((x.clone(), u.clone(), x_next.clone()));
            println!("Current snapshot count: {}", self.snapshots.len());
        }

        pub fn report_snapshot_count(&self) -> i32 {
            self.snapshots.len() as i32
        }

        /// Train the Koopman operator using EDMD.
        /// It forms data matrices Ψₐ and Ψ_b from the snapshots and computes:
        ///   K = Ψ_b * pinv(Ψₐ)
        /// in the least-squares sense.
        pub fn train(&mut self) -> io::Result<()> {
            let num = self.snapshots.len();
            if num == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    "No snapshots available",
                ));
            }
            let mut psi_a = Array2::<f32>::zeros((self.basis_dim, num));
            let mut psi_b = Array2::<f32>::zeros((self.basis_dim, num));

            for (k, (x, u, x_next)) in self.snapshots.iter().enumerate() {
                let psi_current = self.lift(x, u);
                // We assume that u remains constant between x and x_next.
                let psi_next = self.lift(x_next, u);
                psi_a.slice_mut(s![.., k]).assign(&psi_current.column(0));
                psi_b.slice_mut(s![.., k]).assign(&psi_next.column(0));
            }
            // Solve for K in the least-squares sense using SVD.
            let ls_result = psi_a.t().least_squares(&psi_b.t()).map_err(|e| {
                io::Error::new(io::ErrorKind::Other, format!("Least-squares error: {}", e))
            })?;
            let k_t = ls_result.solution;
            let k_matrix = k_t.t().to_owned();
            self.k = Some(k_matrix);
            Ok(())
        }

        /// Projection matrix C: extracts the original state from the lifted vector.
        /// Since we defined ψ(x, u) = [ x; u; x²; u² ], the first state_dim rows are x.
        pub fn projection_matrix(&self) -> Array2<f32> {
            let n = self.state_dim;
            let mut c = Array2::<f32>::zeros((n, self.basis_dim));
            for i in 0..n {
                c[[i, i]] = 1.0;
            }
            c
        }
    }

    /// The KoopmanModel holds the trained Koopman operator along with dimensions.
    #[derive(Debug, Clone)]
    pub struct KoopmanModel {
        pub k: Array2<f32>,   // Koopman operator (basis_dim x basis_dim)
        pub state_dim: usize, // n
        pub input_dim: usize, // m
        pub basis_dim: usize, // 2*(n+m)
    }

    impl KoopmanModel {
        /// Build a KoopmanModel from a trained EDMDKoopmanTrainer.
        pub fn from_trainer(trainer: &EDMDKoopmanTrainer) -> Option<KoopmanModel> {
            if let Some(ref k) = trainer.k {
                Some(KoopmanModel {
                    k: k.clone(),
                    state_dim: trainer.state_dim,
                    input_dim: trainer.input_dim,
                    basis_dim: trainer.basis_dim,
                })
            } else {
                None
            }
        }

        /// Propagate the state one time step using the lift–propagate–extract process.
        /// Given a state x and input u (both as Array1), it returns the predicted next state.
        pub fn propagate(&self, x: &Array2<f32>, u: &Array2<f32>) -> Array1<f32> {
            let n = self.state_dim;
            let m = self.input_dim;
            // let x_col = Array2::from_shape_vec((n, 1), x.to_vec()).unwrap();
            // let u_col = Array2::from_shape_vec((m, 1), u.to_vec()).unwrap();
            let x_col = x;
            let u_col = u;
            let mut psi = Array2::<f32>::zeros((self.basis_dim, 1));
            for i in 0..n {
                psi[[i, 0]] = x_col[[i, 0]];
            }
            for j in 0..m {
                psi[[n + j, 0]] = u_col[[j, 0]];
            }
            for i in 0..n {
                psi[[n + m + i, 0]] = x_col[[i, 0]].powi(2);
            }
            for j in 0..m {
                psi[[n + m + n + j, 0]] = u_col[[j, 0]].powi(2);
            }
            let psi_next = self.k.dot(&psi);
            let mut x_next = Array1::<f32>::zeros(n);
            for i in 0..n {
                x_next[i] = psi_next[[i, 0]];
            }
            x_next
        }

        /// Extract an effective linear state-space model (A and B) from the Koopman operator.
        /// We define M = C * K, where C is a projection matrix that extracts the first state_dim rows.
        /// Then, A = M[:, 0..n] and B = M[:, n..(n+m)].
        pub fn extract_effective_model(&self) -> (Array2<f32>, Array2<f32>) {
            let n = self.state_dim;
            let m = self.input_dim;
            let mut c = Array2::<f32>::zeros((n, self.basis_dim));
            for i in 0..n {
                c[[i, i]] = 1.0;
            }
            let m_matrix = c.dot(&self.k);
            let a = m_matrix.slice(s![.., 0..n]).to_owned();
            let b = m_matrix.slice(s![.., n..(n + m)]).to_owned();
            (a, b)
        }
    }

    /// Module-level function to load a model from file if it exists;
    /// if not, prompt the user whether to train, then save the model.
    pub fn load_or_train_model(trainer: &mut EDMDKoopmanTrainer, filename: &str) -> io::Result<()> {
        if Path::new(filename).exists() {
            println!("Model file '{}' found. Loading model...", filename);
            load_model(trainer, filename)
        } else {
            println!("Model file '{}' not found.", filename);
            println!("Do you want to train the model now? (y/n): ");
            let mut input = String::new();
            io::stdin().read_line(&mut input)?;
            if input.trim().to_lowercase() == "y" {
                println!("Training model...");
                // Optionally simulate delay:
                thread::sleep(Duration::from_secs(2));
                trainer.train()?;
                save_model(trainer, filename)?;
                println!("Model trained and saved to '{}'.", filename);
                Ok(())
            } else {
                Err(io::Error::new(
                    io::ErrorKind::Other,
                    "Model not trained by user choice",
                ))
            }
        }
    }

    /// Save the trained Koopman operator from the trainer to a file.
    /// The matrix is saved row-by-row as comma-separated values.
    pub fn save_model(trainer: &EDMDKoopmanTrainer, filename: &str) -> io::Result<()> {
        if let Some(ref k) = trainer.k {
            let mut file = File::create(filename)?;
            for i in 0..k.nrows() {
                let row: Vec<String> = k.row(i).iter().map(|v| v.to_string()).collect();
                writeln!(file, "{}", row.join(","))?;
            }
            Ok(())
        } else {
            Err(io::Error::new(io::ErrorKind::Other, "Model is not trained"))
        }
    }

    /// Load a Koopman operator from a file and set it in the trainer.
    /// Expects the file to contain rows of comma-separated floats.
    pub fn load_model(trainer: &mut EDMDKoopmanTrainer, filename: &str) -> io::Result<()> {
        let mut file = File::open(filename)?;
        let mut contents = String::new();
        file.read_to_string(&mut contents)?;
        let rows: Vec<&str> = contents.lines().collect();
        if rows.is_empty() {
            return Err(io::Error::new(io::ErrorKind::Other, "Empty model file"));
        }
        let mut data: Vec<f32> = Vec::new();
        for row in rows {
            let vals: Vec<f32> = row
                .split(',')
                .map(|s| s.trim().parse::<f32>().expect("Parse error"))
                .collect();
            data.extend(vals);
        }
        let expected = trainer.basis_dim * trainer.basis_dim;
        if data.len() != expected {
            return Err(io::Error::new(
                io::ErrorKind::Other,
                "Model file dimensions do not match",
            ));
        }
        let k_matrix = Array2::from_shape_vec((trainer.basis_dim, trainer.basis_dim), data)
            .expect("Error reshaping model matrix");
        trainer.k = Some(k_matrix);
        Ok(())
    }
}

//
// ============================
//  KOOPMAN MODEL & MPC MODULE
// ============================
// The MPC module uses an effective linear model extracted from the Koopman operator.
// It solves an unconstrained finite-horizon LQR problem.
#[derive(Debug, Clone)]
pub struct MPC {
    pub horizon: usize,     // Prediction horizon length
    pub q: Array2<f32>,     // State cost matrix (n x n)
    pub r: Array2<f32>,     // Input cost matrix (m x m)
    pub x_ref: Array1<f32>, // Reference state (length n)
}

impl MPC {
    /// Solve the finite-horizon LQR problem for the effective model:
    ///   xₖ₊₁ = A xₖ + B uₖ,
    /// with cost:
    ///   ∑ₖ [(xₖ - x_ref)ᵀ Q (xₖ - x_ref) + uₖᵀ R uₖ],
    /// and return the first control input.
    /// The effective matrices A and B are obtained from the Koopman model.
    pub fn solve(&self, model: &koopman::KoopmanModel, x0: &Array1<f32>) -> Array1<f32> {
        let (a_eff, b_eff) = model.extract_effective_model();
        let (k_mats, _p_mats) = self.riccati_backward_pass(&a_eff, &b_eff);

        let mut x = x0.clone();
        let mut controls = Vec::with_capacity(self.horizon);
        for i in 0..self.horizon {
            let x_tilde = &x - &self.x_ref;
            let u_k = -k_mats[i].dot(&x_tilde);
            controls.push(u_k.clone());
            x = a_eff.dot(&x) + b_eff.dot(&u_k);
        }
        // print!("Computed controls: ");
        // for u in &controls[0] {
        //     print!("{:?} ", u);
        // }
        // print!("...\n");
        controls[0].clone()
    }

    pub fn update_target(&mut self, x_ref: Array1<f32>) {
        self.x_ref = x_ref;
    }

    /// Backward Riccati recursion for discrete-time LQR.
    /// Returns (K_mats, P_mats) where each K_mats[i] is of shape (m, n).
    fn riccati_backward_pass(
        &self,
        a: &Array2<f32>,
        b: &Array2<f32>,
    ) -> (Vec<Array2<f32>>, Vec<Array2<f32>>) {
        let n_horizon = self.horizon;
        let n = a.nrows();
        let m = b.ncols();
        let mut p_mats = vec![Array2::<f32>::zeros((n, n)); n_horizon + 1];
        let mut k_mats = vec![Array2::<f32>::zeros((m, n)); n_horizon];

        p_mats[n_horizon] = self.q.clone();
        for i_rev in 0..n_horizon {
            let i = n_horizon - 1 - i_rev;
            let p_next = &p_mats[i + 1];
            let bt_p_b = b.t().dot(p_next).dot(b);
            let r_plus = &self.r + &bt_p_b;
            let inv_term = r_plus.inv().expect("Matrix inversion failed in Riccati");
            let bt_p_a = b.t().dot(p_next).dot(a);
            let k_i = inv_term.dot(&bt_p_a);
            k_mats[i] = k_i.clone();
            let p_i = &self.q + &a.t().dot(p_next).dot(a) - &a.t().dot(p_next).dot(b).dot(&k_i);
            p_mats[i] = p_i;
        }
        (k_mats, p_mats)
    }
}

//
// ============================
//  INTEGRATION TEST
// ============================
// This test simulates a known linear system, generates snapshots for EDMD,
// trains the Koopman operator, extracts the effective state-space model,
// and then uses the MPC controller to compute a control input.
#[cfg(test)]
mod tests {
    use super::*;
    use ndarray::{arr1, Array2};

    #[test]
    fn test_koopman_mpc_integration() {
        // System dimensions: state dimension 6, input dimension 3.
        let state_dim = 6;
        let input_dim = 3;

        // Create an EDMD trainer.
        let mut trainer = koopman::EDMDKoopmanTrainer::new(state_dim, input_dim);

        // Define true system matrices (A_true and B_true) for simulation.
        let a_true = Array2::from_shape_vec(
            (6, 6),
            vec![
                1.0, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.1,
                0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.1, 0.0, 0.0,
                0.0, 0.0, 0.0, 1.0,
            ],
        )
        .unwrap();
        let b_true = Array2::from_shape_vec(
            (6, 3),
            vec![
                0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1, 0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0,
                0.0, 0.1,
            ],
        )
        .unwrap();

        // Generate snapshots: start with an initial state (all ones) and constant input u.
        let mut x = Array2::from_shape_vec((state_dim, 1), vec![1.0; state_dim]).unwrap();
        let u = Array2::from_shape_vec((input_dim, 1), vec![0.5; input_dim]).unwrap();

        for _ in 0..100 {
            let x_next = a_true.dot(&x) + b_true.dot(&u);
            trainer.add_snapshot(&x, &u, &x_next);
            x = x_next;
        }

        // Train the Koopman operator.
        trainer.train().expect("Koopman training failed");

        // Build a KoopmanModel from the trained trainer.
        let koopman_model =
            koopman::KoopmanModel::from_trainer(&trainer).expect("Failed to build KoopmanModel");

        // Test the propagation function.
        let x_current = arr1(&[1.0, 1.0, 1.0, 1.0, 1.0, 1.0]);
        let u_current = arr1(&[0.5, 0.5, 0.5]);
        let x_propagated = koopman_model.propagate(&x_current, &u_current);
        println!("Propagated state: {:?}", x_propagated);

        // Create an MPC instance. We use identity matrices for Q and R and set the reference state to zero.
        let q = Array2::<f32>::eye(state_dim);
        let r = Array2::<f32>::eye(input_dim);
        let x_ref = arr1(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let mpc = MPC {
            horizon: 5,
            q,
            r,
            x_ref,
        };

        // Assume an initial state for MPC.
        let x0 = arr1(&[1.0, 1.0, 1.0, 1.0, 1.0, 1.0]);
        let control = mpc.solve(&koopman_model, &x0);
        println!("MPC computed control: {:?}", control);
    }
}

#[cfg(test)]
fn main() {
    // For test execution only.
}
