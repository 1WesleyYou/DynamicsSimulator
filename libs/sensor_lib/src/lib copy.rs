use nalgebra::{DMatrix, DVector};
use std::{fs, io, path::Path};

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn it_works() {
        let result = add(2, 2);
        assert_eq!(result, 4);
    }
}

/// Basic API functions for actuator control.
const PWM_1: u32 = 0;
const PWM_2: u32 = 1;
const PWM_3: u32 = 4;

const GPIO_1: u16 = 40;
const GPIO_2: u16 = 48;
const GPIO_3: u16 = 133;

/// Simple addition function.
fn add(a: i32, b: i32) -> i32 {
    a + b
}

/// Set PWM duty cycle by writing to sysfs (typical on Linux-based embedded systems).
fn set_pwm_duty_cycle(pwmchip: u32, gpio: u16, duty_cycle_pct: f64) -> io::Result<()> {
    let period_ns = 25_000_000;
    let gpio_path = format!("/sys/class/gpio/gpio{}/value", gpio);
    let air = 0;
    let vac = 1;
    if duty_cycle_pct >= 0.0 {
        fs::write(gpio_path, air.to_string().as_bytes())?;
    } else {
        fs::write(gpio_path, vac.to_string().as_bytes())?;
    }
    let duty_cycle_ns =
        ((duty_cycle_pct.abs().clamp(0.0, 100.0) / 100.0) * (period_ns as f64)) as u32;
    let base_path = format!("/sys/class/pwm/pwmchip{}/", pwmchip);
    let pwm_path = format!("{}pwm0/", base_path);
    if !Path::new(&pwm_path).exists() {
        eprintln!("PWM path not found: {}", pwm_path);
        return Err(io::Error::new(
            io::ErrorKind::NotFound,
            "PWM path not found",
        ));
    }
    fs::write(
        format!("{}duty_cycle", pwm_path),
        duty_cycle_ns.to_string().as_bytes(),
    )?;
    if cfg!(debug_assertions) {
        println!("PWM chip {}, channel pwm0 duty cycle set.", pwmchip);
        println!(
            "Duty Cycle: {:.2}%, Duty Cycle in ns: {} ns",
            duty_cycle_pct, duty_cycle_ns
        );
    }
    Ok(())
}

/// Convenience functions to turn off or reset all actuators.
pub fn close_all_two_way() {
    set_pwm_duty_cycle(PWM_1, GPIO_1, 0.0).unwrap();
    set_pwm_duty_cycle(PWM_2, GPIO_2, 0.0).unwrap();
    set_pwm_duty_cycle(PWM_3, GPIO_3, 0.0).unwrap();
}

pub fn reset_all() {
    set_pwm_duty_cycle(PWM_1, GPIO_1, 100.0).unwrap();
    set_pwm_duty_cycle(PWM_2, GPIO_2, 100.0).unwrap();
    set_pwm_duty_cycle(PWM_3, GPIO_3, 100.0).unwrap();
}

/// -------------------------------------------------------
/// Sensor Module (without Koopman operator components)
/// -------------------------------------------------------
/// This module manages sensor data, Kalman filtering, and PID control.
pub mod sensor_mod {
    extern crate libs;
    use crate::{set_pwm_duty_cycle, KalmanFilter, GPIO_1, GPIO_2, GPIO_3, PWM_1, PWM_2, PWM_3};
    use can_comm_lib::can_comm_mod::CanComm;
    use libs::common::board_tar;
    use libs::mag_length;
    use nalgebra::DVector;
    use ndarray::{Array1, Array2};
    use pid::Pid;
    use std::{fs, io, io::Write};

    /// Simple structure to hold actuator output values.
    pub struct Output {
        pub m1: f32,
        pub m2: f32,
        pub m3: f32,
    }

    impl Output {
        pub fn new() -> Output {
            Output {
                m1: 0.0,
                m2: 0.0,
                m3: 0.0,
            }
        }
    }

    /// BoardSensor encapsulates sensor readings, Kalman filtering, and PID controllers.
    pub struct BoardSensor {
        pub mag1: Pid<f32>,
        pub mag2: Pid<f32>,
        pub mag3: Pid<f32>,
        pub mag1_ref: f32,
        pub mag2_ref: f32,
        pub mag3_ref: f32,
        pub yaw: f32,
        pub pitch: f32,
        pub roll: f32,
        pub out: Output,
        pub tar: board_tar,
        pub kalman_filter: KalmanFilter,
    }

    impl BoardSensor {
        pub fn new(mag1_: Pid<f32>, mag2_: Pid<f32>, mag3_: Pid<f32>) -> BoardSensor {
            BoardSensor {
                mag1: mag1_,
                mag2: mag2_,
                mag3: mag3_,
                mag1_ref: 0.0,
                mag2_ref: 0.0,
                mag3_ref: 0.0,
                yaw: 0.0,
                pitch: 0.0,
                roll: 0.0,
                out: Output::new(),
                tar: board_tar::new(104.86_f32, 104.86_f32, 104.86_f32),
                kalman_filter: KalmanFilter::new(3, 0.01),
            }
        }
    }

    /// Sensors module manages overall sensor updates, Kalman filtering, and PID control.
    pub struct Sensors {
        pub board1_sensor: BoardSensor,
    }

    impl Sensors {
        pub fn new(board: BoardSensor) -> Sensors {
            Sensors {
                board1_sensor: board,
            }
        }

        /// Update sensor data using the provided CAN packet.
        pub fn update_data(&mut self, can_pack: &CanComm) {
            let mag1_angle = mag_length::length_from_angle(can_pack.mag1());
            let mag2_angle = mag_length::length_from_angle(can_pack.mag2());
            let mag3_angle = mag_length::length_from_angle(can_pack.mag3());
            let measurement = DVector::from_vec(vec![mag1_angle, mag2_angle, mag3_angle]);

            self.board1_sensor.yaw = can_pack.yaw();
            self.board1_sensor.pitch = can_pack.pitch();
            self.board1_sensor.roll = can_pack.roll();

            self.board1_sensor.kalman_filter.predict();
            self.board1_sensor.kalman_filter.update(&measurement);

            let filtered_angles = self.board1_sensor.kalman_filter.get_angles();
            self.board1_sensor.mag1_ref = filtered_angles[0];
            self.board1_sensor.mag2_ref = filtered_angles[1];
            self.board1_sensor.mag3_ref = filtered_angles[2];

            if cfg!(debug_assertions) {
                println!(
                    "Raw Angles: mag1: {}, mag2: {}, mag3: {}",
                    mag1_angle, mag2_angle, mag3_angle
                );
                println!(
                    "Filtered Angles: mag1: {}, mag2: {}, mag3: {}",
                    self.board1_sensor.mag1_ref,
                    self.board1_sensor.mag2_ref,
                    self.board1_sensor.mag3_ref
                );
            }
        }

        /// Retrieve the current Kalman-filtered state as a 6x1 array.
        pub fn get_kalman_state(&self) -> ndarray::Array2<f32> {
            ndarray::Array2::from_shape_fn((6, 1), |(i, _)| {
                let state = &self.board1_sensor.kalman_filter.state;
                match i {
                    0 => state[0] as f32,
                    1 => state[1] as f32,
                    2 => state[2] as f32,
                    3 => state[3] as f32,
                    4 => state[4] as f32,
                    5 => state[5] as f32,
                    _ => 0.0,
                }
            })
        }

        /// Retrieve the current state as a 6-element vector.
        pub fn get_state(&self) -> ndarray::Array1<f32> {
            ndarray::Array1::from_shape_fn(6, |i| {
                let state = &self.board1_sensor.kalman_filter.state;
                match i {
                    0 => state[0] as f32,
                    1 => state[1] as f32,
                    2 => state[2] as f32,
                    3 => state[3] as f32,
                    4 => state[4] as f32,
                    5 => state[5] as f32,
                    _ => 0.0,
                }
            })
        }

        /// Get the current input as a 3x1 array.
        fn get_current_input(&self) -> ndarray::Array2<f32> {
            ndarray::Array2::from_shape_fn((3, 1), |(i, _)| match i {
                0 => self.board1_sensor.out.m1 as f32,
                1 => self.board1_sensor.out.m2 as f32,
                2 => self.board1_sensor.out.m3 as f32,
                _ => 0.0,
            })
        }

        /// Update the PID control outputs using the current sensor readings.
        pub fn update_pid_control(&mut self) {
            self.board1_sensor.mag1.setpoint(self.board1_sensor.tar.m1);
            self.board1_sensor.mag2.setpoint(self.board1_sensor.tar.m2);
            self.board1_sensor.mag3.setpoint(self.board1_sensor.tar.m3);
            let fdb1 = self
                .board1_sensor
                .mag1
                .next_control_output(self.board1_sensor.mag1_ref);
            let fdb2 = self
                .board1_sensor
                .mag2
                .next_control_output(self.board1_sensor.mag2_ref);
            let fdb3 = self
                .board1_sensor
                .mag3
                .next_control_output(self.board1_sensor.mag3_ref);
            self.board1_sensor.out.m1 = fdb1.output;
            self.board1_sensor.out.m2 = fdb2.output;
            self.board1_sensor.out.m3 = fdb3.output;
            if cfg!(debug_assertions) {
                // println!(
                //     "PID Control Outputs: m1 = {}, m2 = {}, m3 = {}",
                //     self.board1_sensor.out.m1, self.board1_sensor.out.m2, self.board1_sensor.out.m3
                // );
            }
        }

        /// Update the control outputs directly.
        pub fn update_control(&mut self, new_control: ndarray::Array1<f32>) {
            self.board1_sensor.out.m1 = new_control[0];
            self.board1_sensor.out.m2 = new_control[1];
            self.board1_sensor.out.m3 = new_control[2];
        }

        /// Execute the control by writing PWM duty cycles.
        pub fn exec_control(&self) {
            set_pwm_duty_cycle(PWM_1, GPIO_1, self.board1_sensor.out.m1 as f64).unwrap();
            set_pwm_duty_cycle(PWM_2, GPIO_2, self.board1_sensor.out.m2 as f64).unwrap();
            set_pwm_duty_cycle(PWM_3, GPIO_3, self.board1_sensor.out.m3 as f64).unwrap();
        }

        /// Update the target for a specific actuator.
        pub fn update_target(&mut self, choice: i32, value: f32) {
            match choice {
                1 => self.board1_sensor.tar.m1 = value,
                2 => self.board1_sensor.tar.m2 = value,
                3 => self.board1_sensor.tar.m3 = value,
                _ => {}
            }
        }

        /// Report the absolute error for a specific actuator.
        pub fn report_error(&self, choice: i32) -> f32 {
            match choice {
                1 => (self.board1_sensor.tar.m1 - self.board1_sensor.mag1_ref).abs(),
                2 => (self.board1_sensor.tar.m2 - self.board1_sensor.mag2_ref).abs(),
                3 => (self.board1_sensor.tar.m3 - self.board1_sensor.mag3_ref).abs(),
                _ => 0.0,
            }
        }

        /// Print error values.
        pub fn print_error(&self) {
            println!(
                "Error: m1 = {}, m2 = {}, m3 = {}",
                self.report_error(1),
                self.report_error(2),
                self.report_error(3)
            );
        }

        /// Print target values.
        pub fn print_target(&self) {
            println!(
                "Target: m1 = {}, m2 = {}, m3 = {}",
                self.board1_sensor.tar.m1, self.board1_sensor.tar.m2, self.board1_sensor.tar.m3
            );
        }
    }
}

/// Kalman Filter for state estimation.
pub struct KalmanFilter {
    pub state: DVector<f32>,         // The state vector [angle, velocity, ...]
    pub covariance: DMatrix<f32>,    // Covariance matrix
    pub transition: DMatrix<f32>,    // State transition matrix
    pub observation: DMatrix<f32>,   // Observation matrix
    pub process_noise: DMatrix<f32>, // Process noise covariance
    pub measurement_noise: DMatrix<f32>, // Measurement noise covariance
}

impl KalmanFilter {
    pub fn new(num_encoders: usize, delta_t: f32) -> Self {
        let state_dim = 2 * num_encoders; // [angle, velocity] for each encoder
        let measurement_dim = num_encoders; // Only angles are measured

        let mut transition = DMatrix::identity(state_dim, state_dim);
        for i in 0..num_encoders {
            transition[(2 * i, 2 * i + 1)] = delta_t;
        }

        let mut observation = DMatrix::zeros(measurement_dim, state_dim);
        for i in 0..num_encoders {
            observation[(i, 2 * i)] = 1.0;
        }

        KalmanFilter {
            state: DVector::zeros(state_dim),
            covariance: DMatrix::identity(state_dim, state_dim),
            transition,
            observation,
            process_noise: DMatrix::identity(state_dim, state_dim) * 0.01,
            measurement_noise: DMatrix::identity(measurement_dim, measurement_dim) * 0.1,
        }
    }

    pub fn predict(&mut self) {
        self.state = &self.transition * &self.state;
        self.covariance =
            &self.transition * &self.covariance * self.transition.transpose() + &self.process_noise;
    }

    pub fn update(&mut self, measurement: &DVector<f32>) {
        let y = measurement - &self.observation * &self.state;
        let s = &self.observation * &self.covariance * self.observation.transpose()
            + &self.measurement_noise;
        let k = &self.covariance * self.observation.transpose() * s.try_inverse().unwrap();
        self.state = &self.state + &k * y;
        self.covariance = (&DMatrix::identity(self.state.len(), self.state.len())
            - k * &self.observation)
            * &self.covariance;
    }

    pub fn get_angles(&self) -> Vec<f32> {
        self.state.iter().step_by(2).copied().collect()
    }
}
