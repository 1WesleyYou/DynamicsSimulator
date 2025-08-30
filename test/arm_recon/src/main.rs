extern crate nalgebra as na;

use na::{Matrix4, Quaternion, UnitQuaternion, Vector3};

fn from_quat_to_angles(quat: Quaternion<f32>, l: f32) -> (f32, f32, Matrix4<f32>) {
    let rot = UnitQuaternion::from_quaternion(quat);

    let rot_matrix = rot.to_homogeneous(); // ✅ FIXED: Define rot_matrix before using it

    let euler_angles = rot.euler_angles();
    let theta = euler_angles.1;
    let phi = euler_angles.2;

    let r = if theta.abs() > 1e-6 { l / theta } else { l };
    let displacement = Vector3::new(
        r * ((1.0 - theta.cos()) * phi.cos()),
        r * ((1.0 - theta.cos()) * phi.sin()),
        r * theta.sin(),
    );

    let mut trs = Matrix4::identity();
    trs.fixed_slice_mut::<3, 3>(0, 0)
        .copy_from(&rot_matrix.fixed_slice::<3, 3>(0, 0));
    //trs.fixed_slice_mut::<3, 1>(0, 3).copy_from(&displacement);
    trs.row_mut(3)
        .fixed_columns_mut::<3>(0)
        .copy_from(&displacement.transpose());
    (theta, phi, trs)
}

fn main() {
    let quat = Quaternion::new(0.0, 0.92388, 0.0, 0.38268); // ✅ FIXED: Meaningful quaternion
    let arm_length = 1.0;

    let (_theta, _phi, trs) = from_quat_to_angles(quat, arm_length);
    println!("Theta: {}, Phi: {}", _theta, _phi);
    println!("Transformation Matrix: {:?}", trs);
}
