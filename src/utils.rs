// utils.rs - Utility functions for the robot control system

use std::f32::consts::PI;

// Function to generate vertices for a circle in 3D space
pub fn generate_circle(center: [f32; 3], radius: f32, num_segments: usize) -> Vec<[f32; 3]> {
    let mut vertices = Vec::new();
    for i in 0..num_segments {
        let angle = 2.0 * PI * i as f32 / num_segments as f32;
        let x = center[0] + radius * angle.cos();
        let y = center[1] + radius * angle.sin();
        let z = center[2]; // z remains constant (center z)
        vertices.push([x, y, z]);
    }
    vertices
}

// Function to generate vertices for a square in 3D space
pub fn generate_square(center: [f32; 3], side_length: f32, side_segments: usize) -> Vec<[f32; 3]> {
    let mut vertices = Vec::new();
    // Half the side length for convenience in calculations
    let half_side = side_length / 2.0;

    // Each edge will be broken into `side_segments` segments
    // Total vertices = `side_segments * 4`
    for i in 0..4 {
        // Determine the direction of each side using angle steps of 90° (PI/2)
        let angle = (i as f32) * (PI / 2.0);
        let angle_next = ((i + 1) as f32) * (PI / 2.0);

        // Corner 1 (start)
        let x1 = center[0] + half_side * angle.cos();
        let y1 = center[1] + half_side * angle.sin();
        // Corner 2 (end)
        let x2 = center[0] + half_side * angle_next.cos();
        let y2 = center[1] + half_side * angle_next.sin();

        // Interpolate between corner 1 and corner 2
        for j in 0..side_segments {
            let t = j as f32 / (side_segments as f32);
            let x = x1 + (x2 - x1) * t;
            let y = y1 + (y2 - y1) * t;
            vertices.push([x, y, center[2]]);
        }
    }

    vertices
}

// Function to generate vertices for a triangle in 3D space
pub fn generate_triangle(center: [f32; 3], side_length: f32, num_segments: usize) -> Vec<[f32; 3]> {
    // The circumscribed circle radius for an equilateral triangle:
    // R = side_length / sqrt(3)
    let r = side_length / (3.0_f32).sqrt();

    // 1. Compute the three corners of the triangle
    let mut corners = Vec::new();
    for i in 0..3 {
        let angle = 2.0 * PI * (i as f32) / 3.0; // 0, 120°, 240°
        let x = center[0] + r * angle.cos();
        let y = center[1] + r * angle.sin();
        corners.push([x, y, center[2]]);
    }

    // 2. Discretize each edge
    let mut vertices = Vec::new();
    for i in 0..3 {
        let start = corners[i];
        let end = corners[(i + 1) % 3];
        // Interpolate 'num_segments' points along each side
        for j in 0..num_segments {
            let t = j as f32 / num_segments as f32;
            let x = start[0] + (end[0] - start[0]) * t;
            let y = start[1] + (end[1] - start[1]) * t;
            let z = start[2] + (end[2] - start[2]) * t;
            vertices.push([x, y, z]);
        }
    }

    vertices
}