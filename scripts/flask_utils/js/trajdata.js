/*
░▀█▀░█▀▄░█▀█░▀▀█░█▀▄░█▀█░▀█▀░█▀█
░░█░░█▀▄░█▀█░░░█░█░█░█▀█░░█░░█▀█
░░▀░░▀░▀░▀░▀░▀▀░░▀▀░░▀░▀░░▀░░▀░▀

trajdata.js - Draws the real and reference trajectories in the shared 3D
scene.
*/

import * as THREE from 'three'
import { scene } from './scene.js'

// ─────────────────────────────────────────────────────────────────────────────
// Parameters
// ─────────────────────────────────────────────────────────────────────────────
const socket = io();

let traj_real = [];
let traj_r = [];
let curve_real = [];
let curve_r = [];
const traj_length = 50;


// ─────────────────────────────────────────────────────────────────────────────
// Plot interpolated curve through waypoints
// ─────────────────────────────────────────────────────────────────────────────
function createCurve(p, color) {
    const curve = new THREE.CatmullRomCurve3(p);
    const curvePoints = curve.getPoints(100);
    const geometry = new THREE.BufferGeometry().setFromPoints(curvePoints);
    const material = new THREE.LineBasicMaterial({ color: color });
    const curveLine = new THREE.Line(geometry, material);
    scene.add(curveLine);

    return curveLine;
}


// ─────────────────────────────────────────────────────────────────────────────
// 3D plot update
// ─────────────────────────────────────────────────────────────────────────────
function update_plot() {
    socket.on('update_plot', function (point) {    
        if (point.p_real != null && point.p_r != null) {
            traj_real.push(new THREE.Vector3(point.p_real[0], point.p_real[1], point.p_real[2]));
            traj_r.push(new THREE.Vector3(point.p_r[0], point.p_r[1], point.p_r[2]));
        }

        if (traj_real.length >= traj_length) {
            traj_real.splice(0, 1);
        }
        if (traj_r.length >= traj_length) {
            traj_r.splice(0, 1);
        }

        if (traj_real.length >= 2 && traj_r.length >= 2) {
            if (curve_real != [] && curve_r != []) {
                scene.remove(curve_real);
                scene.remove(curve_r);
            }
            
            curve_real = createCurve(traj_real, '#0000aa');
            curve_r = createCurve(traj_r, '#00aa00');
        }
        
    });    
}


// ─────────────────────────────────────────────────────────────────────────────
// Launch functions @ 30Hz update rate
// ─────────────────────────────────────────────────────────────────────────────
setTimeout(update_plot, 1 / 30 * 1000);
