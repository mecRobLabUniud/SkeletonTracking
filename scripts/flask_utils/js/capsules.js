/*
░█▀▀░█▀█░█▀█░█▀▀░█░█░█░░░█▀▀░█▀▀
░█░░░█▀█░█▀▀░▀▀█░█░█░█░░░█▀▀░▀▀█
░▀▀▀░▀░▀░▀░░░▀▀▀░▀▀▀░▀▀▀░▀▀▀░▀▀▀

capsules.js - Renders the tracked human and robot capsules and updates the
RULA score in the shared 3D scene.
*/

import * as THREE from 'three'
import { scene } from './scene.js'

// ─────────────────────────────────────────────────────────────────────────────
// Parameters
// ─────────────────────────────────────────────────────────────────────────────
// Compact 21-point skeleton topology.  Keep in sync with DISPLAY_BONES in
// scripts/utils/skeleton_processing.py.
const MP_SKELETON = [
    [0, 9],                                  // head -> upper torso
    [9, 1], [9, 2],                          // upper torso -> shoulders
    [1, 3], [3, 5], [5, 7],                  // left arm
    [2, 4], [4, 6], [6, 8],                  // right arm
    [9, 10],                                 // upper -> lower torso
    [10, 11], [10, 12],                      // lower torso -> hips
    [11, 13], [13, 15], [15, 17], [17, 19],  // left leg
    [12, 14], [14, 16], [16, 18], [18, 20]   // right leg
];
const r_sw_h = [
    0.16,
    0.08, 0.08,
    0.06, 0.06, 0.1,
    0.06, 0.06, 0.1,
    0.15,
    0.09, 0.09,
    0.1, 0.08, 0.05, 0.05,
    0.1, 0.08, 0.05, 0.05
];
const ROBOT_CONFIG = [[0, 1], [2, 3], [4, 5], [6, 7]];
let rula_score = 0;
let rula = true;
const socket = io();

// ─────────────────────────────────────────────────────────────────────────────
// 3-axis reference frame gizmos (one per calibrated camera pose)
// ─────────────────────────────────────────────────────────────────────────────
const AXIS_RADIUS = 0.004;
const AXIS_COLORS = [0xff0000, 0x00ff00, 0x0000ff]; // X = red, Y = green, Z = blue
const MAX_GIZMOS = 8;
let axisGizmos = []   // axisGizmos[g] = [xMesh, yMesh, zMesh]

for (let g = 0; g < MAX_GIZMOS; g++) {
    axisGizmos.push([]);
    for (let i = 0; i < 3; i++) {
        const geometry = new THREE.CylinderGeometry(AXIS_RADIUS, AXIS_RADIUS, 1, 8);
        const material = new THREE.MeshBasicMaterial({ color: AXIS_COLORS[i] });
        const mesh = new THREE.Mesh(geometry, material);
        mesh.visible = false;
        scene.add(mesh);
        axisGizmos[g].push(mesh);
    }
}

let human_caps = []
for (const _ of MP_SKELETON) {
    human_caps.push(createCapsule(0.5));
}
// Raw skeleton from camera 0 (blue tint)
let human_caps0 = []
for (const _ of MP_SKELETON) {
    human_caps0.push(createCapsule(0.5));
}
// Raw skeleton from camera 1 (orange tint)
let human_caps1 = []
for (const _ of MP_SKELETON) {
    human_caps1.push(createCapsule(0.5));
}
let robot_caps = []
for (const _ of MP_SKELETON) {
    robot_caps.push(createCapsule(0.05));
}

// ─────────────────────────────────────────────────────────────────────────────
// Draw one axis (origin -> tip) of a reference frame gizmo
// ─────────────────────────────────────────────────────────────────────────────
function updateAxisGizmo(slot, origin, tip, colorIndex) {
    const mesh = axisGizmos[slot][colorIndex];
    const start = new THREE.Vector3(origin[0], origin[1], origin[2]);
    const end = new THREE.Vector3(tip[0], tip[1], tip[2]);
    const length = start.distanceTo(end);
    if (length === 0 || !isFinite(length)) {
        mesh.visible = false;
        return;
    }
    const mid = start.clone().add(end).multiplyScalar(0.5);

    mesh.geometry.dispose();
    mesh.geometry = new THREE.CylinderGeometry(AXIS_RADIUS, AXIS_RADIUS, length, 8);
    mesh.position.copy(mid);
    const dir = end.clone().sub(start).normalize();
    mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
    mesh.visible = true;
}


// ─────────────────────────────────────────────────────────────────────────────
// Plot capsules mesh
// ─────────────────────────────────────────────────────────────────────────────
function createCapsule(opacity = 0.5) {
    const geometry = new THREE.CapsuleGeometry(0.01, 0.01, 4, 8);
    const material = new THREE.MeshBasicMaterial( {
        color: '#aaaaaa',
        transparent: true,
        opacity: opacity,
        depthWrite: false
    } );

    const mesh = new THREE.Mesh(geometry, material);
    // Render capsules after the robot meshes so they only tint them.
    mesh.renderOrder = 1;
    mesh.visible = false;
    scene.add(mesh);

    return mesh;
}


// ─────────────────────────────────────────────────────────────────────────────
// Update one capsule between two points
// ─────────────────────────────────────────────────────────────────────────────
function updateCapsule(capsule, p1, p2, radius = 0.05, rula = false, opacity = 0.8, colorOverride = null) {
    const start = new THREE.Vector3(p1.x, p1.y, p1.z);
    const end   = new THREE.Vector3(p2.x, p2.y, p2.z);

    const length = start.distanceTo(end);
    const mid = start.clone().add(end).multiplyScalar(0.5);

    

    let caps_color = colorOverride || '#aaaaaa';
    if (rula && !colorOverride) {
        switch (rula_score) {
            case 1:
                caps_color = '#9CCB3B';
                break;
            case 2:
                caps_color = '#9CCB3B';
                break;
            case 3:
                caps_color = '#FAF04C';
                break;
            case 4:
                caps_color = '#FAF04C';
                break;
            case 5:
                caps_color = '#f38a4d';
                break;
            case 6:
                caps_color = '#f38a4d';
                break;
            case 7:
                caps_color = '#F04C4E';
                break;
            default:
                caps_color = '#aaaaaa';
        }
    }

    capsule.geometry.dispose();
    capsule.geometry = new THREE.CapsuleGeometry(radius, length, 10, 20);
    capsule.position.copy(mid);
    capsule.material = new THREE.MeshBasicMaterial( { color: caps_color, transparent: true, opacity: opacity, depthWrite: false} );

    // Default capsule axis is Y; rotate to align with p1->p2
    const dir = end.clone().sub(start).normalize();
    const quaternion = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
    capsule.quaternion.copy(quaternion);

    return capsule;
}


// ─────────────────────────────────────────────────────────────────────────────
// 3D plot update
// ─────────────────────────────────────────────────────────────────────────────
function update_plot() {
    socket.on('update_plot', function (point) {
        const r_sw_r = point.radius;

        for (let i = 0; i < MP_SKELETON.length; i++) {
            const a = MP_SKELETON[i][0];
            const b = MP_SKELETON[i][1];
            if (point.x[a] != null && point.x[b] != null) {
                human_caps[i] = updateCapsule(
                        human_caps[i],
                        { x: point.x[a], y: point.y[a], z: point.z[a] },
                        { x: point.x[b], y: point.y[b], z: point.z[b] },
                        r_sw_h[i], 
                        true
                    );
                human_caps[i].visible = true;
            }
            else {
                human_caps[i].visible = false;
            }
        }

        // ── Draw raw skeleton from camera 0 (blue) ──
        if (point.raw_skeletons && point.raw_skeletons[0]) {
            const s0 = point.raw_skeletons[0];
            for (let i = 0; i < MP_SKELETON.length; i++) {
                const a = MP_SKELETON[i][0];
                const b = MP_SKELETON[i][1];
                if (s0.x[a] != null && s0.x[b] != null) {
                    human_caps0[i] = updateCapsule(
                        human_caps0[i],
                        { x: s0.x[a], y: s0.y[a], z: s0.z[a] },
                        { x: s0.x[b], y: s0.y[b], z: s0.z[b] },
                        r_sw_h[i], false, 0.8, '#3399ff'
                    );
                    human_caps0[i].visible = true;
                }
                else {
                    human_caps0[i].visible = false;
                }
            }
        }
        else {
            human_caps0.forEach(c => c.visible = false);
        }

        // ── Draw raw skeleton from camera 1 (orange) ──
        if (point.raw_skeletons && point.raw_skeletons[1]) {
            const s1 = point.raw_skeletons[1];
            for (let i = 0; i < MP_SKELETON.length; i++) {
                const a = MP_SKELETON[i][0];
                const b = MP_SKELETON[i][1];
                if (s1.x[a] != null && s1.x[b] != null) {
                    human_caps1[i] = updateCapsule(
                        human_caps1[i],
                        { x: s1.x[a], y: s1.y[a], z: s1.z[a] },
                        { x: s1.x[b], y: s1.y[b], z: s1.z[b] },
                        r_sw_h[i], false, 0.8, '#ff9933'
                    );
                    human_caps1[i].visible = true;
                }
                else {
                    human_caps1[i].visible = false;
                }
            }
        }
        else {
            human_caps1.forEach(c => c.visible = false);
        }

        // ── Draw the 3-axis reference frame gizmos (calibration reference) ──
        if (point.axes) {
            const nGizmos = point.axes.length;
            for (let g = 0; g < MAX_GIZMOS; g++) {
                if (g < nGizmos) {
                    const gizmo = point.axes[g]; // [origin, x_tip, y_tip, z_tip]
                    const o = gizmo[0];
                    updateAxisGizmo(g, o, gizmo[1], 0); // X axis
                    updateAxisGizmo(g, o, gizmo[2], 1); // Y axis
                    updateAxisGizmo(g, o, gizmo[3], 2); // Z axis
                }
                else {
                    axisGizmos[g].forEach(m => m.visible = false);
                }
            }
        }
        else {
            axisGizmos.forEach(gizmo => gizmo.forEach(m => m.visible = false));
        }


        if (r_sw_r[0] != 0.0) {
            if (point.x_robot && point.y_robot && point.z_robot && point.x_robot) {
                for (let i = 0; i < ROBOT_CONFIG.length; i++) {
                    const a = ROBOT_CONFIG[i][0];
                    const b = ROBOT_CONFIG[i][1];
                    if (point.x_robot[a] != null && point.x_robot[b] != null) {
                        robot_caps[i] = updateCapsule(
                            robot_caps[i],
                            { x: point.x_robot[a], y: point.y_robot[a], z: point.z_robot[a] },
                            { x: point.x_robot[b], y: point.y_robot[b], z: point.z_robot[b] },
                            r_sw_r[i],
                            false,
                            0.05
                        );
                        robot_caps[i].visible = true;
                    }
                    else {
                        robot_caps[i].visible = false;
                    }
                }
            }
        }
    });

    
}



// ─────────────────────────────────────────────────────────────────────────────
// RULA score update
// ─────────────────────────────────────────────────────────────────────────────
function update_rula() {
    socket.on('update_rula', function (score) {
        rula_score = Math.max(...score);
        const rulaDiv = document.getElementById('rula_score');
        rulaDiv.innerHTML = `RULA Score: ${rula_score}`;
    });
}


// ─────────────────────────────────────────────────────────────────────────────
// Launch functions @ 30Hz update rate
// ─────────────────────────────────────────────────────────────────────────────
setTimeout(update_plot, 1 / 30 * 1000);
setTimeout(update_rula, 1 / 30 * 1000);
