/*
░█▀▀░█▀█░█░░░▀█▀░█▀▄░█▀▄░█▀█░▀█▀░▀█▀░█▀█░█▀█
░█░░░█▀█░█░░░░█░░█▀▄░█▀▄░█▀█░░█░░░█░░█░█░█░█
░▀▀▀░▀░▀░▀▀▀░▀▀▀░▀▀░░▀░▀░▀░▀░░▀░░▀▀▀░▀▀▀░▀░▀

calibration.js - Draws one axis triad and viewing cone per calibrated camera
pose in the shared 3D scene.
*/

import * as THREE from 'three'
import { scene } from './scene.js'

// ─────────────────────────────────────────────────────────────────────────────
// Calibration camera visualization
// Draws one axis triad + viewing cone per calibrated camera pose, so you can
// check whether the saved camera->marker transforms look sensible in the GUI.
// ─────────────────────────────────────────────────────────────────────────────
const CALIB_AXIS_LEN = 0.15
const CALIB_CONE_LEN = 0.30
const CALIB_CONE_RAD = 0.04
const CALIB_MAX = 8

let calibObjects = []   // calibObjects[s] = { position: Mesh[], line: Mesh, ... }

for (let s = 0; s < CALIB_MAX; s++) {
    calibObjects.push([])
}

// Small axis triad (X=red, Y=green, Z=blue) at the camera origin
// ─────────────────────────────────────────────────────────────────────────────
// Build the camera axis triad
// ─────────────────────────────────────────────────────────────────────────────
function makeAxisTriad(length = CALIB_AXIS_LEN, radius = 0.003) {
    const group = new THREE.Group()
    const axes = [0xff0000, 0x00ff00, 0x0000ff]
    const dirs = [
        new THREE.Vector3(1, 0, 0),
        new THREE.Vector3(0, 1, 0),
        new THREE.Vector3(0, 0, 1),
    ]
    for (let i = 0; i < 3; i++) {
        const geo = new THREE.CylinderGeometry(radius, radius, length, 6)
        const mat = new THREE.MeshBasicMaterial({ color: axes[i] })
        const mesh = new THREE.Mesh(geo, mat)
        mesh.position.copy(dirs[i].clone().multiplyScalar(length / 2))
        mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dirs[i])
        group.add(mesh)
    }
    return group
}

// Viewing cone: points along the camera's optical axis (+Z in OpenCV)
// ─────────────────────────────────────────────────────────────────────────────
// Build the camera viewing cone
// ─────────────────────────────────────────────────────────────────────────────
function makeViewCone(length = CALIB_CONE_LEN, radius = CALIB_CONE_RAD) {
    const geo = new THREE.ConeGeometry(radius, length, 8)
    const mat = new THREE.MeshBasicMaterial({
        color: 0xffffff,
        transparent: true,
        opacity: 0.25,
        depthWrite: false,
    })
    const mesh = new THREE.Mesh(geo, mat)
    mesh.position.set(0, 0, length / 2)
    mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 1))
    return mesh
}

// Build one camera visualization: axis triad + cone + label pivot
// ─────────────────────────────────────────────────────────────────────────────
// Build one calibration camera marker
// ─────────────────────────────────────────────────────────────────────────────
function makeCalibCamera() {
    const group = new THREE.Group()
    const triad = makeAxisTriad()
    const cone = makeViewCone()
    group.add(triad)
    group.add(cone)
    group.visible = false
    scene.add(group)
    return group
}

for (let s = 0; s < CALIB_MAX; s++) {
    calibObjects[s] = makeCalibCamera()
}

// ─────────────────────────────────────────────────────────────────────────────
// Apply a 4x4 matrix (list of lists) to a Three.js Object3D
// ─────────────────────────────────────────────────────────────────────────────
function applyMatrixToObject(obj, m) {
    // position
    obj.position.set(m[0][3], m[1][3], m[2][3])
    // rotation from the upper-left 3x3
    const rot = new THREE.Matrix4()
    rot.set(
        m[0][0], m[0][1], m[0][2], 0,
        m[1][0], m[1][1], m[1][2], 0,
        m[2][0], m[2][1], m[2][2], 0,
        0, 0, 0, 1
    )
    obj.rotation.setFromRotationMatrix(rot)
    obj.updateMatrixWorld()
}

// ─────────────────────────────────────────────────────────────────────────────
// Socket handler: draw / update calibration cameras
// ─────────────────────────────────────────────────────────────────────────────
function update_calibration() {
    const socket = io()
    socket.on('update_plot', function (point) {
        const cals = point.calibration
        let n = 0
        if (cals) {
            for (const serial in cals) {
                if (n >= CALIB_MAX) break
                const obj = calibObjects[n]
                const m = cals[serial]
                applyMatrixToObject(obj, m)
                obj.visible = true
                n++
            }
        }
        for (; n < CALIB_MAX; n++) {
            calibObjects[n].visible = false
        }
    })
}

setTimeout(update_calibration, 1 / 30 * 1000)
