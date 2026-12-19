// Shared state contract for CPC354 Assignment 2: Robotic Arm Digital Twin

export const JOINT_LIMITS = {
    baseYaw: { min: -180, max: 180 }, // degrees, rotation around Y
    lowerPitch: { min: -60, max: 60 }, // degrees, rotation around Z
    upperPitch: { min: -90, max: 90 }, // degrees, rotation around Z
    wristYaw: { min: -150, max: 150 }, // degrees, rotation around Y
    wristPitch: { min: -150, max: 150 }, // degrees, rotation around Z
    gripper: { min: 0.0, max: 1.0 } // 0.0 = closed, 1.0 = fully open
};

// Link lengths in scene units (shared by hierarchy and IK / Bezier reach)
export const ARM_LENGTHS = {
    base: 0.6,
    lower: 2.2,
    upper: 1.9,
    wrist: 0.5
};

// Default home pose so Reset always restores the same state
export const HOME_JOINTS = {
    baseYaw: 20,
    lowerPitch: 15,
    upperPitch: -55,
    wristYaw: 0,
    wristPitch: -30
};

export function createInitialState(){
    return {
        // Arm joint angles (degrees)
        joints: { ...HOME_JOINTS},

        // Gripper & object attachment
        gripperOpening: 0.6, // 0.0 = closed, 1.0 = fully open
        isGripping: false,
        objectPos: [-2.6, 0.25, 0], // world space [x, y, z]

        // Pick and place state machine & Bezier overlay
        pickPos: [-2.6, 0.25, 0],
        placePos: [2.8, 0.25, 0],
        animState: 'IDLE', // IDLE | APPROACH | PICK | LIFT | TRANSPORT | LOWER | RELEASE | RETURN
        isRunning: false,
        showBezierOverlay: false,

        // Member 5: Camera orbit & zoom (LookAt parameters)
        camera: {
            yaw: 35,
            pitch: 25,
            distance: 10.5,
        }
    };
}

// Single live state instance imported by all modules
export const state = createInitialState();

// Clamp any joint angle to its safe limit
export function clampJoint(name, value){
    const limit = JOINT_LIMITS[name];
    if (!limit) {
        return value;
    }
    return Math.max(limit.min, Math.min(limit.max, value));
}

// Clamp all joints + gripper in one call
export function clampAllJoints(targetState = state){
    for(const key of Object.keys(targetState.joints)){
        targetState.joints[key] = clampJoint(key, targetState.joints[key]);
    }
    targetState.gripperOpening = clampJoint('gripper', targetState.gripperOpening);
}

// Reset arm, object, animation and camera to defaults
export function resetState(targetState = state){
    const fresh = createInitialState();
    Object.assign(targetState.joints, fresh.joints);
    targetState.gripperOpening = fresh.gripperOpening;
    targetState.isGripping = fresh.isGripping;
    targetState.objectPos = [...fresh.objectPos];
    targetState.pickPos = [...fresh.pickPos];
    targetState.placePos = [...fresh.placePos];
    targetState.animState = fresh.animState;
    targetState.isRunning = fresh.isRunning;
    targetState.showBezierOverlay = fresh.showBezierOverlay;
    Object.assign(targetState.camera, fresh.camera);

    clampAllJoints(targetState);
}