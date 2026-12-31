
import {
    state,
    ARM_LENGTHS,
    JOINT_LIMITS,
    HOME_JOINTS
} from './state.js';

import {
    getEndEffectorPose
} from './armHierarchy.js';


// Wrist offsets for matching the gripper with the crate
const PICKUP_WRIST_OFFSET = [-0.2553, 0.3046, 0];
const PLACEMENT_WRIST_OFFSET = [0.0553, 0.3046, 0];


// Calculate a point on the cubic Bezier curve
export function calculateBezierPoint(u, P0, P1, P2, P3) {

    u = Math.max(0, Math.min(1, u));

    const oneMinusU = 1 - u;

    const b0 = oneMinusU ** 3;
    const b1 = 3 * u * oneMinusU ** 2;
    const b2 = 3 * u ** 2 * oneMinusU;
    const b3 = u ** 3;

    return [
        b0 * P0[0] + b1 * P1[0] + b2 * P2[0] + b3 * P3[0],
        b0 * P0[1] + b1 * P1[1] + b2 * P2[1] + b3 * P3[1],
        b0 * P0[2] + b1 * P1[2] + b2 * P2[2] + b3 * P3[2]
    ];
}


// Get the wrist targets for picking up and placing the crate
export function getPickupTarget() {

    return [
        state.pickPos[0] + PICKUP_WRIST_OFFSET[0],
        state.pickPos[1] + PICKUP_WRIST_OFFSET[1],
        state.pickPos[2] + PICKUP_WRIST_OFFSET[2]
    ];
}


export function getPlacementTarget() {

    return [
        state.placePos[0] + PLACEMENT_WRIST_OFFSET[0],
        state.placePos[1] + PLACEMENT_WRIST_OFFSET[1],
        state.placePos[2] + PLACEMENT_WRIST_OFFSET[2]
    ];
}


// Set the control points based on the current pickup and placement positions
export function getBezierControlPoints() {

    const pickup = getPickupTarget();
    const placement = getPlacementTarget();

    return {
        P0: [pickup[0], 3.0, pickup[2]],

        P1: [
            pickup[0] * 0.5,
            4.5,
            2.0
        ],

        P2: [
            placement[0] * 0.5,
            4.5,
            2.0
        ],

        P3: [placement[0], 3.0, placement[2]]
    };
}


// Get the arm position at a particular point on the curve
export function getCurrentBezierPoint(u) {

    const { P0, P1, P2, P3 } =
        getBezierControlPoints();

    return calculateBezierPoint(u, P0, P1, P2, P3);
}


// Generate points along the curve for drawing
export function generateBezierCurve(segments = 50) {

    const { P0, P1, P2, P3 } =
        getBezierControlPoints();

    const points = [];

    for (let i = 0; i <= segments; i++) {

        points.push(
            calculateBezierPoint(
                i / segments,
                P0,
                P1,
                P2,
                P3
            )
        );
    }

    return points;
}


// Inverse kinematics - calculate the joint angles needed to reach a target
const RAD2DEG = 180 / Math.PI;


export function solveArmIK(
    targetPosition,
    referenceJoints = state.joints
) {

    const [targetX, targetY, targetZ] = targetPosition;

    const { base, lower, upper, wrist } = ARM_LENGTHS;

    // Calculate the base rotation
    const radialDistance = Math.hypot(targetX, targetZ);

    const baseYaw = radialDistance < 1e-8
        ? referenceJoints.baseYaw
        : Math.atan2(targetZ, -targetX) * RAD2DEG;

    const targetLocalX = -radialDistance;
    const targetLocalY = targetY - base;

    const baseLimit = JOINT_LIMITS.baseYaw;

    // Check if the base rotation is within its limits
    if (
        baseYaw < baseLimit.min ||
        baseYaw > baseLimit.max
    ) {
        return {
            reachable: false,
            joints: null
        };
    }

    let bestSolution = null;
    let bestScore = Infinity;

    // Try different wrist angles to find a valid solution
    for (let phiDeg = -180; phiDeg <= 180; phiDeg += 1) {

        const phi = phiDeg * Math.PI / 180;

        const wristX =
            targetLocalX + wrist * Math.sin(phi);

        const wristY =
            targetLocalY - wrist * Math.cos(phi);

        const distanceSquared =
            wristX ** 2 + wristY ** 2;

        const distance = Math.sqrt(distanceSquared);

        // Skip targets outside the arm's reachable distance
        if (
            distance > lower + upper ||
            distance < Math.abs(lower - upper)
        ) {
            continue;
        }

        // Calculate the upper arm angle using the cosine rule
        const cosUpper = (
            distanceSquared - lower ** 2 - upper ** 2
        ) / (2 * lower * upper);

        const upperAngle = Math.acos(
            Math.max(-1, Math.min(1, cosUpper))
        );

        // Check both possible elbow positions
        for (const elbowAngle of [upperAngle, -upperAngle]) {

            const lowerAngle =
                Math.atan2(-wristX, wristY) -
                Math.atan2(
                    upper * Math.sin(elbowAngle),
                    lower + upper * Math.cos(elbowAngle)
                );

            const lowerPitch = lowerAngle * RAD2DEG;
            const upperPitch = elbowAngle * RAD2DEG;

            const wristPitch =
                phiDeg - lowerPitch - upperPitch;

            const joints = {
                baseYaw,
                lowerPitch,
                upperPitch,
                wristYaw: 0,
                wristPitch
            };

            // Check whether all joint angles are allowed
            let valid = true;

            for (const name of Object.keys(joints)) {

                const limit = JOINT_LIMITS[name];

                if (
                    joints[name] < limit.min - 1e-6 ||
                    joints[name] > limit.max + 1e-6
                ) {
                    valid = false;
                    break;
                }
            }

            if (!valid) continue;

            // Prefer joint angles that are closer to the current arm position
            const score =
                2 * (joints.baseYaw - referenceJoints.baseYaw) ** 2 +
                (joints.lowerPitch - referenceJoints.lowerPitch) ** 2 +
                (joints.upperPitch - referenceJoints.upperPitch) ** 2 +
                0.5 * (joints.wristPitch - referenceJoints.wristPitch) ** 2;

            if (score < bestScore) {

                bestScore = score;
                bestSolution = joints;
            }
        }
    }

    // Return false if no suitable joint angles were found
    if (!bestSolution) {

        return {
            reachable: false,
            joints: null
        };
    }

    return {
        reachable: true,
        joints: bestSolution
    };
}


// Check whether the pickup, placement and transport positions are reachable
export function validatePickAndPlace() {

    const pickup = getPickupTarget();
    const placement = getPlacementTarget();

    // Check the pickup position
    const pickupResult = solveArmIK(
        pickup,
        state.joints
    );

    if (!pickupResult.reachable) {

        return {
            valid: false,
            reason: 'Pickup position is unreachable.',
            failedStage: 'PICKUP'
        };
    }

    // Check the position after lifting the crate
    const { P0, P1, P2, P3 } =
        getBezierControlPoints();

    const liftResult = solveArmIK(
        P0,
        pickupResult.joints
    );

    if (!liftResult.reachable) {

        return {
            valid: false,
            reason: 'Lift position is unreachable.',
            failedStage: 'LIFT'
        };
    }

    // Check all points along the Bezier path
    let referenceJoints = liftResult.joints;

    for (let i = 1; i <= 50; i++) {

        const point = calculateBezierPoint(
            i / 50,
            P0,
            P1,
            P2,
            P3
        );

        const result = solveArmIK(
            point,
            referenceJoints
        );

        if (!result.reachable) {

            return {
                valid: false,
                reason: `Bezier path is unreachable at sample ${i}.`,
                failedStage: 'TRANSPORT',
                failedSample: i
            };
        }

        // Use the previous result when checking the next point
        referenceJoints = result.joints;
    }

    // Check the final placement position
    const placementResult = solveArmIK(
        placement,
        referenceJoints
    );

    if (!placementResult.reachable) {

        return {
            valid: false,
            reason: 'Placement position is unreachable.',
            failedStage: 'LOWER'
        };
    }

    return {
        valid: true,
        reason: 'Pickup, lift, transport and placement positions are reachable.',
        checkedSamples: 51
    };
}


// Duration for each part of the animation (milliseconds)
const STAGE_DURATIONS = {

    APPROACH: 1600,
    GRIP: 600,
    LIFT: 800,
    TRANSPORT: 2600,
    LOWER: 800,
    RELEASE: 600,
    RETURN: 1600
};


// Order of the pick-and-place stages
const STAGE_ORDER = [
    'APPROACH',
    'GRIP',
    'LIFT',
    'TRANSPORT',
    'LOWER',
    'RELEASE',
    'RETURN'
];


// Keep track of the current animation progress
let stageElapsed = 0;
let previousTimestamp = null;

let startJoints = null;
let targetJoints = null;

let objectAttachmentOffset = null;
let placementAttachmentOffset = null;
let objectAttachmentOffsetStart = null;


// Copy the current joint angles
function copyJoints() {

    return { ...state.joints };
}


// Make the movement smoother
function smoothStep(u) {

    return u * u * (3 - 2 * u);
}


// Gradually move the joints from their starting angles to the target angles
function interpolateJoints(start, end, u) {

    const t = smoothStep(u);

    for (const joint of Object.keys(end)) {

        state.joints[joint] =
            start[joint] +
            (end[joint] - start[joint]) * t;
    }
}


// Find the crate's position relative to the wrist
function calculateAttachmentOffset() {

    const wristPosition =
        getEndEffectorPose(state).position;

    return [
        state.objectPos[0] - wristPosition[0],
        state.objectPos[1] - wristPosition[1],
        state.objectPos[2] - wristPosition[2]
    ];
}


// Adjust the crate offset while moving along the curve
function interpolateAttachmentOffset(u) {

    if (!objectAttachmentOffset || !placementAttachmentOffset) {
        return;
    }

    const t = smoothStep(u);

    objectAttachmentOffset = [
        objectAttachmentOffsetStart[0] +
            (placementAttachmentOffset[0] -
             objectAttachmentOffsetStart[0]) * t,

        objectAttachmentOffsetStart[1] +
            (placementAttachmentOffset[1] -
             objectAttachmentOffsetStart[1]) * t,

        objectAttachmentOffsetStart[2] +
            (placementAttachmentOffset[2] -
             objectAttachmentOffsetStart[2]) * t
    ];
}


// Update the crate position while it is attached to the gripper
function updateAttachedObject() {

    if (!state.isGripping || !objectAttachmentOffset) {
        return;
    }

    const wristPosition =
        getEndEffectorPose(state).position;

    state.objectPos = [
        wristPosition[0] + objectAttachmentOffset[0],
        wristPosition[1] + objectAttachmentOffset[1],
        wristPosition[2] + objectAttachmentOffset[2]
    ];
}


// Set the target position when entering a new stage
function enterStage(stage) {

    state.animState = stage;

    stageElapsed = 0;
    startJoints = copyJoints();

    // Return the arm to its home position at the end
    if (stage === 'RETURN') {

        targetJoints = { ...HOME_JOINTS };
        return;
    }

    // The arm stays still while the gripper opens or closes
    if (stage === 'GRIP' || stage === 'RELEASE') {

        targetJoints = copyJoints();
        return;
    }

    // Prepare the crate position before transport starts
    if (stage === 'TRANSPORT') {

        targetJoints = null;

        objectAttachmentOffsetStart = [
            ...objectAttachmentOffset
        ];

        return;
    }

    let target;

    // Get the target for the current stage
    if (stage === 'APPROACH') {

        target = getPickupTarget();

    } else if (stage === 'LIFT') {

        target = getBezierControlPoints().P0;

    } else if (stage === 'LOWER') {

        target = getPlacementTarget();
    }

    const result = solveArmIK(target, state.joints);

    // Stop the animation if the target cannot be reached
    if (!result.reachable) {

        console.warn(
            'Target position is unreachable:',
            stage,
            target
        );

        state.animState = 'IDLE';
        state.isRunning = false;

        return;
    }

    targetJoints = result.joints;
}


// Start the pick-and-place sequence
export function startPickAndPlace(
    timestamp = performance.now()
) {

    if (state.isRunning) return;

    // Check all positions before starting a new sequence
    if (state.animState === 'IDLE') {

        const validation = validatePickAndPlace();

        if (!validation.valid) {

            console.warn(
                'Cannot start animation:',
                validation.reason
            );

            return validation;
        }

        enterStage('APPROACH');

        if (state.animState === 'IDLE') {

            return {
                valid: false,
                reason: 'Unable to enter APPROACH stage.'
            };
        }
    }

    previousTimestamp = timestamp;

    state.isRunning = true;

    return {
        valid: true,
        reason: 'Animation started.'
    };
}


// Pause the animation
export function stopPickAndPlace() {

    state.isRunning = false;

    previousTimestamp = null;
}


// Reset the arm, animation and crate position
export function resetPickAndPlace() {

    stopPickAndPlace();

    state.animState = 'IDLE';

    state.isGripping = false;
    state.gripperOpening = 0.6;

    state.objectPos = [...state.pickPos];

    targetJoints = null;
    startJoints = null;

    stageElapsed = 0;

    objectAttachmentOffset = null;
    objectAttachmentOffsetStart = null;
    placementAttachmentOffset = null;
}


// Move to the next stage when the current one finishes
function nextStage() {

    const currentIndex =
        STAGE_ORDER.indexOf(state.animState);

    // Finish the sequence after returning home
    if (currentIndex === STAGE_ORDER.length - 1) {

        state.animState = 'IDLE';
        state.isRunning = false;
        state.isGripping = false;

        previousTimestamp = null;

        return;
    }

    enterStage(STAGE_ORDER[currentIndex + 1]);
}


// Update the animation on every frame
export function updatePickAndPlace(timestamp) {

    if (!state.isRunning) return;

    if (previousTimestamp === null) {

        previousTimestamp = timestamp;
    }

    // Calculate the time difference between frames
    const deltaTime = Math.max(
        0,
        Math.min(timestamp - previousTimestamp, 100)
    );

    stageElapsed += deltaTime;

    previousTimestamp = timestamp;

    const duration = STAGE_DURATIONS[state.animState];

    if (!duration) return;

    const u = Math.min(stageElapsed / duration, 1);


    // Move the arm towards the target during these stages
    if (
        ['APPROACH', 'LIFT', 'LOWER', 'RETURN']
            .includes(state.animState)
    ) {

        interpolateJoints(startJoints, targetJoints, u);
    }


    // Close the gripper and attach the crate
    if (state.animState === 'GRIP') {

        state.gripperOpening =
            0.6 * (1 - smoothStep(u));

        if (u >= 1 && !state.isGripping) {

            objectAttachmentOffset =
                calculateAttachmentOffset();

            const placementTarget =
                getPlacementTarget();

            placementAttachmentOffset = [
                state.placePos[0] - placementTarget[0],
                state.placePos[1] - placementTarget[1],
                state.placePos[2] - placementTarget[2]
            ];

            objectAttachmentOffsetStart = [
                ...objectAttachmentOffset
            ];

            state.isGripping = true;
        }
    }


    // Move the arm along the Bezier curve
    if (state.animState === 'TRANSPORT') {

        const point = getCurrentBezierPoint(u);

        const result = solveArmIK(point, state.joints);

        // Stop if the next point cannot be reached
        if (!result.reachable) {

            console.warn(
                'Bezier target is unreachable:',
                point
            );

            stopPickAndPlace();
            return;
        }

        Object.assign(state.joints, result.joints);

        interpolateAttachmentOffset(u);
    }


    // Keep the crate moving with the gripper
    if (state.isGripping) {

        updateAttachedObject();
    }


    // Open the gripper and release the crate
    if (state.animState === 'RELEASE') {

        state.gripperOpening = smoothStep(u);

        if (u >= 1) {

            state.isGripping = false;

            objectAttachmentOffset = null;
            objectAttachmentOffsetStart = null;
            placementAttachmentOffset = null;

            state.objectPos = [...state.placePos];
        }
    }


    // Move to the next stage when the current stage is complete
    if (u >= 1) {

        nextStage();
    }
}


// Get the curve and control points for displaying the overlay
export function getBezierOverlayData() {

    if (!state.showBezierOverlay) {
        return null;
    }

    const { P0, P1, P2, P3 } =
        getBezierControlPoints();

    return {

        curve: generateBezierCurve(50),

        controlPolygon: [
            P0,
            P1,
            P2,
            P3
        ],

        controlPoints: {
            P0,
            P1,
            P2,
            P3
        }
    };
}
