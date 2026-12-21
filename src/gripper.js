import { ARM_LENGTHS } from './state.js';

import {
    translateMat4,
    scaleMat4,
    multiplyMat4,
    multiplyMat4Vec4
} from './armHierarchy.js';

// Create the two gripper fingers
export function computeGripperMeshes(targetState, hierarchy){

    const wristFrame = hierarchy.frames.wrist;

    // Calculate the distance between both fingers
    const gap = targetState.gripperOpening;
    const fingerOffset = 0.30 + gap * 0.25;

    // Position the gripper at the wrist tip
    const gripFrame = multiplyMat4(
        wristFrame,
        translateMat4(0, ARM_LENGTHS.wrist, 0)
    );

    const fingerScale = scaleMat4(0.1, 0.5, 0.3);

    // Position the left finger
    const leftMesh = multiplyMat4(
        gripFrame,
        multiplyMat4(
            translateMat4(-fingerOffset, 0.25, 0),
            fingerScale
        )
    );

    // Position the right finger
    const rightMesh = multiplyMat4(
        gripFrame,
        multiplyMat4(
            translateMat4(fingerOffset, 0.25, 0),
            fingerScale
        )
    );

    return { leftMesh, rightMesh };
}

// Control the opening and closing of fingers
export function moveGripper(targetState, targetOpening, deltaTime){

    const speed = 1.5;
    const target = Math.max(0, Math.min(1, targetOpening));
    const step = speed * deltaTime;

    // Move the fingers smoothly towards the target
    if(targetState.gripperOpening < target){
        targetState.gripperOpening = Math.min(
            targetState.gripperOpening + step, target
        );
    }
    else{
        targetState.gripperOpening = Math.max(
            targetState.gripperOpening - step, target
        );
    }

    return targetState.gripperOpening === target;
}

// Calculate the centre position between both fingers
export function getGripPosition(hierarchy){

    const position = multiplyMat4Vec4(
        hierarchy.frames.wrist,
        [0, ARM_LENGTHS.wrist + 0.25, 0, 1]
    );

    return position.slice(0, 3);
}

// Attach the object to the gripper
export function attachObject(targetState, hierarchy){

    const gripPos = getGripPosition(hierarchy);
    const objPos = targetState.objectPos;

    // Calculate the distance between the gripper and object
    const distance = Math.hypot(
        gripPos[0] - objPos[0],
        gripPos[1] - objPos[1],
        gripPos[2] - objPos[2]
    );

    // Check if the object is close and the fingers are closed
    if(distance <= 0.05 && targetState.gripperOpening <= 0.02){
        targetState.isGripping = true;
        return true;
    }

    return false;
}

// Update the position of the held object
export function updateObject(targetState, hierarchy){

    if(targetState.isGripping){

        // Release the object when the fingers open
        if(targetState.gripperOpening > 0.02){
            releaseObject(targetState);
            return;
        }

        targetState.objectPos = getGripPosition(hierarchy);
    }
}

// Detach the object from the gripper
export function releaseObject(targetState){

    targetState.isGripping = false;
}