// Matrix stack, hierarchical robotic arm transforms and end effector pose

import{
    ARM_LENGTHS,
    clampAllJoints
} from './state.js';

// --- Lightweight column major mat4 helpers ---

const DEG2RAD = Math.PI / 180;

export function identityMat4(){
    return new Float32Array([
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1
    ]);
}

export function cloneMat4(m){
    return new Float32Array(m);
}

// Column major 4x4 multiplication: out = a * b
export function multiplyMat4(a, b){
    const out = new Float32Array(16);
    for(let col = 0; col < 4; col++){
        for(let row = 0; row < 4; row++){
            out[col * 4 + row] =
                a[0 * 4 + row] * b[col * 4 + 0] +
                a[1 * 4 + row] * b[col * 4 + 1] +
                a[2 * 4 + row] * b[col * 4 + 2] +
                a[3 * 4 + row] * b[col * 4 + 3];
        }
    }
    return out;
}

export function translateMat4(x, y, z){
    const m = identityMat4();
    m[12] = x;
    m[13] = y;
    m[14] = z;
    return m;
}

export function scaleMat4(sx, sy, sz){
    const m = identityMat4();
    m[0] = sx;
    m[5] = sy;
    m[10] = sz;
    return m;
}

export function rotateYMat4(deg){
    const r = deg * DEG2RAD;
    const c = Math.cos(r);
    const s = Math.sin(r);
    return new Float32Array([
        c, 0, -s, 0,
        0, 1, 0, 0,
        s, 0, c, 0,
        0, 0, 0, 1
    ]);
}

export function rotateZMat4(deg){
    const r = deg * DEG2RAD;
    const c = Math.cos(r);
    const s = Math.sin(r);
    return new Float32Array([
        c, s, 0, 0,
        -s, c, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1
    ]);
}

export function multiplyMat4Vec4(m, v){
    const [x, y, z, w] = v;
    return [
        m[0] * x + m[4] * y + m[8] * z + m[12] * w,
        m[1] * x + m[5] * y + m[9] * z + m[13] * w,
        m[2] * x + m[6] * y + m[10] * z + m[14] * w,
        m[3] * x + m[7] * y + m[11] * z + m[15] * w
    ];
}

// --- Matrix Stack ---

export class MatrixStack{
    constructor(){
        this.stack = [identityMat4()];
    }

    reset(){
        this.stack = [identityMat4()];
    }

    push(){
        this.stack.push(cloneMat4(this.top()));
    }

    pop(){
        if(this.stack.length > 1){
            this.stack.pop()
        }
        return this.top();
    }

    top(){
        return this.stack[this.stack.length - 1];
    }

    mult(m){
        this.stack[this.stack.length - 1] = multiplyMat4(this.top(), m);
    }
}

// Helper: build an instance matrix for unit cube/cylinder centered at origin
// Shifts up by height/2 so the shape sits ON the joint pivot, then scales it
function linkInstance(frame, width, height, depth){
    const localOffset = translateMat4(0, height * 0.5, 0);
    const localScale = scaleMat4(width, height, depth);
    return multiplyMat4(frame, multiplyMat4(localOffset, localScale));
}

// --- Core Hierarchy Traversal ---

export function computeArmHierarchy(targetState, stack = new MatrixStack()){
    //Guarantee every joint is inside JOINT_LIMITS before computing transforms
    clampAllJoints(targetState);

    const {base, lower, upper, wrist} = ARM_LENGTHS;
    const {baseYaw, lowerPitch, upperPitch, wristYaw, wristPitch} = targetState.joints;

    stack.reset();

    // Base (rotates around Y on the floor)
    stack.mult(rotateYMat4(baseYaw));
    const baseFrame = cloneMat4(stack.top());
    const baseMesh = linkInstance(baseFrame, 1.1, base, 1.1);

    // Lower Arm (pivot at top of base, pitches around Z)
    stack.push();
    stack.mult(translateMat4(0, base, 0));
    stack.mult(rotateZMat4(lowerPitch));
    const lowerFrame = cloneMat4(stack.top());
    const lowerMesh = linkInstance(lowerFrame, 0.35, lower, 0.35);

    // Upper Arm (pivot at top of lower arm, pitches around Z)
    stack.push();
    stack.mult(translateMat4(0, lower, 0));
    stack.mult(rotateZMat4(upperPitch));
    const upperFrame = cloneMat4(stack.top());
    const upperMesh = linkInstance(upperFrame, 0.28, upper, 0.28);

    // Wrist (pivot at top of upper arm, yaws around Y then pitches around Z)
    stack.push();
    stack.mult(translateMat4(0, upper, 0));
    stack.mult(rotateYMat4(wristYaw));
    stack.mult(rotateZMat4(wristPitch));
    const wristFrame = cloneMat4(stack.top());
    const wristMesh = linkInstance(wristFrame, 0.24, wrist, 0.24);

    // End effector grip point in world space (tip of wrist frame)
    const tipWorldVec4 = multiplyMat4Vec4(wristFrame, [0, wrist, 0, 1]);
    const endEffectorPos = [tipWorldVec4[0], tipWorldVec4[1], tipWorldVec4[2]];

    // Strictly balanced pops
    stack.pop(); // wrist
    stack.pop();// upper
    stack.pop(); // lower

    return{
        // Joint frames (unscaled) - use these for attaching children (Venmadhi: gripper & crate)
        frames:{
            base: baseFrame,
            lower: lowerFrame,
            upper: upperFrame,
            wrist: wristFrame
        },
        // Instance matrices (shifted + scaled) -  send directly to uModelMatrix (Menakha)
        meshes:{
            base: baseMesh,
            lower: lowerMesh,
            upper: upperMesh,
            wrist: wristMesh
        },
        // World space grip point [x, y, z] - use for IK & Bezier reach check (Anu)
        endEffector:{
            position: endEffectorPos,
            worldMatrix: wristFrame
        }
    };
}

// Convenience helper for Venmadhi and Anu
export function getEndEffectorPose(targetState){
    return computeArmHierarchy(targetState).endEffector;
}

// Draw helper that plugs straight into Menakha's symbol renderer
// drawPart(name, modelMatrix) is called for 'base', 'lower', 'upper', 'wrist'
export function drawArmHierarchy(targetState, drawPart, stack = new MatrixStack()){
    const hierarchy = computeArmHierarchy(targetState, stack);

    drawPart('base', hierarchy.meshes.base);
    drawPart('lower', hierarchy.meshes.lower);
    drawPart('upper', hierarchy.meshes.upper);
    drawPart('wrist', hierarchy.meshes.wrist);

    return hierarchy;
}