function [Vsafe,Wsafe,state,score,leftScore,rightScore,alpha,magValid,Ra,Rw,pitchAngle,onSlopeFlag] = ...
    slip_controller_core(Vreq,Wreq,s,isNew,r,B,Ts,sensorTs)
%#codegen
% Code-generation copy of the Slip_Detection_Compensation MATLAB Function.
% Keep this function numerically aligned with build_four_wheel_pid_ros2_slip_model.m.

persistent prevV aEnc aImu scoreF leftF rightF stateP highT clearT
persistent outV outW gzHold magOK armT pitchHold slopeHold prevReq
persistent refVHold refWHold refOKHold vWheelLHold vWheelRHold

accelScale = 1.20;
yawScale = 0.28;
suspectThreshold = 0.25;
confirmThreshold = 0.40;
severeThreshold = 1.00;
confirmTime = 0.12;
recoveryTime = 1.00;
alphaSuspect = 0.80;
alphaConfirmed = 0.55;
alphaSevere = 0.35;
sideReduction = 0.35;
yawKp = 0.22;
maxYawCorrection = 0.35;
accelLimit = 0.55;
yawAccelLimit = 1.20;
magNominal = 47.5e-6;
magMinRatio = 0.70;
magMaxRatio = 1.30;

if isempty(prevV)
    prevV = 0.0;
    aEnc = 0.0;
    aImu = 0.0;
    scoreF = 0.0;
    leftF = 0.0;
    rightF = 0.0;
    stateP = 0.0;
    highT = 0.0;
    clearT = 0.0;
    outV = 0.0;
    outW = 0.0;
    gzHold = 0.0;
    magOK = 0.0;
    armT = 0.0;
    pitchHold = 0.0;
    slopeHold = 0.0;
    prevReq = 0.0;
    refVHold = 0.0;
    refWHold = 0.0;
    refOKHold = 0.0;
    vWheelLHold = 0.0;
    vWheelRHold = 0.0;
end

Ra = 0.0;
Rw = 0.0;
if isNew
    wLF = s(1);
    wLR = s(2);
    wRF = s(3);
    wRR = s(4);
    ax = s(5);
    gzHold = s(10);
    qx = s(11);
    qy = s(12);
    qz = s(13);
    qw = s(14);
    mx = s(15);
    my = s(16);
    mz = s(17);
    odomYaw = s(20);

    wL = 0.5 * (wLF + wLR);
    wR = 0.5 * (wRF + wRR);
    vWheelLHold = r * wL;
    vWheelRHold = r * wR;
    vEnc = 0.5 * (vWheelLHold + vWheelRHold);
    wEnc = (vWheelRHold - vWheelLHold) / B;
    refVHold = s(21);
    refWHold = s(22);
    refOKHold = s(23);

    aRaw = (vEnc - prevV) / sensorTs;
    prevV = vEnc;
    aEnc = 0.78 * aEnc + 0.22 * aRaw;
    sinPitch = 2.0 * (qw * qy - qz * qx);
    sinPitch = min(max(sinPitch, -1.0), 1.0);
    pitch = asin(sinPitch);
    pitchHold = pitch;
    aBody = ax + 9.81 * sin(pitch);
    aImu = 0.82 * aImu + 0.18 * aBody;
    Ra = abs(aEnc - aImu);
    yawSigned = wEnc - gzHold;
    Rw = abs(yawSigned);
    onSlope = abs(pitch) > 0.21;
    slopeHold = double(onSlope);
    if onSlope
        instant = Rw / yawScale;
    else
        instant = sqrt((Ra / accelScale)^2 + (Rw / yawScale)^2);
    end
    scoreF = 0.82 * scoreF + 0.18 * instant;
    leftInstant = max(0.0, -yawSigned) / yawScale + ...
        0.15 * r * abs(wLF - wLR) / 0.12;
    rightInstant = max(0.0, yawSigned) / yawScale + ...
        0.15 * r * abs(wRF - wRR) / 0.12;
    leftF = 0.82 * leftF + 0.18 * leftInstant;
    rightF = 0.82 * rightF + 0.18 * rightInstant;

    bNorm = sqrt(mx * mx + my * my + mz * mz);
    magYaw = atan2(-my, mx);
    innovation = atan2(sin(magYaw - odomYaw), cos(magYaw - odomYaw));
    magOK = double((bNorm > magMinRatio * magNominal) && ...
        (bNorm < magMaxRatio * magNominal) && (abs(innovation) < 0.65));
end

if abs(Vreq - prevReq) > 0.03
    armT = 0.0;
    prevReq = Vreq;
end
if abs(Vreq) < 0.03
    armT = 0.0;
else
    armT = min(armT + Ts, 3.0);
end

if armT > 2.00
    if scoreF >= confirmThreshold
        highT = highT + Ts;
    else
        highT = max(0.0, highT - 0.5 * Ts);
    end
    if scoreF < 0.60 * suspectThreshold
        clearT = clearT + Ts;
    else
        clearT = 0.0;
    end
    if scoreF >= severeThreshold
        stateP = 3.0;
        clearT = 0.0;
    elseif highT >= confirmTime
        stateP = 2.0;
        clearT = 0.0;
    elseif scoreF >= suspectThreshold && stateP < 2.0
        stateP = 1.0;
    elseif clearT >= recoveryTime
        stateP = 0.0;
        highT = 0.0;
    end
else
    highT = 0.0;
    clearT = 0.0;
    stateP = 0.0;
end

baseVL = Vreq - 0.5 * B * Wreq;
baseVR = Vreq + 0.5 * B * Wreq;
if stateP >= 2.0 && refOKHold > 0.5 && abs(refVHold) > 0.03 && refVHold * Vreq > 0.0
    refVL = refVHold - 0.5 * B * refWHold;
    refVR = refVHold + 0.5 * B * refWHold;
    if abs(vWheelLHold) > 0.03 && refVL * vWheelLHold >= 0.0
        alphaL = min(abs(refVL) / abs(vWheelLHold), 1.0);
    else
        alphaL = 1.0;
    end
    if abs(vWheelRHold) > 0.03 && refVR * vWheelRHold >= 0.0
        alphaR = min(abs(refVR) / abs(vWheelRHold), 1.0);
    else
        alphaR = 1.0;
    end
    vL = baseVL * alphaL;
    vR = baseVR * alphaR;
    alpha = 0.5 * (alphaL + alphaR);
    yawError = Wreq - refWHold;
else
    if stateP == 0.0
        alpha = 1.0;
    elseif stateP == 1.0
        alpha = alphaSuspect;
    elseif stateP == 2.0
        alpha = alphaConfirmed;
    else
        alpha = alphaSevere;
    end
    leftSeverity = min(leftF / 0.15, 1.0);
    rightSeverity = min(rightF / 0.15, 1.0);
    if stateP < 2.0
        leftSeverity = 0.0;
        rightSeverity = 0.0;
    end
    vL = baseVL * alpha * (1.0 - sideReduction * leftSeverity);
    vR = baseVR * alpha * (1.0 - sideReduction * rightSeverity);
    yawError = alpha * Wreq - gzHold;
end

yawCorrection = min(max(yawKp * yawError, -maxYawCorrection), maxYawCorrection);
vL = vL - 0.5 * B * yawCorrection;
vR = vR + 0.5 * B * yawCorrection;
vTarget = 0.5 * (vL + vR);
wTarget = (vR - vL) / B;
dv = min(max(vTarget - outV, -accelLimit * Ts), accelLimit * Ts);
dw = min(max(wTarget - outW, -yawAccelLimit * Ts), yawAccelLimit * Ts);
outV = outV + dv;
outW = outW + dw;

Vsafe = outV;
Wsafe = outW;
state = stateP;
score = scoreF;
leftScore = leftF;
rightScore = rightF;
magValid = magOK;
pitchAngle = pitchHold;
onSlopeFlag = slopeHold;
end
