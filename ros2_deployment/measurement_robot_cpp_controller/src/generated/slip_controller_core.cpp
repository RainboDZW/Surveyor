//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
// File: slip_controller_core.cpp
//
// MATLAB Coder version            : 24.2
// C/C++ source code generated on  : 11-Aug-2026 12:37:05
//

// Include Files
#include "slip_controller_core.h"
#include "atan2.h"
#include "rt_nonfinite.h"
#include "slip_controller_core_data.h"
#include "slip_controller_core_initialize.h"
#include <cmath>

// Variable Definitions
static double prevV;

static double aEnc;

static double aImu;

static double scoreF;

static double leftF;

static double rightF;

static double stateP;

static double highT;

static double clearT;

static double outV;

static double outW;

static double gzHold;

static double magOK;

static double armT;

static double pitchHold;

static double slopeHold;

static double prevReq;

static double refVHold;

static double refWHold;

static double refOKHold;

static double vWheelLHold;

static double vWheelRHold;

// Function Definitions
//
// Code-generation copy of the Slip_Detection_Compensation MATLAB Function.
//  Keep this function numerically aligned with
//  build_four_wheel_pid_ros2_slip_model.m.
//
// Arguments    : double Vreq
//                double Wreq
//                const double s[23]
//                boolean_T isNew
//                double r
//                double B
//                double Ts
//                double sensorTs
//                double *Vsafe
//                double *Wsafe
//                double *state
//                double *score
//                double *leftScore
//                double *rightScore
//                double *alpha
//                double *magValid
//                double *Ra
//                double *Rw
//                double *pitchAngle
//                double *onSlopeFlag
// Return Type  : void
//
void slip_controller_core(double Vreq, double Wreq, const double s[23],
                          boolean_T isNew, double r, double B, double Ts,
                          double sensorTs, double *Vsafe, double *Wsafe,
                          double *state, double *score, double *leftScore,
                          double *rightScore, double *alpha, double *magValid,
                          double *Ra, double *Rw, double *pitchAngle,
                          double *onSlopeFlag)
{
  double aRaw;
  double baseVL;
  double baseVR;
  double vEnc;
  double yawSigned;
  if (!isInitialized_slip_controller_core) {
    slip_controller_core_initialize();
  }
  *Ra = 0.0;
  *Rw = 0.0;
  if (isNew) {
    boolean_T onSlope;
    gzHold = s[9];
    vWheelLHold = r * (0.5 * (s[0] + s[1]));
    vWheelRHold = r * (0.5 * (s[2] + s[3]));
    vEnc = 0.5 * (vWheelLHold + vWheelRHold);
    refVHold = s[20];
    refWHold = s[21];
    refOKHold = s[22];
    aRaw = (vEnc - prevV) / sensorTs;
    prevV = vEnc;
    aEnc = 0.78 * aEnc + 0.22 * aRaw;
    pitchHold = std::asin(
        std::fmin(std::fmax(2.0 * (s[11] * s[13] - s[10] * s[12]), -1.0), 1.0));
    aImu = 0.82 * aImu + 0.18 * (s[4] + 9.81 * std::sin(pitchHold));
    *Ra = std::abs(aEnc - aImu);
    yawSigned = (vWheelRHold - vWheelLHold) / B - gzHold;
    *Rw = std::abs(yawSigned);
    onSlope = (std::abs(pitchHold) > 0.21);
    slopeHold = onSlope;
    if (onSlope) {
      vEnc = *Rw / 0.28;
    } else {
      vEnc = *Ra / 1.2;
      aRaw = *Rw / 0.28;
      vEnc = std::sqrt(vEnc * vEnc + aRaw * aRaw);
    }
    scoreF = 0.82 * scoreF + 0.18 * vEnc;
    leftF = 0.82 * leftF + 0.18 * (std::fmax(0.0, -yawSigned) / 0.28 +
                                   0.15 * r * std::abs(s[0] - s[1]) / 0.12);
    rightF = 0.82 * rightF + 0.18 * (std::fmax(0.0, yawSigned) / 0.28 +
                                     0.15 * r * std::abs(s[2] - s[3]) / 0.12);
    vEnc = std::sqrt((s[14] * s[14] + s[15] * s[15]) + s[16] * s[16]);
    if ((vEnc > 3.325E-5) && (vEnc < 6.175000000000001E-5)) {
      vEnc = coder::b_atan2(-s[15], s[14]) - s[19];
      if (std::abs(coder::b_atan2(std::sin(vEnc), std::cos(vEnc))) < 0.65) {
        onSlope = true;
      } else {
        onSlope = false;
      }
    } else {
      onSlope = false;
    }
    magOK = onSlope;
  }
  if (std::abs(Vreq - prevReq) > 0.03) {
    armT = 0.0;
    prevReq = Vreq;
  }
  if (std::abs(Vreq) < 0.03) {
    armT = 0.0;
  } else {
    armT = std::fmin(armT + Ts, 3.0);
  }
  if (armT > 2.0) {
    if (scoreF >= 0.4) {
      highT += Ts;
    } else {
      highT = std::fmax(0.0, highT - 0.5 * Ts);
    }
    if (scoreF < 0.15) {
      clearT += Ts;
    } else {
      clearT = 0.0;
    }
    if (scoreF >= 1.0) {
      stateP = 3.0;
      clearT = 0.0;
    } else if (highT >= 0.12) {
      stateP = 2.0;
      clearT = 0.0;
    } else if ((scoreF >= 0.25) && (stateP < 2.0)) {
      stateP = 1.0;
    } else if (clearT >= 1.0) {
      stateP = 0.0;
      highT = 0.0;
    }
  } else {
    highT = 0.0;
    clearT = 0.0;
    stateP = 0.0;
  }
  vEnc = 0.5 * B * Wreq;
  baseVL = Vreq - vEnc;
  baseVR = Vreq + vEnc;
  if ((stateP >= 2.0) && (refOKHold > 0.5) && (std::abs(refVHold) > 0.03) &&
      (refVHold * Vreq > 0.0)) {
    double alphaL;
    vEnc = 0.5 * B * refWHold;
    aRaw = refVHold - vEnc;
    yawSigned = refVHold + vEnc;
    vEnc = std::abs(vWheelLHold);
    if ((vEnc > 0.03) && (aRaw * vWheelLHold >= 0.0)) {
      alphaL = std::fmin(std::abs(aRaw) / vEnc, 1.0);
    } else {
      alphaL = 1.0;
    }
    vEnc = std::abs(vWheelRHold);
    if ((vEnc > 0.03) && (yawSigned * vWheelRHold >= 0.0)) {
      vEnc = std::fmin(std::abs(yawSigned) / vEnc, 1.0);
    } else {
      vEnc = 1.0;
    }
    yawSigned = baseVL * alphaL;
    aRaw = baseVR * vEnc;
    *alpha = 0.5 * (alphaL + vEnc);
    vEnc = Wreq - refWHold;
  } else {
    if (stateP == 0.0) {
      *alpha = 1.0;
    } else if (stateP == 1.0) {
      *alpha = 0.8;
    } else if (stateP == 2.0) {
      *alpha = 0.55;
    } else {
      *alpha = 0.35;
    }
    vEnc = std::fmin(leftF / 0.15, 1.0);
    aRaw = std::fmin(rightF / 0.15, 1.0);
    if (stateP < 2.0) {
      vEnc = 0.0;
      aRaw = 0.0;
    }
    yawSigned = baseVL * *alpha * (1.0 - 0.35 * vEnc);
    aRaw = baseVR * *alpha * (1.0 - 0.35 * aRaw);
    vEnc = *alpha * Wreq - gzHold;
  }
  vEnc = 0.5 * B * std::fmin(std::fmax(0.22 * vEnc, -0.35), 0.35);
  yawSigned -= vEnc;
  aRaw += vEnc;
  outV += std::fmin(std::fmax(0.5 * (yawSigned + aRaw) - outV, -0.55 * Ts),
                    0.55 * Ts);
  outW +=
      std::fmin(std::fmax((aRaw - yawSigned) / B - outW, -1.2 * Ts), 1.2 * Ts);
  *Vsafe = outV;
  *Wsafe = outW;
  *state = stateP;
  *score = scoreF;
  *leftScore = leftF;
  *rightScore = rightF;
  *magValid = magOK;
  *pitchAngle = pitchHold;
  *onSlopeFlag = slopeHold;
}

//
// Arguments    : void
// Return Type  : void
//
void slip_controller_core_init()
{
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
}

//
// File trailer for slip_controller_core.cpp
//
// [EOF]
//
