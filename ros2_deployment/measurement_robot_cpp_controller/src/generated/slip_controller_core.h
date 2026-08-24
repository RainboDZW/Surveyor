//
// Academic License - for use in teaching, academic research, and meeting
// course requirements at degree granting institutions only.  Not for
// government, commercial, or other organizational use.
// File: slip_controller_core.h
//
// MATLAB Coder version            : 24.2
// C/C++ source code generated on  : 11-Aug-2026 12:37:05
//

#ifndef SLIP_CONTROLLER_CORE_H
#define SLIP_CONTROLLER_CORE_H

// Include Files
#include "rtwtypes.h"
#include <cstddef>
#include <cstdlib>

// Function Declarations
extern void slip_controller_core(double Vreq, double Wreq, const double s[23],
                                 boolean_T isNew, double r, double B, double Ts,
                                 double sensorTs, double *Vsafe, double *Wsafe,
                                 double *state, double *score,
                                 double *leftScore, double *rightScore,
                                 double *alpha, double *magValid, double *Ra,
                                 double *Rw, double *pitchAngle,
                                 double *onSlopeFlag);

void slip_controller_core_init();

#endif
//
// File trailer for slip_controller_core.h
//
// [EOF]
//
