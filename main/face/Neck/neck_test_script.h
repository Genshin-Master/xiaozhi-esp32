#pragma once

#include "INT_Neck_Control.h"

/**
 * @brief Run the yaw-only automated neck test script.
 *
 * This function blocks forever and should be called from a dedicated task
 * (e.g., the tail of Application::Start).
 */
void RunYawOnlyNeckTest(INT_Neck_Control &neck_control);

void RunYawOnlyNeckTestCuston(INT_Neck_Control &neck_control);

void RunPitchOnlyNeckTestCuston(INT_Neck_Control &neck_control);

void RunRollOnlyNeckTestCuston(INT_Neck_Control &neck_control);

void RunNeckPoseScan(INT_Neck_Control &neck_control);

void RunNeckMultiAxisTrajectory(INT_Neck_Control &neck_control);

void RunNeckPoseCalibration(INT_Neck_Control &neck_control);
