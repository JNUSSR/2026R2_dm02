#ifndef ALG_FILTER_VQF_H
#define ALG_FILTER_VQF_H

// SPDX-FileCopyrightText: 2021 Daniel Laidig <laidig@control.tu-berlin.de>
// SPDX-License-Identifier: MIT
// Six-axis adaptation of dlaidig/vqf. See LICENSE in this directory.

#include <cstddef>

class Class_Filter_VQF
{
public:
    explicit Class_Filter_VQF(double gyrTs = 0.001, double accTs = 0.00125);

    bool updateGyr(const float gyr[3]);
    bool updateAcc(const float acc[3]);

    void getQuat6D(float out[4]) const;
    void getBiasEstimate(float out[3]) const;
    bool getRestDetected() const;
    void resetState();

    static void quatToEulerZYX(const float q[4], float &yaw, float &pitch, float &roll);

private:
    struct Parameters
    {
        double tauAcc = 3.0;
        bool motionBiasEstEnabled = true;
        bool restBiasEstEnabled = true;
        double biasSigmaInit = 0.5;
        double biasForgettingTime = 100.0;
        double biasClip = 2.0;
        double biasSigmaMotion = 0.1;
        double biasVerticalForgettingFactor = 0.0001;
        double biasSigmaRest = 0.03;
        double restMinT = 1.5;
        double restFilterTau = 0.5;
        double restThGyr = 2.0;
        double restThAcc = 0.5;
    } params;

    struct Coefficients
    {
        double gyrTs;
        double accTs;
        double accLpB[3];
        double accLpA[2];
        double biasP0;
        double biasV;
        double biasMotionW;
        double biasVerticalW;
        double biasRestW;
        double restGyrLpB[3];
        double restGyrLpA[2];
        double restAccLpB[3];
        double restAccLpA[2];
    } coeffs;

    struct State
    {
        double gyrQuat[4];
        double accQuat[4];
        bool restDetected;
        double lastAccLp[3];
        double accLpState[6];
        double bias[3];
        double biasP[9];
        double motionBiasEstRLpState[18];
        double motionBiasEstBiasLpState[4];
        double restLastSquaredDeviations[2];
        double restT;
        double restLastGyrLp[3];
        double restGyrLpState[6];
        double restLastAccLp[3];
        double restAccLpState[6];
    } state;

    void updateGyrCore(const double gyr[3]);
    void updateAccCore(const double acc[3]);
    void getQuat6DCore(double out[4]) const;
    void setup();
    static void quatMultiply(const double q1[4], const double q2[4], double out[4]);
    static void quatSetToIdentity(double out[4]);
    static void quatRotate(const double q[4], const double v[3], double out[3]);
    static double norm(const double vec[], size_t count);
    static void normalize(double vec[], size_t count);
    static void clip(double vec[], size_t count, double minimum, double maximum);
    static void filterCoeffs(double tau, double ts, double outB[3], double outA[2]);
    static void filterInitialState(double x0, const double b[3], const double a[2], double out[2]);
    static double filterStep(double x, const double b[3], const double a[2], double filterState[2]);
    static void filterVec(const double x[], size_t count, double tau, double ts,
                          const double b[3], const double a[2], double filterState[], double out[]);
    static void matrix3SetToScaledIdentity(double scale, double out[9]);
    static void matrix3Multiply(const double in1[9], const double in2[9], double out[9]);
    static void matrix3MultiplyTpsFirst(const double in1[9], const double in2[9], double out[9]);
    static void matrix3MultiplyTpsSecond(const double in1[9], const double in2[9], double out[9]);
    static bool matrix3Inv(const double in[9], double out[9]);
};

#endif
