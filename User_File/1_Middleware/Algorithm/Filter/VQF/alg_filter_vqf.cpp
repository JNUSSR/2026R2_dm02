// SPDX-FileCopyrightText: 2021 Daniel Laidig <laidig@control.tu-berlin.de>
// SPDX-License-Identifier: MIT
// Six-axis adaptation of dlaidig/vqf. See LICENSE in this directory.
#include "alg_filter_vqf.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>

#define EPS std::numeric_limits<double>::epsilon()
#define NaN std::numeric_limits<double>::quiet_NaN()
#define PI 3.14159265358979323846264338327950288
#define SQRT2 1.41421356237309504880168872420969808

namespace
{
inline double square(double x)
{
    return x * x;
}
}

Class_Filter_VQF::Class_Filter_VQF(double gyrTs, double accTs)
{
    coeffs.gyrTs = std::isfinite(gyrTs) && gyrTs > 0.0 ? gyrTs : 0.001;
    coeffs.accTs = std::isfinite(accTs) && accTs > 0.0 ? accTs : 0.00125;
    setup();
}

bool Class_Filter_VQF::updateGyr(const float gyr[3])
{
    if (gyr == nullptr || !std::isfinite(gyr[0]) || !std::isfinite(gyr[1]) ||
        !std::isfinite(gyr[2]))
    {
        return false;
    }

    const double sample[3] = {gyr[0], gyr[1], gyr[2]};
    updateGyrCore(sample);
    return true;
}

bool Class_Filter_VQF::updateAcc(const float acc[3])
{
    if (acc == nullptr || !std::isfinite(acc[0]) || !std::isfinite(acc[1]) ||
        !std::isfinite(acc[2]))
    {
        return false;
    }

    const double x = acc[0];
    const double y = acc[1];
    const double z = acc[2];
    if ((x == 0.0 && y == 0.0 && z == 0.0) ||
        (x * x + y * y + z * z) < 1.0e-12)
    {
        return false;
    }

    const double sample[3] = {x, y, z};
    updateAccCore(sample);
    return true;
}

void Class_Filter_VQF::getQuat6D(float out[4]) const
{
    if (out == nullptr)
    {
        return;
    }
    double quaternion[4];
    getQuat6DCore(quaternion);
    for (size_t i = 0; i < 4; ++i)
    {
        out[i] = static_cast<float>(quaternion[i]);
    }
}

void Class_Filter_VQF::getBiasEstimate(float out[3]) const
{
    if (out == nullptr)
    {
        return;
    }
    for (size_t i = 0; i < 3; ++i)
    {
        out[i] = static_cast<float>(state.bias[i]);
    }
}

bool Class_Filter_VQF::getRestDetected() const
{
    return state.restDetected;
}

void Class_Filter_VQF::quatToEulerZYX(const float q[4],
                                      float &yaw,
                                      float &pitch,
                                      float &roll)
{
    if (q == nullptr || !std::isfinite(q[0]) || !std::isfinite(q[1]) ||
        !std::isfinite(q[2]) || !std::isfinite(q[3]))
    {
        yaw = pitch = roll = 0.0f;
        return;
    }

    const double normSquared = static_cast<double>(q[0]) * q[0] +
                               static_cast<double>(q[1]) * q[1] +
                               static_cast<double>(q[2]) * q[2] +
                               static_cast<double>(q[3]) * q[3];
    if (normSquared < 1.0e-12)
    {
        yaw = pitch = roll = 0.0f;
        return;
    }
    const double invNorm = 1.0 / std::sqrt(normSquared);
    const float w = q[0] * invNorm;
    const float x = q[1] * invNorm;
    const float y = q[2] * invNorm;
    const float z = q[3] * invNorm;

    const float sinPitch = std::max(-1.0f, std::min(1.0f, 2.0f * (w * y - z * x)));
    yaw = std::atan2(2.0f * (w * z + x * y),
                     1.0f - 2.0f * (y * y + z * z));
    pitch = std::asin(sinPitch);
    roll = std::atan2(2.0f * (w * x + y * z),
                      1.0f - 2.0f * (x * x + y * y));
}

void Class_Filter_VQF::updateGyrCore(const double gyr[3])
{
    // rest detection
    if (params.restBiasEstEnabled) {
        filterVec(gyr, 3, params.restFilterTau, coeffs.gyrTs, coeffs.restGyrLpB, coeffs.restGyrLpA,
                  state.restGyrLpState, state.restLastGyrLp);

        state.restLastSquaredDeviations[0] = square(gyr[0] - state.restLastGyrLp[0])
                + square(gyr[1] - state.restLastGyrLp[1]) + square(gyr[2] - state.restLastGyrLp[2]);

        double biasClip = params.biasClip*double(PI/180.0);
        if (state.restLastSquaredDeviations[0] >= square(params.restThGyr*double(PI/180.0))
                || std::fabs(state.restLastGyrLp[0]) > biasClip || std::fabs(state.restLastGyrLp[1]) > biasClip
                || std::fabs(state.restLastGyrLp[2]) > biasClip) {
            state.restT = 0.0;
            state.restDetected = false;
        }
    }

    // remove estimated gyro bias
    double gyrNoBias[3] = {gyr[0]-state.bias[0], gyr[1]-state.bias[1], gyr[2]-state.bias[2]};

    // gyroscope prediction step
    double gyrNorm = norm(gyrNoBias, 3);
    double angle = gyrNorm * coeffs.gyrTs;
    if (gyrNorm > EPS) {
        double c = std::cos(angle/2);
        double s = std::sin(angle/2)/gyrNorm;
        double gyrStepQuat[4] = {c, s*gyrNoBias[0], s*gyrNoBias[1], s*gyrNoBias[2]};
        quatMultiply(state.gyrQuat, gyrStepQuat, state.gyrQuat);
        normalize(state.gyrQuat, 4);
    }
}

void Class_Filter_VQF::updateAccCore(const double acc[3])
{
    // ignore [0 0 0] samples
    if (acc[0] == double(0.0) && acc[1] == double(0.0) && acc[2] == double(0.0)) {
        return;
    }

    // rest detection
    if (params.restBiasEstEnabled) {
        filterVec(acc, 3, params.restFilterTau, coeffs.accTs, coeffs.restAccLpB, coeffs.restAccLpA,
                  state.restAccLpState, state.restLastAccLp);

        state.restLastSquaredDeviations[1] = square(acc[0] - state.restLastAccLp[0])
                + square(acc[1] - state.restLastAccLp[1]) + square(acc[2] - state.restLastAccLp[2]);

        if (state.restLastSquaredDeviations[1] >= square(params.restThAcc)) {
            state.restT = 0.0;
            state.restDetected = false;
        } else {
            state.restT += coeffs.accTs;
            if (state.restT >= params.restMinT) {
                state.restDetected = true;
            }
        }
    }

    double accEarth[3];

    // filter acc in inertial frame
    quatRotate(state.gyrQuat, acc, accEarth);
    filterVec(accEarth, 3, params.tauAcc, coeffs.accTs, coeffs.accLpB, coeffs.accLpA, state.accLpState, state.lastAccLp);

    // transform to 6D earth frame and normalize
    quatRotate(state.accQuat, state.lastAccLp, accEarth);
    normalize(accEarth, 3);

    // inclination correction
    double accCorrQuat[4];
    double q_w = std::sqrt((accEarth[2]+1)/2);
    if (q_w > double(1e-6)) {
        accCorrQuat[0] = q_w;
        accCorrQuat[1] = double(0.5)*accEarth[1]/q_w;
        accCorrQuat[2] = double(-0.5)*accEarth[0]/q_w;
        accCorrQuat[3] = 0;
    } else {
        // Avoid numeric issues when acc is close to [0 0 -1], within 0.00011 deg of 180 deg.
        accCorrQuat[0] = 0;
        accCorrQuat[1] = 1;
        accCorrQuat[2] = 0;
        accCorrQuat[3] = 0;
    }
    quatMultiply(accCorrQuat, state.accQuat, state.accQuat);
    normalize(state.accQuat, 4);


    // bias estimation
    if (params.motionBiasEstEnabled || params.restBiasEstEnabled) {
        double biasClip = params.biasClip*double(PI/180.0);

        double accGyrQuat[4];
        double R[9];
        double biasLp[2];

        // get rotation matrix corresponding to accGyrQuat
        getQuat6DCore(accGyrQuat);
        R[0] = 1 - 2*square(accGyrQuat[2]) - 2*square(accGyrQuat[3]); // r11
        R[1] = 2*(accGyrQuat[2]*accGyrQuat[1] - accGyrQuat[0]*accGyrQuat[3]); // r12
        R[2] = 2*(accGyrQuat[0]*accGyrQuat[2] + accGyrQuat[3]*accGyrQuat[1]); // r13
        R[3] = 2*(accGyrQuat[0]*accGyrQuat[3] + accGyrQuat[2]*accGyrQuat[1]); // r21
        R[4] = 1 - 2*square(accGyrQuat[1]) - 2*square(accGyrQuat[3]); // r22
        R[5] = 2*(accGyrQuat[2]*accGyrQuat[3] - accGyrQuat[1]*accGyrQuat[0]); // r23
        R[6] = 2*(accGyrQuat[3]*accGyrQuat[1] - accGyrQuat[0]*accGyrQuat[2]); // r31
        R[7] = 2*(accGyrQuat[0]*accGyrQuat[1] + accGyrQuat[3]*accGyrQuat[2]); // r32
        R[8] = 1 - 2*square(accGyrQuat[1]) - 2*square(accGyrQuat[2]); // r33

        // calculate R*b_hat (only the x and y component, as z is not needed)
        biasLp[0] = R[0]*state.bias[0] + R[1]*state.bias[1] + R[2]*state.bias[2];
        biasLp[1] = R[3]*state.bias[0] + R[4]*state.bias[1] + R[5]*state.bias[2];

        // low-pass filter R and R*b_hat
        filterVec(R, 9, params.tauAcc, coeffs.accTs, coeffs.accLpB, coeffs.accLpA, state.motionBiasEstRLpState, R);
        filterVec(biasLp, 2, params.tauAcc, coeffs.accTs, coeffs.accLpB, coeffs.accLpA, state.motionBiasEstBiasLpState,
                  biasLp);

        // set measurement error and covariance for the respective Kalman filter update
        double w[3];
        double e[3];
        if (state.restDetected && params.restBiasEstEnabled) {
            e[0] = state.restLastGyrLp[0] - state.bias[0];
            e[1] = state.restLastGyrLp[1] - state.bias[1];
            e[2] = state.restLastGyrLp[2] - state.bias[2];
            matrix3SetToScaledIdentity(1.0, R);
            std::fill(w, w+3, coeffs.biasRestW);
        } else if (params.motionBiasEstEnabled) {
            e[0] = -accEarth[1]/coeffs.accTs + biasLp[0] - R[0]*state.bias[0] - R[1]*state.bias[1] - R[2]*state.bias[2];
            e[1] = accEarth[0]/coeffs.accTs + biasLp[1] - R[3]*state.bias[0] - R[4]*state.bias[1] - R[5]*state.bias[2];
            e[2] = - R[6]*state.bias[0] - R[7]*state.bias[1] - R[8]*state.bias[2];
            w[0] = coeffs.biasMotionW;
            w[1] = coeffs.biasMotionW;
            w[2] = coeffs.biasVerticalW;
        } else {
            std::fill(w, w+3, -1); // disable update
        }

        // Kalman filter update
        // step 1: P = P + V (also increase covariance if there is no measurement update!)
        if (state.biasP[0] < coeffs.biasP0) {
            state.biasP[0] += coeffs.biasV;
        }
        if (state.biasP[4] < coeffs.biasP0) {
            state.biasP[4] += coeffs.biasV;
        }
        if (state.biasP[8] < coeffs.biasP0) {
            state.biasP[8] += coeffs.biasV;
        }
        if (w[0] >= 0) {
            // Clip disagreement to +/-2 deg/s.
            // (this also effectively limits the harm done by the first inclination correction step)
            clip(e, 3, -biasClip, biasClip);

            // step 2: K = P R^T inv(W + R P R^T)
            double K[9];
            matrix3MultiplyTpsSecond(state.biasP, R, K); // K = P R^T
            matrix3Multiply(R, K, K); // K = R P R^T
            K[0] += w[0];
            K[4] += w[1];
            K[8] += w[2]; // K = W + R P R^T
            matrix3Inv(K, K); // K = inv(W + R P R^T)
            matrix3MultiplyTpsFirst(R, K, K); // K = R^T inv(W + R P R^T)
            matrix3Multiply(state.biasP, K, K); // K = P R^T inv(W + R P R^T)

            // step 3: bias = bias + K (y - R bias) = bias + K e
            state.bias[0] += K[0]*e[0] + K[1]*e[1] + K[2]*e[2];
            state.bias[1] += K[3]*e[0] + K[4]*e[1] + K[5]*e[2];
            state.bias[2] += K[6]*e[0] + K[7]*e[1] + K[8]*e[2];

            // step 4: P = P - K R P
            matrix3Multiply(K, R, K); // K = K R
            matrix3Multiply(K, state.biasP, K); // K = K R P
            for(size_t i = 0; i < 9; i++) {
                state.biasP[i] -= K[i];
            }

            // Clip bias estimate to +/-2 deg/s.
            clip(state.bias, 3, -biasClip, biasClip);
        }
    }
}

void Class_Filter_VQF::getQuat6DCore(double out[4]) const
{
    quatMultiply(state.accQuat, state.gyrQuat, out);
}

void Class_Filter_VQF::resetState()
{
    quatSetToIdentity(state.gyrQuat);
    quatSetToIdentity(state.accQuat);

    state.restDetected = false;

    std::fill(state.lastAccLp, state.lastAccLp+3, 0);
    std::fill(state.accLpState, state.accLpState + 3*2, NaN);


    std::fill(state.bias, state.bias+3, 0);
    matrix3SetToScaledIdentity(coeffs.biasP0, state.biasP);

    std::fill(state.motionBiasEstRLpState, state.motionBiasEstRLpState + 9*2, NaN);
    std::fill(state.motionBiasEstBiasLpState, state.motionBiasEstBiasLpState + 2*2, NaN);

    std::fill(state.restLastSquaredDeviations, state.restLastSquaredDeviations + 2, 0.0);
    state.restT = 0.0;
    std::fill(state.restLastGyrLp, state.restLastGyrLp + 3, 0.0);
    std::fill(state.restGyrLpState, state.restGyrLpState + 3*2, NaN);
    std::fill(state.restLastAccLp, state.restLastAccLp + 3, 0.0);
    std::fill(state.restAccLpState, state.restAccLpState + 3*2, NaN);

}

void Class_Filter_VQF::quatMultiply(const double q1[4], const double q2[4], double out[4])
{
    double w = q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2] - q1[3] * q2[3];
    double x = q1[0] * q2[1] + q1[1] * q2[0] + q1[2] * q2[3] - q1[3] * q2[2];
    double y = q1[0] * q2[2] - q1[1] * q2[3] + q1[2] * q2[0] + q1[3] * q2[1];
    double z = q1[0] * q2[3] + q1[1] * q2[2] - q1[2] * q2[1] + q1[3] * q2[0];
    out[0] = w; out[1] = x; out[2] = y; out[3] = z;
}

void Class_Filter_VQF::quatSetToIdentity(double out[4])
{
    out[0] = 1;
    out[1] = 0;
    out[2] = 0;
    out[3] = 0;
}

void Class_Filter_VQF::quatRotate(const double q[4], const double v[3], double out[3])
{
    double x = (1 - 2*q[2]*q[2] - 2*q[3]*q[3])*v[0] + 2*v[1]*(q[2]*q[1] - q[0]*q[3]) + 2*v[2]*(q[0]*q[2] + q[3]*q[1]);
    double y = 2*v[0]*(q[0]*q[3] + q[2]*q[1]) + v[1]*(1 - 2*q[1]*q[1] - 2*q[3]*q[3]) + 2*v[2]*(q[2]*q[3] - q[1]*q[0]);
    double z = 2*v[0]*(q[3]*q[1] - q[0]*q[2]) + 2*v[1]*(q[0]*q[1] + q[3]*q[2]) + v[2]*(1 - 2*q[1]*q[1] - 2*q[2]*q[2]);
    out[0] = x; out[1] = y; out[2] = z;
}

double Class_Filter_VQF::norm(const double vec[], size_t N)
{
    double s = 0;
    for(size_t i = 0; i < N; i++) {
        s += vec[i]*vec[i];
    }
    return std::sqrt(s);
}

void Class_Filter_VQF::normalize(double vec[], size_t N)
{
    double n = norm(vec, N);
    if (n < EPS) {
        return;
    }
    for(size_t i = 0; i < N; i++) {
        vec[i] /= n;
    }
}

void Class_Filter_VQF::clip(double vec[], size_t N, double min, double max)
{
    for(size_t i = 0; i < N; i++) {
        if (vec[i] < min) {
            vec[i] = min;
        } else if (vec[i] > max) {
            vec[i] = max;
        }
    }
}

void Class_Filter_VQF::filterCoeffs(double tau, double Ts, double outB[3], double outA[2])
{
    assert(tau > 0);
    assert(Ts > 0);

    // disable filter and use direct passthrough when tau < Ts/2 to avoid instability
    // (this corresponds to fc exceeding 90% of the Nyquist frequency)
    if (tau < Ts/2) {
        outB[0] = 1;
        outB[1] = 0;
        outB[2] = 0;
        outA[0] = 0;
        outA[1] = 0;
        return;
    }

    // second order Butterworth filter based on https://stackoverflow.com/a/52764064
    double fc = (SQRT2 / (2.0*PI))/double(tau); // time constant of dampened, non-oscillating part of step response
    double C = std::tan(PI*fc*double(Ts));
    double D = C*C + std::sqrt(2)*C + 1;
    double b0 = C*C/D;
    outB[0] = b0;
    outB[1] = 2*b0;
    outB[2] = b0;
    // a0 = 1.0
    outA[0] = 2*(C*C-1)/D; // a1
    outA[1] = (1-std::sqrt(2)*C+C*C)/D; // a2
}

void Class_Filter_VQF::filterInitialState(double x0, const double b[3], const double a[2], double out[2])
{
    // initial state for steady state (equivalent to scipy.signal.lfilter_zi, obtained by setting y=x=x0 in the filter
    // update equation)
    out[0] = double(x0)*(1 - b[0]);
    out[1] = double(x0)*(b[2] - a[1]);
}

double Class_Filter_VQF::filterStep(double x, const double b[3], const double a[2], double state[2])
{
    // difference equations based on scipy.signal.lfilter documentation
    // assumes that a0 == 1.0
    double y = b[0]*double(x) + state[0];
    state[0] = b[1]*double(x) - a[0]*y + state[1];
    state[1] = b[2]*double(x) - a[1]*y;
    return y;
}

void Class_Filter_VQF::filterVec(const double x[], size_t N, double tau, double Ts, const double b[3],
                    const double a[2], double state[], double out[])
{
    assert(N>=2);

    // to avoid depending on a single sample, average the first samples (for duration tau)
    // and then use this average to calculate the filter initial state
    if (std::isnan(state[0])) { // initialization phase
        if (std::isnan(state[1])) { // first sample
            state[1] = 0; // state[1] is used to store the sample count
            for(size_t i = 0; i < N; i++) {
                state[2+i] = 0; // state[2+i] is used to store the sum
            }
        }
        state[1]++;
        for (size_t i = 0; i < N; i++) {
            state[2+i] += double(x[i]);
            out[i] = state[2+i]/state[1];
        }
        if (double(state[1])*Ts >= tau) {
            for(size_t i = 0; i < N; i++) {
               filterInitialState(out[i], b, a, state+2*i);
            }
        }
        return;
    }

    for (size_t i = 0; i < N; i++) {
        out[i] = filterStep(x[i], b, a, state+2*i);
    }
}

void Class_Filter_VQF::matrix3SetToScaledIdentity(double scale, double out[9])
{
    out[0] = scale;
    out[1] = 0.0;
    out[2] = 0.0;
    out[3] = 0.0;
    out[4] = scale;
    out[5] = 0.0;
    out[6] = 0.0;
    out[7] = 0.0;
    out[8] = scale;
}

void Class_Filter_VQF::matrix3Multiply(const double in1[9], const double in2[9], double out[9])
{
    double tmp[9];
    tmp[0] = in1[0]*in2[0] + in1[1]*in2[3] + in1[2]*in2[6];
    tmp[1] = in1[0]*in2[1] + in1[1]*in2[4] + in1[2]*in2[7];
    tmp[2] = in1[0]*in2[2] + in1[1]*in2[5] + in1[2]*in2[8];
    tmp[3] = in1[3]*in2[0] + in1[4]*in2[3] + in1[5]*in2[6];
    tmp[4] = in1[3]*in2[1] + in1[4]*in2[4] + in1[5]*in2[7];
    tmp[5] = in1[3]*in2[2] + in1[4]*in2[5] + in1[5]*in2[8];
    tmp[6] = in1[6]*in2[0] + in1[7]*in2[3] + in1[8]*in2[6];
    tmp[7] = in1[6]*in2[1] + in1[7]*in2[4] + in1[8]*in2[7];
    tmp[8] = in1[6]*in2[2] + in1[7]*in2[5] + in1[8]*in2[8];
    std::copy(tmp, tmp+9, out);
}

void Class_Filter_VQF::matrix3MultiplyTpsFirst(const double in1[9], const double in2[9], double out[9])
{
    double tmp[9];
    tmp[0] = in1[0]*in2[0] + in1[3]*in2[3] + in1[6]*in2[6];
    tmp[1] = in1[0]*in2[1] + in1[3]*in2[4] + in1[6]*in2[7];
    tmp[2] = in1[0]*in2[2] + in1[3]*in2[5] + in1[6]*in2[8];
    tmp[3] = in1[1]*in2[0] + in1[4]*in2[3] + in1[7]*in2[6];
    tmp[4] = in1[1]*in2[1] + in1[4]*in2[4] + in1[7]*in2[7];
    tmp[5] = in1[1]*in2[2] + in1[4]*in2[5] + in1[7]*in2[8];
    tmp[6] = in1[2]*in2[0] + in1[5]*in2[3] + in1[8]*in2[6];
    tmp[7] = in1[2]*in2[1] + in1[5]*in2[4] + in1[8]*in2[7];
    tmp[8] = in1[2]*in2[2] + in1[5]*in2[5] + in1[8]*in2[8];
    std::copy(tmp, tmp+9, out);
}

void Class_Filter_VQF::matrix3MultiplyTpsSecond(const double in1[9], const double in2[9], double out[9])
{
    double tmp[9];
    tmp[0] = in1[0]*in2[0] + in1[1]*in2[1] + in1[2]*in2[2];
    tmp[1] = in1[0]*in2[3] + in1[1]*in2[4] + in1[2]*in2[5];
    tmp[2] = in1[0]*in2[6] + in1[1]*in2[7] + in1[2]*in2[8];
    tmp[3] = in1[3]*in2[0] + in1[4]*in2[1] + in1[5]*in2[2];
    tmp[4] = in1[3]*in2[3] + in1[4]*in2[4] + in1[5]*in2[5];
    tmp[5] = in1[3]*in2[6] + in1[4]*in2[7] + in1[5]*in2[8];
    tmp[6] = in1[6]*in2[0] + in1[7]*in2[1] + in1[8]*in2[2];
    tmp[7] = in1[6]*in2[3] + in1[7]*in2[4] + in1[8]*in2[5];
    tmp[8] = in1[6]*in2[6] + in1[7]*in2[7] + in1[8]*in2[8];
    std::copy(tmp, tmp+9, out);
}

bool Class_Filter_VQF::matrix3Inv(const double in[9], double out[9])
{
    // in = [a b c; d e f; g h i]
    double A = double(in[4]*in[8] - in[5]*in[7]); // (e*i - f*h)
    double D = double(in[2]*in[7] - in[1]*in[8]); // -(b*i - c*h)
    double G = double(in[1]*in[5] - in[2]*in[4]); // (b*f - c*e)
    double B = double(in[5]*in[6] - in[3]*in[8]); // -(d*i - f*g)
    double E = double(in[0]*in[8] - in[2]*in[6]); // (a*i - c*g)
    double H = double(in[2]*in[3] - in[0]*in[5]); // -(a*f - c*d)
    double C = double(in[3]*in[7] - in[4]*in[6]); // (d*h - e*g)
    double F = double(in[1]*in[6] - in[0]*in[7]); // -(a*h - b*g)
    double I = double(in[0]*in[4] - in[1]*in[3]); // (a*e - b*d)

    double det = double(in[0])*A + double(in[1])*B + double(in[2])*C; // a*A + b*B + c*C;

    if (det >= double(-EPS) && det <= double(EPS)) {
        std::fill(out, out+9, 0);
        return false;
    }

    // out = [A D G; B E H; C F I]/det
    out[0] = A/det;
    out[1] = D/det;
    out[2] = G/det;
    out[3] = B/det;
    out[4] = E/det;
    out[5] = H/det;
    out[6] = C/det;
    out[7] = F/det;
    out[8] = I/det;

    return true;
}

void Class_Filter_VQF::setup()
{
    assert(coeffs.gyrTs > 0);
    assert(coeffs.accTs > 0);

    filterCoeffs(params.tauAcc, coeffs.accTs, coeffs.accLpB, coeffs.accLpA);


    coeffs.biasP0 = square(params.biasSigmaInit*double(100.0));
    // the system noise increases the variance from 0 to (0.1 /s)^2 in biasForgettingTime seconds
    coeffs.biasV = square(0.1*100.0)*coeffs.accTs/params.biasForgettingTime;

    double pMotion = square(params.biasSigmaMotion*double(100.0));
    coeffs.biasMotionW = square(pMotion) / coeffs.biasV + pMotion;
    coeffs.biasVerticalW = coeffs.biasMotionW / (std::max)(params.biasVerticalForgettingFactor, double(1e-10));

    double pRest = square(params.biasSigmaRest*double(100.0));
    coeffs.biasRestW = square(pRest) / coeffs.biasV + pRest;

    filterCoeffs(params.restFilterTau, coeffs.gyrTs, coeffs.restGyrLpB, coeffs.restGyrLpA);
    filterCoeffs(params.restFilterTau, coeffs.accTs, coeffs.restAccLpB, coeffs.restAccLpA);


    resetState();
}
