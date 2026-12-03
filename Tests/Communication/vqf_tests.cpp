#include "alg_filter_vqf.h"
#include "vqf.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>

namespace
{
constexpr double Pi = 3.14159265358979323846;
constexpr float Gravity = 9.80665f;
double maxQuaternionDifference = 0.0;
double maxBiasDifference = 0.0;

// Both implementations receive identical float samples and double periods.
// The reference is the independent, unmodified upstream implementation.
struct ComparedFilter
{
    Class_Filter_VQF filter;
    VQF reference{0.001, 0.00125};

    void Compare()
    {
        double refQuat[4];
        double refBias[3];
        float quat[4];
        float bias[3];
        reference.getQuat6D(refQuat);
        reference.getBiasEstimate(refBias);
        filter.getQuat6D(quat);
        filter.getBiasEstimate(bias);
        for (size_t i = 0; i < 4U; ++i)
        {
            const double error = std::fabs(quat[i] - refQuat[i]);
            maxQuaternionDifference = std::max(maxQuaternionDifference, error);
            assert(error < 1.0e-6);
        }
        for (size_t i = 0; i < 3U; ++i)
        {
            const double error = std::fabs(bias[i] - refBias[i]);
            maxBiasDifference = std::max(maxBiasDifference, error);
            assert(error < 1.0e-6);
        }
        assert(reference.getRestDetected() == filter.getRestDetected());
    }

    void Gyro(const float value[3])
    {
        assert(filter.updateGyr(value));
        const double sample[3] = {value[0], value[1], value[2]};
        reference.updateGyr(sample);
        Compare();
    }

    void Accel(const float value[3])
    {
        assert(filter.updateAcc(value));
        const double sample[3] = {value[0], value[1], value[2]};
        reference.updateAcc(sample);
        Compare();
    }
};

template<typename Callback>
void ForEachSample(uint64_t durationUs, Callback callback)
{
    uint64_t nextGyroUs = 1000U;
    uint64_t nextAccelUs = 1250U;
    while (std::min(nextGyroUs, nextAccelUs) <= durationUs)
    {
        if (nextGyroUs <= nextAccelUs)
        {
            callback(nextGyroUs, true);
            nextGyroUs += 1000U;
        }
        else
        {
            callback(nextAccelUs, false);
            nextAccelUs += 1250U;
        }
    }
}

void Euler(const Class_Filter_VQF &filter, float &yaw, float &pitch, float &roll)
{
    float q[4];
    filter.getQuat6D(q);
    Class_Filter_VQF::quatToEulerZYX(q, yaw, pitch, roll);
}

void TestGoldenAsyncMotion()
{
    ComparedFilter test;
    ForEachSample(12000000U, [&](uint64_t us, bool gyro)
    {
        const double t = us * 1.0e-6;
        if (gyro)
        {
            const float value[3] = {
                static_cast<float>(0.25 * std::sin(0.7 * t)),
                static_cast<float>(-0.18 * std::cos(0.4 * t)), 0.11f};
            test.Gyro(value);
        }
        else
        {
            const float value[3] = {
                static_cast<float>(0.4 * std::sin(0.3 * t)),
                static_cast<float>(-0.2 * std::cos(0.2 * t)),
                static_cast<float>(Gravity + 0.1 * std::sin(0.5 * t))};
            test.Accel(value);
        }
    });
}

void TestRestAndBiasConvergence()
{
    ComparedFilter test;
    const float inputBias[3] = {0.006f, -0.004f, 0.005f};
    const float accel[3] = {0.0f, 0.0f, Gravity};
    ForEachSample(30000000U, [&](uint64_t, bool gyro)
    {
        if (gyro)
        {
            test.Gyro(inputBias);
        }
        else
        {
            test.Accel(accel);
        }
    });
    assert(test.filter.getRestDetected());
    float bias[3];
    test.filter.getBiasEstimate(bias);
    for (size_t i = 0U; i < 3U; ++i)
    {
        assert(std::fabs(bias[i] - inputBias[i]) < 0.0001f);
    }
    float yaw, pitch, roll;
    Euler(test.filter, yaw, pitch, roll);
    assert(std::fabs(pitch) < 0.002f);
    assert(std::fabs(roll) < 0.002f);
}

void TestStaticTilt()
{
    ComparedFilter test;
    const double expectedRoll = Pi / 6.0;
    const double expectedPitch = -Pi / 9.0;
    const float gyro[3] = {};
    const float accel[3] = {
        static_cast<float>(-Gravity * std::sin(expectedPitch)),
        static_cast<float>(Gravity * std::cos(expectedPitch) * std::sin(expectedRoll)),
        static_cast<float>(Gravity * std::cos(expectedPitch) * std::cos(expectedRoll))};
    ForEachSample(20000000U, [&](uint64_t, bool isGyro)
    {
        if (isGyro)
        {
            test.Gyro(gyro);
        }
        else
        {
            test.Accel(accel);
        }
    });
    float yaw, pitch, roll;
    Euler(test.filter, yaw, pitch, roll);
    assert(std::fabs(pitch - expectedPitch) < 0.001);
    assert(std::fabs(roll - expectedRoll) < 0.001);
}

void TestThreeAxisRotation()
{
    for (size_t axis = 0U; axis < 3U; ++axis)
    {
        ComparedFilter test;
        double maximumError = 0.0;
        ForEachSample(6000000U, [&](uint64_t us, bool gyro)
        {
            const double angle = us > 4000000U ? (us - 4000000U) * 0.4e-6 : 0.0;
            if (gyro)
            {
                float value[3] = {};
                value[axis] = us > 4000000U ? 0.4f : 0.0f;
                test.Gyro(value);
            }
            else
            {
                float value[3] = {0.0f, 0.0f, Gravity};
                if (axis == 0U)
                {
                    value[1] = static_cast<float>(Gravity * std::sin(angle));
                    value[2] = static_cast<float>(Gravity * std::cos(angle));
                }
                else if (axis == 1U)
                {
                    value[0] = static_cast<float>(-Gravity * std::sin(angle));
                    value[2] = static_cast<float>(Gravity * std::cos(angle));
                }
                test.Accel(value);
            }
            float quat[4];
            test.filter.getQuat6D(quat);
            double expected[4] = {std::cos(angle / 2.0), 0.0, 0.0, 0.0};
            expected[axis + 1U] = std::sin(angle / 2.0);
            double distanceSquared = 0.0;
            for (size_t i = 0U; i < 4U; ++i)
            {
                const double difference = quat[i] - expected[i];
                distanceSquared += difference * difference;
            }
            maximumError = std::max(maximumError, 2.0 * std::sqrt(distanceSquared));
        });
        assert(maximumError < 0.003);
        std::printf("axis %u maximum orientation error %.6f rad\n",
                    static_cast<unsigned>(axis), maximumError);
    }
}

void TestVibrationRejection()
{
    ComparedFilter test;
    double maximumTilt = 0.0;
    ForEachSample(16000000U, [&](uint64_t us, bool gyro)
    {
        if (gyro)
        {
            const float value[3] = {};
            test.Gyro(value);
        }
        else
        {
            const double t = us * 1.0e-6;
            // Settle first, then apply lateral 20 Hz vibration of amplitude 0.8 g.
            const float vibration = us >= 5000000U
                ? static_cast<float>(0.8 * Gravity * std::sin(2.0 * Pi * 20.0 * t)) : 0.0f;
            const float value[3] = {0.0f, vibration, Gravity};
            test.Accel(value);
            if (us >= 6000000U)
            {
                float yaw, pitch, roll;
                Euler(test.filter, yaw, pitch, roll);
                maximumTilt = std::max(maximumTilt,
                    std::hypot(static_cast<double>(pitch), static_cast<double>(roll)));
            }
        }
    });
    assert(maximumTilt < Pi / 180.0);
    std::printf("20 Hz / 0.8 g maximum tilt %.6f deg (limit 1 deg)\n",
                maximumTilt * 180.0 / Pi);
}

void TestInvalidInputAndReset()
{
    ComparedFilter test;
    ForEachSample(5000000U, [&](uint64_t, bool gyro)
    {
        const float value[3] = {0.0f, 0.0f, gyro ? 0.0f : Gravity};
        if (gyro)
        {
            test.Gyro(value);
        }
        else
        {
            test.Accel(value);
        }
    });
    const float zero[3] = {};
    const float tiny[3] = {1.0e-8f, -1.0e-8f, 1.0e-8f};
    const float nanSample[3] = {std::numeric_limits<float>::quiet_NaN(), 0.0f, 1.0f};
    const float infSample[3] = {0.0f, std::numeric_limits<float>::infinity(), 1.0f};
    assert(!test.filter.updateAcc(zero));
    assert(!test.filter.updateAcc(tiny));
    assert(!test.filter.updateAcc(nanSample));
    assert(!test.filter.updateAcc(infSample));
    assert(!test.filter.updateGyr(nanSample));
    assert(!test.filter.updateGyr(infSample));
    assert(!test.filter.updateAcc(nullptr));
    assert(!test.filter.updateGyr(nullptr));
    test.Compare();
    const float accel[3] = {0.0f, 0.0f, Gravity};
    test.Gyro(zero);
    test.Accel(accel);
    test.filter.resetState();
    test.reference.resetState();
    test.Compare();
    assert(!test.filter.getRestDetected());
}

void TestEulerConversion()
{
    const float q[4] = {0.5f, 0.5f, 0.5f, 0.5f};
    float yaw, pitch, roll;
    Class_Filter_VQF::quatToEulerZYX(q, yaw, pitch, roll);
    assert(std::fabs(yaw - Pi / 2.0) < 1.0e-6);
    assert(std::fabs(pitch) < 1.0e-6);
    assert(std::fabs(roll - Pi / 2.0) < 1.0e-6);
    const float vertical[4] = {0.7071068f, 0.0f, 0.7071068f, 0.0f};
    Class_Filter_VQF::quatToEulerZYX(vertical, yaw, pitch, roll);
    assert(std::isfinite(pitch));
    assert(std::fabs(pitch - Pi / 2.0) < 0.001);
}
}

int main()
{
    TestGoldenAsyncMotion();
    TestRestAndBiasConvergence();
    TestStaticTilt();
    TestThreeAxisRotation();
    TestVibrationRejection();
    TestInvalidInputAndReset();
    TestEulerConversion();
    std::printf("golden maximum differences: quaternion %.3g, bias %.3g\n",
                maxQuaternionDifference, maxBiasDifference);
    std::puts("VQF tests passed");
}
