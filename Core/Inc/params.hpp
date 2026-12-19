#ifndef INC_PARAMS_HPP
#define INC_PARAMS_HPP
#include "main.h"

#define HALF_SECTION	(90)	//半区画の距離
#define SECTION		(180)

namespace MotorParam {
    // FAULHABER 1717T003SR。mV/rpmをV/(rad/s)、mNm/AをNm/Aに換算する。
    constexpr float ke_v_per_rad_s = 0.207e-3f * 60.0f / (2.0f * 3.14159265f);
    constexpr float kt_nm_per_a = 1.98e-3f;
    constexpr float resistance_ohm = 1.07f;
    constexpr float nominal_voltage_v = 3.0f;
    constexpr float turn_friction_v = 0.10f; // その場旋回の摩擦補償（試験値）
    constexpr float GEAR_RATIO = 43.0f / 13.0f;
    constexpr float mass_kg = 0.090f;
    constexpr float tire_radius_m = 0.0126f;
    const int bit = 4096; //
    const float stm32_vat = 3.3;
    const float BAT_RATIO = (25.0/10.0)*(stm32_vat/bit); // 電圧倍率(分圧)*（12bit=4096/3.3V)
    const float tread_width_m = 65.0f / 1000.0f; // 左右タイヤの中心間距離 [m]
    const uint8_t RATE = 1;
    const float PULSE_PER_TIRE_ONEROTATION = 54193.2; // タイヤ一回転あたりのパルス数：4096*4*(43/13) = 54193.2..
    const float DUTY_GAIN = 1.1; // 右モータのゲイン
    // 左にどんどん擦れている: 1.23
    // もっとずれた: 1.25
    // マシになった： 1.20
    // 変わらず： 1.15
    // 変わらず: 1.1
}

namespace LinearVelocityPID {
    constexpr float accel_limit_mm_s2 = 200.0f;
    extern volatile float target_accel_mm_s2; // 加速度
    extern float vel_pid_error_sum;
    extern float target_linear_vel;
    extern float current_linear_vel;
    extern float calculated_linear_vel;
    extern float current_distance;
    const float Kp = 10.0;
    const float Ki = 0.3;
    const float Kd = 0.0;
    const uint16_t MAX_PID_ERROR_SUM = 10;
    const int16_t MIN_PID_ERROR_SUM = 0;
    const float MAX_SPEED = 1000.0; // [mm/s]
    const float MIN_SPEED = 100.0; // [mm/s]
}

namespace AngularVelocityPID {
    extern float target_alpha;  // 角加速度
    extern float w_pid_error_sum;
    extern float target_angular_vel;
    extern float current_angular_vel;
    extern float calculated_angular_vel;
    extern float current_angle;
    const float Kp = 18.0f;
    const float Ki = 0.14f;
    const float Kd = 0.0;
    // TODO: PIDのパラメータ調整
    const uint16_t MAX_PID_ERROR_SUM = 60;
    const int16_t MIN_PID_ERROR_SUM = 0;
}

namespace Battery {
    extern float boot_voltage_v;
}

namespace RobotControllerParam {
    const float MAX_SPEED = 300.0; // [mm/s]
    const float MAX_OMEGA = 200.0; // [rad/s]
    // const float ACCEL = 50; // [mm/s^2]
    // const float DECEL = 50; // [mm/s^2]
    const float TARGET_DISTANCE = 0.3;
    const int MIN_DISTANCE_TO_RUN = 5;
}

namespace Mode {
    enum class ModeType {
        WAIT,
        RUN,
        LOG
    };
}

namespace ADCParam {
    // LED調整中はSW5を無効にする。通常走行に戻すときはfalseで再ビルドする。
    constexpr bool WALL_SENSOR_MONITOR = false;
    // 左センサadc_val[0]: 中心, 50~72   | 左壁, 297~310 | 右壁, 27~48   | 前壁, 770~778 
    // 右センサadc_val[3]: 中心, 27~40   | 左壁, 6~10    | 右壁, 528~531 | 前壁, 650~651
    // 左前センサadc_val[2]: 中心, 360~373 | 左壁, 413~427 | 右壁, 244~256
    // 右前センサadc_val[1]: 中心, 555~564 | 左壁, 265~271 | 右壁, 1320~1336 
    // LED調整後の通路中央での測定値（RF 710 − LF 727 = −17）。
    constexpr int SENSOR_OFFSET = -17;
    constexpr int WALL_THRESHOLD = 100;
    constexpr float SENSOR_GAIN = 0.0005f; // [rad/s/count] 両壁制御の試験値

    // 両壁制御の単独試験中。片壁制御を使う前に左右の基準値、偏差の符号、左ゲインの整数除算を見直す。
    constexpr bool ENABLE_SINGLE_WALL_CONTROL = false;
    const int SENSOR_OFFSET_L = 373;
    const int SENSOR_OFFSET_R = 564;
    const float SENSOR_GAIN_R = 1.0/1000; // 2.61666 → 1000
    const float SENSOR_GAIN_L = 5/1000; // 2.61666 → 1000
    const int SENSOR_COUNT = 4;
}

#endif // INC_PARAMS_HPP
