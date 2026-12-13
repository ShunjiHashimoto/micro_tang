/*
 * motor.cpp
 *
 *  Created on: 2023/06/25
 *      Author: hashimoto
 */

#include "motor.hpp"
#include <cmath>

extern Encoder encoder_r;
extern Encoder encoder_l;
extern Gyro gyro;
extern ModeManager mode_manager;

// 参照渡しの場合は、htim1は直接渡す
Motor motor_l(htim1, Motor_Mode_Pin, GPIO_PIN_SET, MotorL_TIM1_CH1_Pin, TIM_CHANNEL_2, -1);
Motor motor_r(htim1, Motor_Mode_Pin, GPIO_PIN_SET, MotorR_TIM1_CH3_Pin, TIM_CHANNEL_4, 1);
LedBlink ledBlink;
volatile bool CommonMotorControl::turning_in_place = false;

extern "C" {
    void pwmControl() {
        Mode::ModeType current_mode = mode_manager.getCurrentMode();
        if(current_mode == Mode::ModeType::WAIT || current_mode == Mode::ModeType::LOG) {
            // CommonMotorControl::resetTargetVelocity();
            motor_r.Stop();
            motor_l.Stop();
            return;
        }
        const float torque_nm = CommonMotorControl::calcTorque(LinearVelocityPID::target_accel_mm_s2);
        LinearVelocityPID::current_linear_vel = CommonMotorControl::calcCurrentLinearVel(encoder_r.rotation_speed, encoder_l.rotation_speed); //[mm]
        LinearVelocityPID::current_distance += LinearVelocityPID::current_linear_vel * 0.001;; // [mm/sec]*0.001[sec]
        AngularVelocityPID::current_angular_vel  = gyro.angular_vel;
        AngularVelocityPID::current_angle = gyro.yaw_rad;

        LinearVelocityPID::calculated_linear_vel  = Motor::linearVelocityPIDControl(LinearVelocityPID::target_linear_vel, LinearVelocityPID::current_linear_vel, LinearVelocityPID::vel_pid_error_sum);
        AngularVelocityPID::calculated_angular_vel = Motor::angularVelocityPIDControl(AngularVelocityPID::target_angular_vel, AngularVelocityPID::current_angular_vel, AngularVelocityPID::w_pid_error_sum);
        motor_r.motor_speed_rad_s = motor_r.calcMotorSpeed(LinearVelocityPID::calculated_linear_vel, AngularVelocityPID::calculated_angular_vel);
        motor_l.motor_speed_rad_s = motor_l.calcMotorSpeed(LinearVelocityPID::calculated_linear_vel, AngularVelocityPID::calculated_angular_vel);
        const int duty_r_ticks = motor_r.calcDuty(torque_nm);
        const int duty_l_ticks = motor_l.calcDuty(torque_nm);
        motor_r.duty_ticks = abs(duty_r_ticks);
        motor_l.duty_ticks = abs(duty_l_ticks);
        motor_r.Run(duty_r_ticks < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
        motor_l.Run(duty_l_ticks < 0 ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }
}

float CommonMotorControl::calcTorque(float accel_mm_s2) {
    // https://github.com/meganetaaan/M5Mouse/blob/master/mouse/motor.js
    const float accel_m_s2 = accel_mm_s2 * 0.001f;
    return MotorParam::mass_kg * accel_m_s2 * MotorParam::tire_radius_m / (2.0f * MotorParam::GEAR_RATIO);
}

// 車体の線形速度v[mm/s]を計算, rotation_speedはモータ（車輪ではなく）の角速度w[rad/s]
float CommonMotorControl::calcCurrentLinearVel(float rotation_speed_r, float rotation_speed_l) {
    // エンコーダから計算されたrotation_speedは車輪の回転速度
    float wheel_speed_r = rotation_speed_r;
    float wheel_speed_l = rotation_speed_l;
    return 1000*((MotorParam::tire_radius_m*wheel_speed_r) + (MotorParam::tire_radius_m*wheel_speed_l))/2.0;
}

void CommonMotorControl::resetTargetVelocity() {
    LinearVelocityPID::target_accel_mm_s2 = 0.0f;
    LinearVelocityPID::target_linear_vel = 0.0;
    AngularVelocityPID::target_angular_vel = 0.0;
    LinearVelocityPID::current_distance = 0.0;
    AngularVelocityPID::current_angle = 0.0;
    // TODO: encoder値やpwm制御の値をリセット
    resetEncoder(&encoder_l);
    resetEncoder(&encoder_r);
    return;
}

Motor::Motor(TIM_HandleTypeDef &htim_x, uint16_t mode_channel, GPIO_PinState mode, uint16_t direction_channel, uint16_t duty_channel, int16_t left_or_right)
    : htim_x(htim_x), mode_channel(mode_channel), mode(mode), direction_channel(direction_channel), duty_channel(duty_channel), left_or_right(left_or_right) {
}

float Motor::calcMotorSpeed(float calculated_linear_vel, float calculated_angular_vel){
    const float wheel_speed_m_s = calculated_linear_vel * 0.001f
        + left_or_right * MotorParam::tread_width_m * 0.5f * calculated_angular_vel;
    return wheel_speed_m_s / MotorParam::tire_radius_m * MotorParam::GEAR_RATIO;
}

float Motor::linearVelocityPIDControl(float target_linear_vel, float current_linear_vel, float &pid_error_sum){
    float pid_error = LinearVelocityPID::Kp*(target_linear_vel - current_linear_vel)+ LinearVelocityPID::Ki*pid_error_sum;
    pid_error_sum += target_linear_vel - current_linear_vel;
    if(pid_error_sum > LinearVelocityPID::MAX_PID_ERROR_SUM) {
        pid_error_sum = LinearVelocityPID::MAX_PID_ERROR_SUM;
    }
    if(LinearVelocityPID::MAX_SPEED < abs(target_linear_vel + pid_error)){
        return (target_linear_vel+pid_error) > 0 ? RobotControllerParam::MAX_SPEED : 0.0;
    }
    if(target_linear_vel + pid_error <0) return 0.0;
    return target_linear_vel + pid_error;
}

float Motor::angularVelocityPIDControl(float target_angular_vel, float current_angular_vel, float &pid_error_sum){
    float pid_error = AngularVelocityPID::Kp*(target_angular_vel - current_angular_vel)+ AngularVelocityPID::Ki*pid_error_sum;
    pid_error_sum += target_angular_vel - current_angular_vel;
    if(abs(pid_error_sum) > AngularVelocityPID::MAX_PID_ERROR_SUM) {
        pid_error_sum = (pid_error_sum > 0 ? AngularVelocityPID::MAX_PID_ERROR_SUM : -AngularVelocityPID::MAX_PID_ERROR_SUM);
    }
    if(RobotControllerParam::MAX_OMEGA < abs(target_angular_vel + pid_error)){
        return target_angular_vel > 0 ? RobotControllerParam::MAX_OMEGA : -RobotControllerParam::MAX_OMEGA;
    }
    return target_angular_vel + pid_error;
}

int Motor::calcDuty(float torque_nm) {
    // https://github.com/meganetaaan/M5Mouse/blob/master/mouse/motor.js
    const float boot_v = Battery::boot_voltage_v;
    if (boot_v <= 0.0f) return 0;
    const float gain = left_or_right > 0 ? MotorParam::DUTY_GAIN : 1.0f;
    float requested_v = gain * (MotorParam::resistance_ohm * torque_nm / MotorParam::kt_nm_per_a
                                      + MotorParam::ke_v_per_rad_s * motor_speed_rad_s);
    if (!std::isfinite(requested_v)) return 0;
    // 壁制御や停止時には加算せず、旋回中も逆向きの制動指令はそのまま使う。
    if (CommonMotorControl::turning_in_place) {
        const float wheel_direction = left_or_right * AngularVelocityPID::target_angular_vel;
        if (wheel_direction * requested_v > 0.0f) {
            requested_v += copysignf(MotorParam::turn_friction_v, requested_v);
        }
    }
    // 右輪補正後に平均電圧を制限し、符号を保ったままタイマーのカウントに変換する。
    const float limit_v = fminf(MotorParam::nominal_voltage_v, boot_v);
    const float limited_v = fmaxf(-limit_v, fminf(requested_v, limit_v));
    const uint32_t period_ticks = htim_x.Init.Period + 1;
    return static_cast<int>(period_ticks * limited_v / boot_v);
}

void Motor::Run(GPIO_PinState direction) {
    if(this->duty_ticks == 0) {
        this->Stop();
        return;
    }
    HAL_GPIO_WritePin(GPIOA, this->mode_channel, this->mode);
    HAL_GPIO_WritePin(GPIOA, this->direction_channel, direction);
    //  duty デューティ比 {右：TIM_CHANNEL_4, 左：TIM_CHANNEL_2}
    __HAL_TIM_SET_COMPARE(&htim_x, this->duty_channel, this->duty_ticks);
    HAL_TIM_PWM_Start(&htim_x, this->duty_channel);
}

void Motor::Stop() {
    HAL_TIM_PWM_Stop(&htim_x, this->duty_channel);
}
