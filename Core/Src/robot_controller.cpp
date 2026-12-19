#include "robot_controller.hpp"
#include "usart.h"
#include "turn_profile.hpp"
#include <cstdio>

extern ModeManager mode_manager;
extern PhotoTransSensor photo_trans_sensor;
extern Motor motor_l;
extern Motor motor_r;
extern Log vel_log;

RobotController::RobotController(){
  this->is_running = true;
};

void RobotController::motorControl(float target_linear_vel, float target_angular_vel) {
    LinearVelocityPID::target_linear_vel = target_linear_vel;
    AngularVelocityPID::target_angular_vel = target_angular_vel;
    return;
}

void RobotController::allMotorStop() {
    LinearVelocityPID::target_accel_mm_s2 = 0.0f;
    LinearVelocityPID::target_linear_vel = 0.0;
    LinearVelocityPID::calculated_linear_vel = 0.0;
    AngularVelocityPID::target_angular_vel = 0.0;
    AngularVelocityPID::calculated_angular_vel = 0.0;
    LinearVelocityPID::current_distance = 0.0;
    motor_r.Stop();
    motor_l.Stop();
    this->is_running = false;
    return;
}

void RobotController::straight(float target_distance, bool is_wall_control) { // [mm]
   float diff = target_distance - LinearVelocityPID::current_distance;
    // float v_0 = 0.0; // [mm/sec]
    if(diff < RobotControllerParam::MIN_DISTANCE_TO_RUN) return;
    LinearVelocityPID::current_distance = 0.0;
    LinearVelocityPID::current_linear_vel = 0.0;

    float v_0 = LinearVelocityPID::current_linear_vel; // [mm/sec]
    float v_max = RobotControllerParam::MAX_SPEED; // [mm/sec]
    const float accel_mm_s2 = LinearVelocityPID::accel_limit_mm_s2; // [mm/sec^2]
    const float decel_mm_s2 = LinearVelocityPID::accel_limit_mm_s2; // [mm/sec^2]
    float t_acc = (v_max - v_0)/accel_mm_s2;
    float AL = 0.5*accel_mm_s2*t_acc*t_acc; // 加速距離[mm]
    float CL = target_distance - AL*2; // 定速距離[mm]
    if(CL <= 0) {
      CL = 0.0;
      AL = target_distance/2;
    }
    float DL = target_distance - AL - CL; // 減速距離[mm]

    // TIM9は1カウント10μs。直進開始前の経過時間は含めない。
    unsigned long prev_count = __HAL_TIM_GET_COUNTER(&htim9);
    float total_time = 0.0;
    this->allMotorStop();
    this->is_running = true;

    while (mode_manager.getCurrentMode() == Mode::ModeType::RUN) {
      unsigned long current_count = __HAL_TIM_GET_COUNTER(&htim9);
      unsigned long last_count = prev_count;
      float delta_time = calculateDeltaTime(current_count, last_count, 10000); // タイマーの最大カウント値を10000と仮定
      // 前回の指令更新から1ms経過するまで、
      // 目標速度と壁制御の計算をスキップする。
      if (is_wall_control && delta_time < 0.001f) continue;
      total_time += delta_time;
      prev_count = current_count;
      float diff = target_distance - LinearVelocityPID::current_distance;
      AngularVelocityPID::w_pid_error_sum = 0.0;
      
      const int left_front_adc = photo_trans_sensor.getCurrentADC(2);
      const int right_front_adc = photo_trans_sensor.getCurrentADC(1);
      const bool has_left_wall = left_front_adc > ADCParam::WALL_THRESHOLD;
      const bool has_right_wall = right_front_adc > ADCParam::WALL_THRESHOLD;

      // 壁なし・補正無効時は、直前の旋回指令を残さない。
      float wall_angular_vel_rad_s = 0.0f;
      if (is_wall_control) {
          if (has_left_wall && has_right_wall) {
              const int wall_sensor_error = (right_front_adc - left_front_adc) - ADCParam::SENSOR_OFFSET;
              wall_angular_vel_rad_s = wall_sensor_error * ADCParam::SENSOR_GAIN;
          } else if (ADCParam::ENABLE_SINGLE_WALL_CONTROL && has_right_wall) {
              const int16_t wall_sensor_error = photo_trans_sensor.getDiffADCRightOneWall();
              wall_angular_vel_rad_s = 2 * wall_sensor_error * ADCParam::SENSOR_GAIN_R;
          } else if (ADCParam::ENABLE_SINGLE_WALL_CONTROL && has_left_wall) {
              const int16_t wall_sensor_error = photo_trans_sensor.getDiffADCLeftOneWall();
              wall_angular_vel_rad_s = -wall_sensor_error * ADCParam::SENSOR_GAIN_L;
          }
      }
      AngularVelocityPID::target_angular_vel = wall_angular_vel_rad_s;

      // 目標距離に到達するまで走行し続ける
      if(diff < RobotControllerParam::MIN_DISTANCE_TO_RUN) break;
      float target_accel_mm_s2 = 0.0f;
      // 加速区間
      if(LinearVelocityPID::current_distance < AL){
        LinearVelocityPID::target_linear_vel += accel_mm_s2*delta_time;
        if (LinearVelocityPID::target_linear_vel < v_max) target_accel_mm_s2 = accel_mm_s2;
        // printf("accel, diff: %lf, target_vel: %lf, delta_time: %lf\n\r", diff, LinearVelocityPID::target_linear_vel, delta_time);
      }
      // 定速区間
      else if (LinearVelocityPID::current_distance >= AL && LinearVelocityPID::current_distance <= (AL+CL)) {
        LinearVelocityPID::target_linear_vel = v_max;
        // printf("const, diff: %lf, target_vel: %lf, delta_time: %lf\n\r", diff, v_max, delta_time);
      }
      // 減速区間
      else if (LinearVelocityPID::current_distance > (AL+CL) && LinearVelocityPID::current_distance <= (AL+CL+DL)) {
        LinearVelocityPID::target_linear_vel -= decel_mm_s2*delta_time;
        if(LinearVelocityPID::target_linear_vel < LinearVelocityPID::MIN_SPEED) {
          LinearVelocityPID::target_linear_vel = LinearVelocityPID::MIN_SPEED;
        }
        if (LinearVelocityPID::target_linear_vel > LinearVelocityPID::MIN_SPEED) target_accel_mm_s2 = -decel_mm_s2;
        // printf("decel, diff: %lf, target_vel: %lf, delta_time: %lf\n\r", diff, LinearVelocityPID::target_linear_vel, delta_time);
      }
      LinearVelocityPID::target_accel_mm_s2 = target_accel_mm_s2;
      if(LinearVelocityPID::target_linear_vel > v_max) LinearVelocityPID::target_linear_vel = v_max;
      if(LinearVelocityPID::target_linear_vel < 0) LinearVelocityPID::target_linear_vel = 0.0;
      if (!is_wall_control) printf("photo_diff: %d, adc_bat: %lf, calculated_linear_vel: %lf, calculated_angular_vel: %lf, motor_r.rotation_speed: %lf, motor_l.rotation_speed: %lf, motor_r.duty: %d, motor_l.duty: %d, target_angular_vel: %lf, current_angular_vel: %lf, current_deg: %d, diff: %lf\n\r", photo_trans_sensor.getDiffADCBothWall() + ADCParam::SENSOR_OFFSET, Battery::boot_voltage_v, LinearVelocityPID::calculated_linear_vel, AngularVelocityPID::calculated_angular_vel, motor_r.motor_speed_rad_s, motor_l.motor_speed_rad_s, motor_r.duty_ticks, motor_l.duty_ticks, AngularVelocityPID::target_angular_vel, AngularVelocityPID::current_angular_vel, radToDeg(AngularVelocityPID::current_angle), diff);
    }
    // LinearVelocityPID::current_distance = 0.0;
    this->allMotorStop();
    if (!is_wall_control) printf("stop\n\r");
    return;
}

void RobotController::turn_right(uint16_t target_deg) {
    turn(-static_cast<int>(target_deg));
}

void RobotController::turn_left(uint16_t target_deg) {
    turn(target_deg);
}

void RobotController::turn(int target_deg) {
    LinearVelocityPID::target_accel_mm_s2 = 0.0f;
    const float direction = target_deg < 0 ? -1.0f : 1.0f;
    const float target = fabsf(degToRad(target_deg));
    const uint32_t timeout = TurnProfile::timeoutMs(target);
    constexpr float timeoutToleranceRad = 2.0f * TurnProfile::radPerDeg;
    // 1周分の累積角をfloatで差し引くときの境界の丸め誤差（約0.00006°）。
    constexpr float roundingRad = 1.0e-6f;
    // TIM4割り込みで更新される角度を、旋回中も参照する。
    const volatile float& yaw = gyro.yaw_rad;
    const volatile float& actual_rad_s = gyro.angular_vel;
    turnStartRad = yaw;
    const uint32_t start = HAL_GetTick();
    uint32_t last = start;
    float target_angular_speed = 0.0f;
    AngularVelocityPID::target_angular_vel = 0.0f;
    CommonMotorControl::turning_in_place = true;

    while (true) {
        const uint32_t now = HAL_GetTick();
        const float yaw_rad = yaw;
        const float turned_rad = direction * (yaw_rad - turnStartRad);
        const float diff_rad = target - turned_rad;
        if (mode_manager.getCurrentMode() != Mode::ModeType::RUN || !std::isfinite(diff_rad)) {
            turnStatus = !std::isfinite(diff_rad) ? "invalid_yaw" : "cancelled";
            mode_manager.finishRun();
            break;
        }
        if (now - start >= timeout) {
            turnStatus = "timeout";
            // 旋回は必ず終了し、目標との差が2°以内なら次の辺へ進めるようRUNを保つ。
            if (fabsf(diff_rad) > timeoutToleranceRad + roundingRad) {
                mode_manager.finishRun();
            }
            break;
        }
        if (TurnProfile::reachedTarget(target, turned_rad, actual_rad_s)) {
            // 目標手前で角度と角速度の読み取りをまたいでTIM4が更新したら再判定する。
            if (diff_rad > 0.0f && yaw != yaw_rad) continue;
            turnStatus = "target";
            break;
        }
        if (now == last) continue;
        target_angular_speed = TurnProfile::nextAngularSpeed(
            target_angular_speed, diff_rad, (now - last) * 0.001f);
        AngularVelocityPID::target_angular_vel = direction * target_angular_speed;
        last = now;
    }
    CommonMotorControl::turning_in_place = false;
    turnStopRad = yaw;
    this->allMotorStop();
}

// タイマーのカウント値を基にデルタ時間を計算する関数
float RobotController::calculateDeltaTime(unsigned long current_count, unsigned long& prev_count, unsigned long timer_max_count) {
    unsigned long delta_count;
    if (current_count >= prev_count) {
        delta_count = current_count - prev_count;
    } else {
        delta_count = (timer_max_count - prev_count) + current_count; // オーバーフロー対応
    }
    prev_count = current_count;
    return delta_count * 10e-6; // マイクロ秒 -> 秒
}

float RobotController::getCalculatedLinearVel() {
    return LinearVelocityPID::calculated_linear_vel;
}

float RobotController::getCalculatedAngularVel() {
    return AngularVelocityPID::calculated_angular_vel;
}

float RobotController::getCurrentLinearVel() {
    return LinearVelocityPID::current_linear_vel;
}

float RobotController::getCurrentAngularVel() {
    return AngularVelocityPID::current_angular_vel;
}

void RobotController::mainControl(){
    // 走行後にUSBを接続してSW6で再読出しできるよう、直近の1組だけ保持する。
    static float linearSum = 0.0f;
    static float angularSum = 0.0f;
    static bool hasTurnLog = false;
    Mode::ModeType current_mode = mode_manager.getCurrentMode();

    if (ADCParam::WALL_SENSOR_MONITOR) {
        static uint32_t last_output_ms = 0;
        const uint32_t now_ms = HAL_GetTick();
        if (current_mode != Mode::ModeType::LOG || now_ms - last_output_ms < 100U) return;
        last_output_ms = now_ms;

        // 調整用の差はオフセットを引かず、表示した左右の値から計算する。
        const int left_front_adc = photo_trans_sensor.getCurrentADC(2);
        const int right_front_adc = photo_trans_sensor.getCurrentADC(1);
        printf("wall_adc: LL=%d, LF=%d, RF=%d, RR=%d, diff=%d\r\n",
               photo_trans_sensor.getCurrentADC(0), left_front_adc, right_front_adc,
               photo_trans_sensor.getCurrentADC(3), right_front_adc - left_front_adc);
        return;
    }

    if(current_mode == Mode::ModeType::RUN) {
      if(this->is_running){
        constexpr bool wall_straight_test = true;
        if (wall_straight_test) {
          this->straight(SECTION, true);
          mode_manager.finishRun();
          return;
        }
        // 右回りで1周。中止や大きな旋回誤差でRUNが解除されたら次の辺へ進まない。
        for (int side = 0; side < 4; ++side) {
          if (mode_manager.getCurrentMode() != Mode::ModeType::RUN) break;
          this->straight(SECTION, false);
          HAL_Delay(200);

          if (mode_manager.getCurrentMode() != Mode::ModeType::RUN) break;

          // TIM5の更新をまたがずに、旋回直前の積分値を同じ制御周期から取得する。
          const uint32_t mask = __get_PRIMASK();
          __disable_irq();
          linearSum = LinearVelocityPID::vel_pid_error_sum;
          angularSum = AngularVelocityPID::w_pid_error_sum;
          __set_PRIMASK(mask);
          this->turn_right(90);
          // 静止を仮定せず、停止指令後の角度変化を同じ時間幅で比較する。
          HAL_Delay(200);
          const volatile float& yaw = gyro.yaw_rad;
          turnAfter200msRad = yaw;
          hasTurnLog = true;
          if (!std::isfinite(turnAfter200msRad)) break;
        }
        mode_manager.finishRun();
      }
      return;
    }

    else if(current_mode == Mode::ModeType::LOG) {
      // ジャイロの符号を反転し、右回りを正の度数で表示する。
      constexpr float rightDeg = -180.0f / static_cast<float>(M_PI);
      static char line[512];
      const int length = hasTurnLog
          ? std::snprintf(line, sizeof(line),
                          "before_turn: vel_pid_error_sum=%.6f, w_pid_error_sum=%.6f\r\n"
                          "yaw_deg: start=%.3f, stop=%.3f, after_200ms=%.3f\r\n"
                          "turn_deg: to_stop=%.3f, total=%.3f, after_stop=%.3f\r\n"
                          "turn_status: %s\r\n",
                          linearSum, angularSum, turnStartRad * rightDeg,
                          turnStopRad * rightDeg, turnAfter200msRad * rightDeg,
                          (turnStopRad - turnStartRad) * rightDeg,
                          (turnAfter200msRad - turnStartRad) * rightDeg,
                          (turnAfter200msRad - turnStopRad) * rightDeg, turnStatus)
          // 走行前はTIM7が順番に更新している各センサーの最新値を左から順に表示する。
          : std::snprintf(line, sizeof(line),
                          "wall_adc: LL=%d, LF=%d, RF=%d, RR=%d\r\n",
                          photo_trans_sensor.getCurrentADC(0), photo_trans_sensor.getCurrentADC(2),
                          photo_trans_sensor.getCurrentADC(1), photo_trans_sensor.getCurrentADC(3));

      // 全行のUART送信が完了したときだけLEDで知らせる。
      if (length > 0 && length < static_cast<int>(sizeof(line)) &&
          HAL_UART_Transmit(&huart3, reinterpret_cast<uint8_t*>(line),
                            static_cast<uint16_t>(length), 100) == HAL_OK) {
        HAL_GPIO_WritePin(Debug_LED_GPIO_Port, Debug_LED_Pin, GPIO_PIN_RESET);
        HAL_Delay(100);
        HAL_GPIO_WritePin(Debug_LED_GPIO_Port, Debug_LED_Pin, GPIO_PIN_SET);
      }
      vel_log.printLog();
      HAL_Delay(2000);
      return;
    }

}
