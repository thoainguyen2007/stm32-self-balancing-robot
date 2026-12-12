#include "balance.h"
#include "mpu.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "debug.h"
#include <math.h>

static PID_t pid_angle;     /* vòng trong: góc -> PWM */
static PID_t pid_speed;     /* vòng ngoài: vận tốc -> góc đặt */

/* Nhịp 5 ms: ISR chỉ tăng bộ đếm, vòng lặp chính tự so với số đã xử lý
 * (đọc 32-bit là nguyên tử trên Cortex-M3 nên không cần tắt ngắt) */
static volatile uint32_t tick_isr = 0;
static uint32_t tick_seen = 0;
static uint32_t tick_overrun = 0;

static uint8_t initialized = 0;
static Balance_Status_t status = BALANCE_FAULT;
static uint32_t fall_count = 0;

static float speed_target = 0.0f;
static float turn_cmd = 0.0f;
static float angle_target = 0.0f;
static float pwm_balance = 0.0f;
static int16_t pwm_left = 0;
static int16_t pwm_right = 0;

static uint16_t recover_ticks = 0;
static uint8_t  speed_div = 0;
static float    speed_dt_acc = 0.0f;

static int16_t Balance_ToPwm(float value)
{
    if (value != value)                         /* NaN */
        return 0;

    if (value >  (float)MOTOR_PWM_MAX) value =  (float)MOTOR_PWM_MAX;
    if (value < -(float)MOTOR_PWM_MAX) value = -(float)MOTOR_PWM_MAX;

    return (int16_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

static float Balance_Clampf(float value, float limit)
{
    if (value >  limit) return  limit;
    if (value < -limit) return -limit;
    return value;
}

/* Dừng motor, xóa toàn bộ trạng thái điều khiển và chuyển sang trạng thái mới */
static void Balance_Halt(Balance_Status_t new_status)
{
    Motor_Stop();

    PID_Reset(&pid_angle);
    PID_Reset(&pid_speed);

    speed_target = 0.0f;
    turn_cmd = 0.0f;
    angle_target = 0.0f;
    pwm_balance = 0.0f;
    pwm_left = 0;
    pwm_right = 0;

    speed_div = 0;
    speed_dt_acc = 0.0f;
    recover_ticks = 0;

    status = new_status;
}

/* Một bước điều khiển khi xe đang RUNNING */
static void Balance_Control(float dt, float angle)
{
    /* ---- Vòng ngoài: vận tốc -> góc đặt (chạy chậm hơn vòng trong) ---- */
    if (BALANCE_ENABLE_SPEED_LOOP)
    {
        speed_dt_acc += dt;

        if (++speed_div >= BALANCE_SPEED_LOOP_DIV)
        {
            angle_target = PID_Compute(&pid_speed, speed_target,
                                       Encoder_GetSpeed().avg, speed_dt_acc);
            speed_div = 0;
            speed_dt_acc = 0.0f;
        }
    }
    else
    {
        angle_target = 0.0f;
    }

    /* ---- Vòng trong: góc -> PWM ----
     * Khâu D dùng trực tiếp gyro: d(sai số)/dt = -gyro (góc đặt coi như hằng).
     * PID cho u = Kp*(đặt - đo) + ..., xe chúi tới (đo > đặt) cần PWM dương
     * nên đảo dấu đầu ra. */
    float u = PID_ComputeWithRate(&pid_angle, angle_target, angle,
                                  -MPU_GetGyroRate(), dt);
    pwm_balance = -u;

    /* ---- Cộng/trừ lệnh rẽ rồi kẹp về [-3599, 3599] ---- */
    pwm_left  = Balance_ToPwm(pwm_balance + turn_cmd);
    pwm_right = Balance_ToPwm(pwm_balance - turn_cmd);

    Motor_SetSpeed(pwm_left, pwm_right);
}

HAL_StatusTypeDef Balance_Init(void)
{
    initialized = 0;
    status = BALANCE_FAULT;

    PID_Init(&pid_angle,
             BALANCE_ANGLE_KP_DEFAULT, BALANCE_ANGLE_KI_DEFAULT, BALANCE_ANGLE_KD_DEFAULT,
             -(float)MOTOR_PWM_MAX, (float)MOTOR_PWM_MAX, BALANCE_ANGLE_I_LIMIT);

    PID_Init(&pid_speed,
             BALANCE_SPEED_KP_DEFAULT, BALANCE_SPEED_KI_DEFAULT, BALANCE_SPEED_KD_DEFAULT,
             -BALANCE_ANGLE_TARGET_MAX_DEG, BALANCE_ANGLE_TARGET_MAX_DEG,
             BALANCE_SPEED_I_LIMIT_DEG);

    /* Motor trước tiên để chắc chắn động cơ đang dừng */
    if (Motor_Init() != HAL_OK)
    {
        Debug_Print("Motor Init: ERROR\r\n");
        return HAL_ERROR;
    }
    Debug_Print("Motor Init: OK\r\n");

    if (Encoder_Init() != HAL_OK)
    {
        Debug_Print("Encoder Init: ERROR\r\n");
        return HAL_ERROR;
    }
    Debug_Print("Encoder Init: OK\r\n");

    if (MPU_Init() != HAL_OK)
    {
        Debug_Print("MPU Init: ERROR\r\n");
        return HAL_ERROR;
    }
    Debug_Printf("MPU Init: OK (WHO_AM_I=0x%02X)\r\n", (unsigned)MPU_GetWhoAmI());

    Debug_Print("Giu xe THANG DUNG va DUNG YEN, dang calib gyro...\r\n");

    HAL_StatusTypeDef cal = HAL_BUSY;
    for (uint8_t i = 0; (i < 5) && (cal == HAL_BUSY); i++)
    {
        cal = MPU_Calibrate();
        if (cal == HAL_BUSY)
            Debug_Print("Xe dang rung/di chuyen, calib lai...\r\n");
    }

    if (cal != HAL_OK)
    {
        Debug_Print("MPU Calib: ERROR (motor se KHONG chay)\r\n");
        return HAL_ERROR;
    }

    Debug_Printf("MPU Calib: OK, goc ban dau=%s do\r\n", Debug_Fmt(MPU_GetAngle(), 2));
    Debug_Printf("PID goc : Kp=%s Ki=%s Kd=%s | vong van toc: %s\r\n",
                 Debug_Fmt(BALANCE_ANGLE_KP_DEFAULT, 2),
                 Debug_Fmt(BALANCE_ANGLE_KI_DEFAULT, 2),
                 Debug_Fmt(BALANCE_ANGLE_KD_DEFAULT, 2),
                 BALANCE_ENABLE_SPEED_LOOP ? "BAT" : "TAT");

    /* Bắt đầu ở FALLEN: chỉ tự chạy khi xe được giữ thẳng đủ lâu */
    Balance_Halt(BALANCE_FALLEN);

    tick_seen = tick_isr;
    tick_overrun = 0;
    fall_count = 0;
    initialized = 1;

    return HAL_OK;
}

void Balance_TickISR(void)
{
    tick_isr++;
}

void Balance_Update(void)
{
    if (!initialized)
        return;

    uint32_t now = tick_isr;
    uint32_t n = now - tick_seen;

    if (n == 0)
        return;

    tick_seen = now;
    if (n > 1)
        tick_overrun += n - 1;

    /* Nếu lỡ tick thì dt lớn tương ứng (dt thực tế đã trôi qua) */
    float dt = (float)n * BALANCE_LOOP_DT_S;

    /* ---- 1. Đọc cảm biến ---- */
    HAL_StatusTypeDef mpu_st = MPU_UpdateAngle(dt);
    Encoder_Update(dt);

    if (mpu_st != HAL_OK)
    {
        if (status == BALANCE_STOPPED)      /* đã dừng tay: motor tắt rồi, bỏ qua lỗi cảm biến */
            return;

        /* Lỗi lẻ tẻ: dùng tạm góc cũ. Lỗi liên tiếp: dừng motor */
        if ((MPU_GetFailStreak() >= BALANCE_MPU_FAIL_LIMIT) && (status != BALANCE_FAULT))
            Balance_Halt(BALANCE_FAULT);

        if (status == BALANCE_FAULT)
            return;
    }
    else if (status == BALANCE_FAULT)
    {
        /* Cảm biến sống lại: coi như xe đã ngã, chờ dựng thẳng */
        Balance_Halt(BALANCE_FALLEN);
    }

    float angle = MPU_GetAngle();

    /* ---- 2. Máy trạng thái ---- */
    switch (status)
    {
        case BALANCE_RUNNING:
            if (fabsf(angle) > BALANCE_FALL_ANGLE_DEG)
            {
                fall_count++;
                Balance_Halt(BALANCE_FALLEN);
            }
            else
            {
                Balance_Control(dt, angle);
            }
            break;

        case BALANCE_FALLEN:
            if (fabsf(angle) < BALANCE_RECOVER_ANGLE_DEG)
            {
                if (++recover_ticks >= BALANCE_RECOVER_TICKS)
                {
                    PID_Reset(&pid_angle);
                    PID_Reset(&pid_speed);
                    speed_div = 0;
                    speed_dt_acc = 0.0f;
                    status = BALANCE_RUNNING;
                }
            }
            else
            {
                recover_ticks = 0;
            }
            break;

        case BALANCE_STOPPED:
        case BALANCE_FAULT:
        default:
            break;
    }
}

void Balance_Stop(void)
{
    Balance_Halt(BALANCE_STOPPED);
}

HAL_StatusTypeDef Balance_Start(void)
{
    if (!initialized)
        return HAL_ERROR;

    if (status == BALANCE_STOPPED)
        Balance_Halt(BALANCE_FALLEN);

    return HAL_OK;
}

void Balance_SetCommand(float speed, float turn)
{
    /* Không nhận lệnh khi chưa chạy, tránh xe bất ngờ lao đi lúc vừa phục hồi */
    if (status != BALANCE_RUNNING)
    {
        speed_target = 0.0f;
        turn_cmd = 0.0f;
        return;
    }

    speed_target = Balance_Clampf(speed, BALANCE_SPEED_TARGET_MAX);
    turn_cmd     = Balance_Clampf(turn,  BALANCE_TURN_MAX);
}

static uint8_t Balance_GainValid(float gain)
{
    return (uint8_t)(isfinite(gain) && (gain >= 0.0f) && (gain <= BALANCE_GAIN_MAX));
}

HAL_StatusTypeDef Balance_SetPID(Balance_Loop_t loop, float kp, float ki, float kd)
{
    if (!Balance_GainValid(kp) || !Balance_GainValid(ki) || !Balance_GainValid(kd))
        return HAL_ERROR;

    switch (loop)
    {
        case BALANCE_LOOP_ANGLE:
            PID_SetTunings(&pid_angle, kp, ki, kd);
            return HAL_OK;

        case BALANCE_LOOP_SPEED:
            PID_SetTunings(&pid_speed, kp, ki, kd);
            return HAL_OK;

        default:
            return HAL_ERROR;
    }
}

Balance_State_t Balance_GetState(void)
{
    Balance_State_t s;
    Encoder_Speed_t spd = Encoder_GetSpeed();

    s.status       = status;
    s.angle        = MPU_GetAngle();
    s.gyro_rate    = MPU_GetGyroRate();
    s.speed_left   = spd.left;
    s.speed_right  = spd.right;
    s.speed_avg    = spd.avg;

    s.speed_target = speed_target;
    s.angle_target = angle_target;
    s.turn         = turn_cmd;

    s.pwm_balance  = pwm_balance;
    s.pwm_left     = pwm_left;
    s.pwm_right    = pwm_right;

    s.angle_kp = pid_angle.kp;
    s.angle_ki = pid_angle.ki;
    s.angle_kd = pid_angle.kd;
    s.speed_kp = pid_speed.kp;
    s.speed_ki = pid_speed.ki;
    s.speed_kd = pid_speed.kd;

    s.tick_total   = tick_isr;
    s.tick_overrun = tick_overrun;
    s.fall_count   = fall_count;

    return s;
}
