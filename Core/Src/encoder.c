#include "encoder.h"

static TIM_HandleTypeDef *enc_left  = NULL;
static TIM_HandleTypeDef *enc_right = NULL;

static uint16_t last_left  = 0;
static uint16_t last_right = 0;

static int32_t total_left  = 0;
static int32_t total_right = 0;

static Encoder_Speed_t speed = {0.0f, 0.0f, 0.0f};

HAL_StatusTypeDef Encoder_Init(void)
{
    enc_left  = ENCODER_LEFT_TIM;
    enc_right = ENCODER_RIGHT_TIM;

    if (enc_left == NULL || enc_right == NULL)
        return HAL_ERROR;

    __HAL_TIM_SET_COUNTER(enc_left, 0);
    __HAL_TIM_SET_COUNTER(enc_right, 0);

    if (HAL_TIM_Encoder_Start(enc_left, TIM_CHANNEL_ALL) != HAL_OK)
        return HAL_ERROR;

    if (HAL_TIM_Encoder_Start(enc_right, TIM_CHANNEL_ALL) != HAL_OK)
    {
        HAL_TIM_Encoder_Stop(enc_left, TIM_CHANNEL_ALL);
        return HAL_ERROR;
    }

    last_left  = 0;
    last_right = 0;
    total_left  = 0;
    total_right = 0;
    speed.left = speed.right = speed.avg = 0.0f;

    return HAL_OK;
}

void Encoder_Update(float dt)
{
    if (enc_left == NULL || enc_right == NULL || dt <= 0.0f)
        return;

    uint16_t now_left  = (uint16_t)__HAL_TIM_GET_COUNTER(enc_left);
    uint16_t now_right = (uint16_t)__HAL_TIM_GET_COUNTER(enc_right);

    /* Hiệu 16-bit có dấu: tự xử lý tràn 65535 -> 0 và 0 -> 65535,
     * không cần reset bộ đếm nên không bao giờ mất xung */
    int32_t diff_left  = (int16_t)(uint16_t)(now_left  - last_left)  * ENCODER_LEFT_SIGN;
    int32_t diff_right = (int16_t)(uint16_t)(now_right - last_right) * ENCODER_RIGHT_SIGN;

    last_left  = now_left;
    last_right = now_right;

    total_left  += diff_left;
    total_right += diff_right;

    float raw_left  = (float)diff_left  / (ENCODER_PULSES_PER_REV * dt);
    float raw_right = (float)diff_right / (ENCODER_PULSES_PER_REV * dt);

    speed.left  += ENCODER_SPEED_LPF_ALPHA * (raw_left  - speed.left);
    speed.right += ENCODER_SPEED_LPF_ALPHA * (raw_right - speed.right);
    speed.avg    = 0.5f * (speed.left + speed.right);
}

Encoder_Speed_t Encoder_GetSpeed(void)
{
    return speed;
}

void Encoder_GetCounts(int32_t *left, int32_t *right)
{
    if (left  != NULL) *left  = total_left;
    if (right != NULL) *right = total_right;
}

void Encoder_GetTurns(float *left, float *right)
{
    if (left  != NULL) *left  = (float)total_left  / ENCODER_PULSES_PER_REV;
    if (right != NULL) *right = (float)total_right / ENCODER_PULSES_PER_REV;
}
