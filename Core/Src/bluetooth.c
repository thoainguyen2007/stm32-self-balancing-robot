#include "bluetooth.h"
#include "balance.h"
#include "motor.h"
#include "encoder.h"
#include "mpu.h"
#include "debug.h"          /* chỉ dùng Debug_Fmt (float -> chuỗi) */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <ctype.h>

static UART_HandleTypeDef *bt_uart = NULL;

/* ---------------- RX: ISR -> ring -> Process ---------------- */
static uint8_t rx_byte;
static volatile uint8_t  rx_ring[BLUETOOTH_RX_RING_SIZE];
static volatile uint16_t rx_head = 0;       /* chỉ ISR ghi */
static volatile uint16_t rx_tail = 0;       /* chỉ Process ghi */
static volatile uint32_t rx_dropped = 0;

static char    line[BLUETOOTH_LINE_MAX];
static uint8_t line_len = 0;
static uint8_t line_overflow = 0;

/* ---------------- TX: hàng đợi + HAL_UART_Transmit_IT ---------------- */
static uint8_t           tx_buf[BLUETOOTH_TX_RING_SIZE];
static volatile uint16_t tx_head = 0;       /* chỉ Process (main) ghi */
static volatile uint16_t tx_tail = 0;       /* chỉ ngắt TX ghi */
static volatile uint16_t tx_len  = 0;       /* số byte đang truyền */
static volatile uint8_t  tx_busy = 0;
static volatile uint32_t tx_dropped = 0;

/* Bắt đầu gửi đoạn liền kề tiếp theo. CHỈ gọi khi đã tắt ngắt hoặc đang trong ISR */
static void BT_TxKick(void)
{
    if (tx_busy || tx_head == tx_tail)
        return;

    uint16_t len = (tx_head > tx_tail) ? (uint16_t)(tx_head - tx_tail)
                                       : (uint16_t)(BLUETOOTH_TX_RING_SIZE - tx_tail);
    tx_len  = len;
    tx_busy = 1;

    if (HAL_UART_Transmit_IT(bt_uart, &tx_buf[tx_tail], len) != HAL_OK)
    {
        tx_len  = 0;
        tx_busy = 0;        /* thử lại ở lần Bluetooth_Print sau */
    }
}

static void BT_Send(const char *s, size_t n)
{
    if (bt_uart == NULL || n == 0)
        return;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint16_t head = tx_head;
    uint16_t used = (uint16_t)((head + BLUETOOTH_TX_RING_SIZE - tx_tail) % BLUETOOTH_TX_RING_SIZE);
    uint16_t free_bytes = (uint16_t)(BLUETOOTH_TX_RING_SIZE - 1 - used);
    __set_PRIMASK(primask);

    if (n > free_bytes)
    {
        tx_dropped++;
        return;
    }

    /* Vùng [head, head+n) chưa ai dùng nên chép ra ngoài vùng tắt ngắt được */
    for (size_t i = 0; i < n; i++)
    {
        tx_buf[head] = (uint8_t)s[i];
        head = (uint16_t)((head + 1) % BLUETOOTH_TX_RING_SIZE);
    }

    primask = __get_PRIMASK();
    __disable_irq();
    tx_head = head;
    BT_TxKick();
    __set_PRIMASK(primask);
}

void Bluetooth_Print(const char *str)
{
    if (str != NULL)
        BT_Send(str, strlen(str));
}

void Bluetooth_Printf(const char *format, ...)
{
    char msg[BLUETOOTH_REPLY_MAX];
    va_list args;
    va_start(args, format);
    int n = vsnprintf(msg, sizeof(msg), format, args);
    va_end(args);

    if (n > 0)
    {
        if ((size_t)n >= sizeof(msg))
            n = (int)sizeof(msg) - 1;
        BT_Send(msg, (size_t)n);
    }
}

/* ================================================================== */
/*  Ngắt UART                                                          */
/* ================================================================== */
HAL_StatusTypeDef Bluetooth_Init(void)
{
    bt_uart = BLUETOOTH_UART_HANDLE;
    if (bt_uart == NULL)
        return HAL_ERROR;

    rx_head = rx_tail = 0;
    tx_head = tx_tail = tx_len = 0;
    tx_busy = 0;
    line_len = 0;
    line_overflow = 0;

    if (HAL_UART_Receive_IT(bt_uart, &rx_byte, 1) != HAL_OK)
        return HAL_ERROR;

    Bluetooth_Print("\r\n[BT] San sang. Go HELP de xem lenh.\r\n");
    return HAL_OK;
}

void Bluetooth_RxCallback(UART_HandleTypeDef *huart)
{
    if (huart != bt_uart)
        return;

    uint16_t next = (uint16_t)((rx_head + 1) % BLUETOOTH_RX_RING_SIZE);
    if (next != rx_tail)
    {
        rx_ring[rx_head] = rx_byte;
        rx_head = next;
    }
    else
    {
        rx_dropped++;
    }

    HAL_UART_Receive_IT(bt_uart, &rx_byte, 1);
}

void Bluetooth_TxCallback(UART_HandleTypeDef *huart)
{
    if (huart != bt_uart)
        return;

    tx_tail = (uint16_t)((tx_tail + tx_len) % BLUETOOTH_TX_RING_SIZE);
    tx_len  = 0;
    tx_busy = 0;
    BT_TxKick();
}

void Bluetooth_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != bt_uart)
        return;

    /* Lỗi overrun làm HAL dừng nhận: bật lại (trả BUSY vô hại nếu vẫn đang nhận) */
    HAL_UART_Receive_IT(bt_uart, &rx_byte, 1);

    /* Nếu đường TX bị ngắt giữa chừng thì cho gửi lại đoạn đang dở */
    if (tx_busy && bt_uart->gState == HAL_UART_STATE_READY)
    {
        tx_busy = 0;
        tx_len  = 0;
        BT_TxKick();
    }
}

/* ================================================================== */
/*  Xử lý lệnh                                                         */
/* ================================================================== */
static int BT_ParseFloat(const char *s, float *out)
{
    if (s == NULL)
        return 0;

    char *end;
    float v = strtof(s, &end);
    if (end == s || *end != '\0' || !isfinite(v))
        return 0;

    *out = v;
    return 1;
}

static const char *BT_StatusName(Balance_Status_t s)
{
    switch (s)
    {
        case BALANCE_RUNNING: return "RUNNING";
        case BALANCE_FALLEN:  return "FALLEN(cho giu thang)";
        case BALANCE_FAULT:   return "FAULT";
        case BALANCE_STOPPED: return "STOPPED";
        default:              return "?";
    }
}

static void BT_PrintPid(void)
{
    Balance_State_t s = Balance_GetState();
    Bluetooth_Printf("[PID] KP=%s KI=%s KD=%s\r\n",
                     Debug_Fmt(s.angle_kp, 3), Debug_Fmt(s.angle_ki, 3),
                     Debug_Fmt(s.angle_kd, 3));
}

static void BT_PrintSpid(void)
{
    Balance_State_t s = Balance_GetState();
    Bluetooth_Printf("[SPD] LOOP=%d KP=%s KI=%s KD=%s tgt=%s\r\n",
                     BALANCE_ENABLE_SPEED_LOOP ? 1 : 0,
                     Debug_Fmt(s.speed_kp, 3), Debug_Fmt(s.speed_ki, 3),
                     Debug_Fmt(s.speed_kd, 3), Debug_Fmt(s.speed_target, 2));
}

/* SKP/SKI/SKD <so> | SPID <kp> <ki> <kd> : chỉ chạy khi vòng ngoài được BẬT */
static void BT_HandleSpeedPid(const char *cmd, const char *a1, const char *a2, const char *a3)
{
    if (!BALANCE_ENABLE_SPEED_LOOP)
    {
        Bluetooth_Print("ERR: SPEED_LOOP=0 (dat BALANCE_ENABLE_SPEED_LOOP=1 trong balance.h)\r\n");
        return;
    }

    Balance_State_t s = Balance_GetState();
    float kp = s.speed_kp, ki = s.speed_ki, kd = s.speed_kd;
    float v1, v2, v3;

    if (!strcmp(cmd, "SPID"))
    {
        if (!BT_ParseFloat(a1, &v1) || !BT_ParseFloat(a2, &v2) || !BT_ParseFloat(a3, &v3))
        {
            Bluetooth_Print("ERR cu phap: SPID <kp> <ki> <kd>\r\n");
            return;
        }
        kp = v1; ki = v2; kd = v3;
    }
    else
    {
        if (!BT_ParseFloat(a1, &v1))
        {
            Bluetooth_Print("ERR cu phap: SKP <so>\r\n");
            return;
        }
        if      (cmd[2] == 'P') kp = v1;
        else if (cmd[2] == 'I') ki = v1;
        else                    kd = v1;
    }

    if (Balance_SetPID(BALANCE_LOOP_SPEED, kp, ki, kd) == HAL_OK)
    {
        Bluetooth_Print("OK ");
        BT_PrintSpid();
    }
    else
        Bluetooth_Printf("ERR he so phai trong 0..%d\r\n", (int)BALANCE_GAIN_MAX);
}

static void BT_PrintStatus(void)
{
    Balance_State_t s = Balance_GetState();
    float turn_l, turn_r;
    Encoder_GetTurns(&turn_l, &turn_r);

    Bluetooth_Printf("[BAL] %s | goc=%s gyro=%s dat=%s\r\n",
                     BT_StatusName(s.status),
                     Debug_Fmt(s.angle, 2), Debug_Fmt(s.gyro_rate, 1),
                     Debug_Fmt(s.angle_target, 2));
    BT_PrintPid();
    BT_PrintSpid();
    Bluetooth_Printf("[CFG] DZ=%u OFF=%s deg\r\n",
                     (unsigned)Motor_GetDeadzone(), Debug_Fmt(MPU_GetAngleOffset(), 2));
    Bluetooth_Printf("[OUT] PWM L=%d R=%d | toc do L=%s R=%s avg=%s v/s\r\n",
                     (int)s.pwm_left, (int)s.pwm_right,
                     Debug_Fmt(s.speed_left, 2), Debug_Fmt(s.speed_right, 2),
                     Debug_Fmt(s.speed_avg, 2));
    Bluetooth_Printf("[ENC] vong tich luy L=%s R=%s (lan xe TIEN: ca 2 phai TANG)\r\n",
                     Debug_Fmt(turn_l, 2), Debug_Fmt(turn_r, 2));
    Bluetooth_Printf("[SYS] nga=%lu tick_tre=%lu bt_rx_mat=%lu bt_tx_mat=%lu\r\n",
                     (unsigned long)s.fall_count, (unsigned long)s.tick_overrun,
                     (unsigned long)rx_dropped, (unsigned long)tx_dropped);
}

static void BT_PrintHelp(void)
{
    Bluetooth_Print("KP/KI/KD <so> | PID <kp> <ki> <kd>   (vong goc)\r\n"
                    "SKP/SKI/SKD <so> | SPID <kp> <ki> <kd> (vong van toc)\r\n"
                    "DZ <0..1000> | OFF <do>\r\n"
                    "START | STOP | GET | STATUS | HELP\r\n");
    Bluetooth_Printf("SPEED_LOOP=%d%s\r\n", BALANCE_ENABLE_SPEED_LOOP ? 1 : 0,
                     BALANCE_ENABLE_SPEED_LOOP ? "" : " (lenh S* bi khoa)");
}

static void BT_Execute(char *text)
{
    /* Chuẩn hóa: chữ HOA, '=' và ':' thành khoảng trắng */
    for (char *p = text; *p != '\0'; p++)
    {
        if (*p == '=' || *p == ':')
            *p = ' ';
        else
            *p = (char)toupper((unsigned char)*p);
    }

    char *save = NULL;
    char *cmd = strtok_r(text, " \t", &save);
    if (cmd == NULL)
        return;

    char *a1 = strtok_r(NULL, " \t", &save);
    char *a2 = strtok_r(NULL, " \t", &save);
    char *a3 = strtok_r(NULL, " \t", &save);
    float v1, v2, v3;

    if (!strcmp(cmd, "KP") || !strcmp(cmd, "KI") || !strcmp(cmd, "KD"))
    {
        if (!BT_ParseFloat(a1, &v1))
        {
            Bluetooth_Print("ERR cu phap: KP <so>\r\n");
            return;
        }

        Balance_State_t s = Balance_GetState();
        float kp = s.angle_kp, ki = s.angle_ki, kd = s.angle_kd;
        if      (cmd[1] == 'P') kp = v1;
        else if (cmd[1] == 'I') ki = v1;
        else                    kd = v1;

        if (Balance_SetPID(BALANCE_LOOP_ANGLE, kp, ki, kd) == HAL_OK)
        {
            Bluetooth_Print("OK ");
            BT_PrintPid();
        }
        else
            Bluetooth_Printf("ERR he so phai trong 0..%d\r\n", (int)BALANCE_GAIN_MAX);
    }
    else if (!strcmp(cmd, "PID"))
    {
        if (!BT_ParseFloat(a1, &v1) || !BT_ParseFloat(a2, &v2) || !BT_ParseFloat(a3, &v3))
        {
            Bluetooth_Print("ERR cu phap: PID <kp> <ki> <kd>\r\n");
            return;
        }

        if (Balance_SetPID(BALANCE_LOOP_ANGLE, v1, v2, v3) == HAL_OK)
        {
            Bluetooth_Print("OK ");
            BT_PrintPid();
        }
        else
            Bluetooth_Printf("ERR he so phai trong 0..%d\r\n", (int)BALANCE_GAIN_MAX);
    }
    else if (!strcmp(cmd, "SPID") || !strcmp(cmd, "SKP") ||
             !strcmp(cmd, "SKI")  || !strcmp(cmd, "SKD"))
    {
        BT_HandleSpeedPid(cmd, a1, a2, a3);
    }
    else if (!strcmp(cmd, "DZ"))
    {
        if (!BT_ParseFloat(a1, &v1) || v1 < 0.0f || v1 > 65535.0f ||
            Motor_SetDeadzone((uint16_t)(v1 + 0.5f)) != HAL_OK)
        {
            Bluetooth_Printf("ERR DZ phai trong 0..%d\r\n", (int)MOTOR_DEADZONE_MAX);
            return;
        }
        Bluetooth_Printf("OK DZ=%u\r\n", (unsigned)Motor_GetDeadzone());
    }
    else if (!strcmp(cmd, "OFF"))
    {
        if (!BT_ParseFloat(a1, &v1) || MPU_SetAngleOffset(v1) != HAL_OK)
        {
            Bluetooth_Printf("ERR OFF phai trong +-%d do\r\n", (int)MPU_ANGLE_OFFSET_MAX_DEG);
            return;
        }
        Bluetooth_Printf("OK OFF=%s\r\n", Debug_Fmt(MPU_GetAngleOffset(), 2));
    }
    else if (!strcmp(cmd, "STOP"))
    {
        Balance_Stop();
        Bluetooth_Print("OK STOP: motor da tat\r\n");
    }
    else if (!strcmp(cmd, "START"))
    {
        if (Balance_Start() == HAL_OK)
            Bluetooth_Print("OK START: giu xe thang ~0.5s de chay\r\n");
        else
            Bluetooth_Print("ERR Balance chua khoi tao duoc\r\n");
    }
    else if (!strcmp(cmd, "GET") || !strcmp(cmd, "STATUS"))
    {
        BT_PrintStatus();
    }
    else if (!strcmp(cmd, "HELP") || !strcmp(cmd, "?"))
    {
        BT_PrintHelp();
    }
    else
    {
        Bluetooth_Print("ERR lenh la, go HELP\r\n");
    }
}

void Bluetooth_Process(void)
{
    while (rx_tail != rx_head)
    {
        uint8_t c = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1) % BLUETOOTH_RX_RING_SIZE);

        if (c == '\r' || c == '\n')
        {
            uint8_t have = (line_len > 0) || line_overflow;

            if (line_overflow)
            {
                Bluetooth_Print("ERR dong lenh qua dai\r\n");
            }
            else if (line_len > 0)
            {
                line[line_len] = '\0';
                BT_Execute(line);
            }

            line_len = 0;
            line_overflow = 0;

            if (have)
                return;         /* tối đa 1 lệnh mỗi lần gọi, trả CPU lại cho Balance_Update */
        }
        else if (!line_overflow)
        {
            if (line_len < (BLUETOOTH_LINE_MAX - 1))
                line[line_len++] = (char)c;
            else
                line_overflow = 1;
        }
    }
}
