#ifndef BLUETOOTH_H
#define BLUETOOTH_H

#include "main.h"

/* ================================================================== */
/*  CẤU HÌNH HC-05 - chỉ sửa trong khối này                            */
/* ================================================================== */

/* USART1: PA9 = TX, PA10 = RX, 9600 bps 8N1, NVIC USART1_IRQn phải BẬT */
extern UART_HandleTypeDef huart1;
#define BLUETOOTH_UART_HANDLE   (&huart1)

#define BLUETOOTH_RX_RING_SIZE  128     /* ISR đẩy byte vào, Process lấy ra */
#define BLUETOOTH_TX_RING_SIZE  768     /* hàng đợi gửi (gửi bằng ngắt, KHÔNG chặn) */
#define BLUETOOTH_LINE_MAX      48      /* độ dài tối đa 1 dòng lệnh */
#define BLUETOOTH_REPLY_MAX     160     /* độ dài tối đa 1 lần Bluetooth_Printf */

/* ------------------------------------------------------------------ */
/*  GIAO THỨC (ASCII, kết thúc bằng '\n' hoặc '\r\n', không phân biệt hoa/thường)
 *
 *   KP <số> | KI <số> | KD <số>   chỉnh từng hệ số vòng góc
 *   PID <kp> <ki> <kd>            chỉnh cả 3 hệ số vòng góc
 *   DZ <số nguyên>                vùng chết motor [0 .. MOTOR_DEADZONE_MAX]
 *   OFF <độ>                      góc bù cân bằng (độ lệch cơ khí)
 *   START                         cho phép chạy (xe phải được giữ thẳng ~0.5 s)
 *   STOP                          DỪNG KHẨN CẤP: tắt motor ngay
 *   GET | STATUS                  in toàn bộ thông số hiện tại
 *   HELP                          in danh sách lệnh
 *   Có thể viết "KP=150" thay cho "KP 150".
 * ------------------------------------------------------------------ */

HAL_StatusTypeDef Bluetooth_Init(void);

/* Gọi từ HAL_UART_RxCpltCallback / HAL_UART_TxCpltCallback / HAL_UART_ErrorCallback */
void Bluetooth_RxCallback(UART_HandleTypeDef *huart);
void Bluetooth_TxCallback(UART_HandleTypeDef *huart);
void Bluetooth_ErrorCallback(UART_HandleTypeDef *huart);

/* Gọi liên tục trong while(1): ghép dòng + thực thi tối đa 1 lệnh mỗi lần gọi */
void Bluetooth_Process(void);

/* Gửi không chặn (đẩy vào hàng đợi TX). Hàng đợi đầy thì bỏ gói, không bao giờ block. */
void Bluetooth_Print(const char *str);
void Bluetooth_Printf(const char *format, ...) __attribute__((format(printf, 1, 2)));

#endif
