#include "align_log.h"
#if ALIGN_LOG_ENABLE
#include "data_align.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"

volatile uint32_t g_align_sent, g_align_dropped;

// One producer (IMU_Task), one consumer (UART8 TX complete).
// Worst case: N + 10 digits, IMU field, 6 motor fields, CRLF.
enum { SLOTS = 8, LINE_SIZE = 224 };
typedef struct {
    uint8_t data[LINE_SIZE];
    uint16_t size;
} Line;
static Line lines[SLOTS];
static volatile unsigned head, tail;

static uint8_t *Text(uint8_t *p, const char *s)
{
    while (*s) *p++ = (uint8_t)*s++;
    return p;
}

static uint8_t *Decimal(uint8_t *p, uint32_t value)
{
    uint8_t digits[10];
    unsigned n = 0;
    do {
        digits[n++] = '0' + value % 10U;
        value /= 10U;
    } while (value);
    while (n) *p++ = digits[--n];
    return p;
}

static void StartNext(void)
{
    while (tail != head) {
        Line *line = &lines[tail];
        if (HAL_UART_Transmit_IT(&huart8, line->data, line->size) == HAL_OK)
            return;
        ++g_align_dropped;
        tail = (tail + 1U) % SLOTS;
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != &huart8 || tail == head) return;
    ++g_align_sent;
    tail = (tail + 1U) % SLOTS;
    StartNext();
}

void AlignLog_Send(const ImuBlock *block, uint32_t number)
{
    static const char *const names[] = {" J1=", " J2=", " J3=", " J5=", " L=", " R="};
    const unsigned next = (head + 1U) % SLOTS;
    if (next == tail) {
        ++g_align_dropped;
        return;
    }
    Line *line = &lines[head];
    uint8_t *p = line->data;
    *p++ = 'N';
    p = Decimal(p, number);
    p = Text(p, " IMU=");
    p = Decimal(p, block->rx_us);
    p = Text(p, "/0");
    for (unsigned i = 0; i < IMU_MOTOR_COUNT; ++i) {
        const FeedbackStamp *m = &block->motors[i];
        p = Text(p, names[i]);
        uint32_t age;
        AlignState state = Align_Classify(block, i, &age);
        if (state == ALIGN_MISSING) {
            p = Text(p, "NA");
            continue;
        }
        p = Decimal(p, m->us);
        *p++ = '/';
        if (age == UINT32_MAX) {
            p = Text(p, "OLD");
            continue;
        }
        p = Decimal(p, age);
        if (state == ALIGN_HELD) *p++ = '!';
        if (state == ALIGN_EXPIRED) *p++ = 'X';
    }
    *p++ = '\r';
    *p++ = '\n';
    line->size = (uint16_t)(p - line->data);
    taskENTER_CRITICAL();
    int idle = head == tail;
    head = next;
    if (idle) StartNext();
    taskEXIT_CRITICAL();
}
#endif
