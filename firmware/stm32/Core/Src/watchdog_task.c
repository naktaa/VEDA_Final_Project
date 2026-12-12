#include "app.h"
#include "cmsis_os2.h"
#include "iwdg.h"

/*
 * 통신·모터 태스크의 생존 카운터가 지난 확인 뒤 둘 다 늘었을 때만 IWDG를 갱신한다.
 * 감시 태스크 자신이 멈춰도 갱신이 끊기므로 세 태스크 중 하나라도 멈추면 약 250ms 뒤 리셋된다.
 */
void watchdog_task(void* arg) {
    uint32_t next_wake = osKernelGetTickCount();
    uint32_t last_link = g_link_alive;
    uint32_t last_motor = g_motor_alive;

    (void)arg;
    for (;;) {
        uint32_t link;
        uint32_t motor;

        next_wake += WATCHDOG_PERIOD_MS;
        /* 목표 시각이 이미 지났으면 대기 없이 돌아온다. 지금부터 다시 센다. */
        if (osDelayUntil(next_wake) != osOK) {
            next_wake = osKernelGetTickCount();
        }
        link = g_link_alive;
        motor = g_motor_alive;

        if (link != last_link && motor != last_motor) {
            HAL_IWDG_Refresh(&hiwdg);
        }
        last_link = link;
        last_motor = motor;
    }
}
