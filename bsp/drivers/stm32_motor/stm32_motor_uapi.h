/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef STM32_MOTOR_UAPI_H
#define STM32_MOTOR_UAPI_H

/*
 * /dev/stm32_motor 사용자 공간 인터페이스. 커널 모듈·tank·devcheck가 같이 쓴다.
 * 한 번에 한 프로세스만 열 수 있다(두 번째 open은 -EBUSY).
 * 닫히면(프로세스 종료 포함) 드라이버가 즉시 STOP을 보낸다.
 */

#include <linux/types.h>

#define STM32_MOTOR_DEVICE "/dev/stm32_motor"

/*
 * write: 정확히 sizeof(struct stm32_motor_cmd) = 4바이트가 아니면 -EINVAL.
 * 값은 −255~255로 잘린다. open 뒤 첫 write 전에는 STOP을 보낸다.
 * write가 있던 뒤 200ms 넘게 끊기면 STOP을 보내고 ready_lost를 세운다(Pi 명령 끊김).
 */
struct stm32_motor_cmd {
	__s16 left;
	__s16 right;
};

/*
 * read: 막지 않고 현재 상태를 돌려준다. count < sizeof(struct stm32_motor_state)면 -EINVAL.
 * ready_lost는 STM32 READY 상실 또는 Pi 명령 끊김(열려 있고 write가 있던 명령이 200ms 넘게 없음) 사건이다. open이 지운다.
 * ready_lost가 1이면 이 read가 그 표시를 지우고, 드라이버가 보관한 명령도 0으로 만든다.
 * 표시가 남아 있는 동안 드라이버는 STOP만 보내므로, 사용자 공간은 이를 본 뒤 자기 명령도 0으로 바꾼다.
 * 8바이트이고 __u8 4개 뒤에 __s16이 2바이트 경계에 오므로 암묵 패딩이 없다(양쪽에서 크기를 static_assert로 확인).
 */
struct stm32_motor_state {
	__u8 flags;      /* 마지막 STATUS flags (firmware/protocol/motor_proto.h MP_STATUS_*) */
	__u8 rx_errors;  /* STM32 수신 오류 누적 */
	__u8 ready;      /* READY 플래그가 있는 STATUS를 500ms 안에 받았으면 1 */
	__u8 ready_lost; /* 지난 read 이후 STM32 READY 상실 또는 Pi 명령 끊김이 있었으면 1 */
	__s16 left;      /* STM32가 적용 중인 값 */
	__s16 right;
};

#endif
