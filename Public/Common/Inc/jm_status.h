#ifndef JM_STATUS_H
#define JM_STATUS_H

/* 仅定义接口契约。公共接口不得暴露 HAL 或 RTOS 类型。 */
typedef enum {
    JM_OK = 0,
    JM_BUSY,
    JM_EMPTY,
    JM_INVALID_ARGUMENT,
    JM_UNSUPPORTED,
    JM_TIMEOUT,
    JM_NOT_READY,
    JM_IO_ERROR,
    JM_STALE,
    JM_FAULT,
    JM_DEADLINE_MISSED,
    JM_QUEUE_FULL
} jm_status_t;

#endif
