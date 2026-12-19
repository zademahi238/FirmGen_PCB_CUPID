#include "osal.h"

/* FreeRTOS binding for the osal/ contract. The ONLY file that may name an RTOS
   primitive on behalf of a portable layer.

   Keeping the DECISION out of here is the whole point: a blink belongs in modules/ as
   `blink_tick(&state, now_ms)` returning whether the output changed, with only the wait
   and the hardware write on this side of the seam. Put the loop's policy here and no
   host test can ever reach it. */

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

/* Round positive finite waits up to ticks. Use a wide intermediate so long waits
   cannot overflow into short ones. Reserve portMAX_DELAY for explicit forever waits.
   Actual wake-up time still depends on tick phase and scheduler latency. */
static TickType_t osal_finite_wait_ticks(uint32_t ms)
{
    const uint64_t ticks = ((uint64_t)ms * configTICK_RATE_HZ + 999U) / 1000U;
    return ticks >= (uint64_t)portMAX_DELAY ? portMAX_DELAY - 1U : (TickType_t)ticks;
}

void osal_delay_ms(uint32_t ms)
{
    vTaskDelay(osal_finite_wait_ticks(ms));
}

uint32_t osal_uptime_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

osal_task_t osal_task_create(osal_task_fn_t fn,
                             const char *name,
                             size_t stack_bytes,
                             void *arg,
                             uint8_t priority)
{
    TaskHandle_t handle = NULL;
    /* ESP-IDF's xTaskCreate takes BYTES (see its task.h), unlike vanilla FreeRTOS.
       This binding is emitted only for ESP32. Do not divide by sizeof(StackType_t). */
    if (xTaskCreate(fn, name, (uint32_t)stack_bytes, arg, (UBaseType_t)priority, &handle) != pdPASS) {
        return NULL;
    }
    return (osal_task_t)handle;
}

osal_mutex_t osal_mutex_create(void)
{
    return (osal_mutex_t)xSemaphoreCreateMutex();
}

bool osal_mutex_lock(osal_mutex_t mutex, uint32_t timeout_ms)
{
    if (mutex == NULL) {
        return false;
    }
    const TickType_t wait =
        (timeout_ms == UINT32_MAX) ? portMAX_DELAY : osal_finite_wait_ticks(timeout_ms);
    return xSemaphoreTake((SemaphoreHandle_t)mutex, wait) == pdTRUE;
}

void osal_mutex_unlock(osal_mutex_t mutex)
{
    if (mutex != NULL) {
        (void)xSemaphoreGive((SemaphoreHandle_t)mutex);
    }
}
