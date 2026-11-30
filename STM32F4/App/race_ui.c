#include "race_ui.h"
#include "race_config.h"
#include "bsp_oled.h"
#include "vision.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

static uint32_t s_screen_time;
static uint32_t s_page_time;
static uint8_t s_page;

static void text_line(uint8_t row, const char *text)
{
    uint8_t column = 0U;
    while (*text && column < 21U) {
        OLED_ShowChar((uint8_t)(column * 6U), row, (uint8_t)*text++, 12U, 1U);
        column++;
    }
}

void RaceInput_Init(RaceInput *input, uint32_t now)
{
    uint8_t pressed;
    if (input == 0) return;
    pressed = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0) == GPIO_PIN_RESET;
    input->raw = pressed;
    input->stable = pressed;
    input->armed = 0U;
    input->start_on_release = 0U;
    input->changed_ms = now;
    input->pressed_ms = now;
}

uint8_t RaceInput_Poll(RaceInput *input, uint32_t now,
                       uint8_t race_running, uint8_t can_start)
{
    uint8_t event = 0U;
    uint8_t pressed;

    if (input == 0) return 0U;
    if (!can_start || race_running) input->start_on_release = 0U;
    pressed = HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_0) == GPIO_PIN_RESET;
    if (pressed != input->raw) {
        input->raw = pressed;
        input->changed_ms = now;
        if (pressed && !input->stable) {
            input->pressed_ms = now;
            input->start_on_release = input->armed && can_start && !race_running;
        }
    }
    if ((uint32_t)(now - input->changed_ms) < RACE_KEY_DEBOUNCE_MS) return 0U;
    if (!input->armed) {
        input->stable = pressed;
        if (!pressed) input->armed = 1U;
        input->start_on_release = 0U;
        return 0U;
    }
    if (pressed == input->stable) return 0U;
    input->stable = pressed;
    if (pressed) return RACE_INPUT_PRESS;
    if (input->start_on_release && can_start && !race_running) {
        event = (uint32_t)(input->changed_ms - input->pressed_ms) >= RACE_KEY_LONG_MS ?
                RACE_INPUT_LONG_RELEASE : RACE_INPUT_SHORT_RELEASE;
    }
    input->start_on_release = 0U;
    return event;
}

void RaceUi_Init(void)
{
    s_screen_time = 0U;
    s_page_time = 0U;
    s_page = 0U;
}

void RaceUi_Poll(const RaceFsm *race, uint32_t now, uint8_t warmed_up)
{
    static const char *const states[] = {
        "READY", "RUNNING", "FINISHED", "FAULT", "STOPPED", "TASK"
    };
    static const char *const actions[] = {"MOVE", "TURN", "SETTLE", "SCAN"};
    char line[32];
    uint8_t column;

    if (race == 0) return;
    if (s_page == 0U && (uint32_t)(now - s_screen_time) >= 200U) {
        s_screen_time = now;
        memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
        (void)snprintf(line, sizeof(line), "RACE Z%u %s", race->zone,
                       states[race->state]);
        text_line(0U, line);
        if (race->state == RACE_READY) {
#if (RACE_PICK_DIRECT_KEY_TEST != 0U)
            text_line(12U, "SHORT:PICK TEST");
            text_line(24U, "BENCH MODE");
            (void)warmed_up;
#else
            text_line(12U, warmed_up ? "SHORT:ZONE 1" : "IMU WARMUP: KEEP STILL");
            text_line(24U, RACE_MISSION_CALIBRATED ? "LONG:ZONE 2" : "CALIBRATION REQUIRED");
#endif
        } else if (race->state == RACE_RUNNING) {
            (void)snprintf(line, sizeof(line), "%u/%u %s",
                           race->action_index + 1U, race->action_count,
                           actions[race->actions[race->action_index].kind]);
            text_line(12U, line);
            text_line(24U, "PRESS:STOP");
        } else if (race->state == RACE_TASK) {
            text_line(12U, "VISION / ARM");
            text_line(24U, "PRESS:STOP");
        } else if (race->state == RACE_DONE) {
            text_line(12U, race->field_mode ? "PARKED" : "MATERIAL READY");
        } else {
            (void)snprintf(line, sizeof(line), "ERROR:%u RESET TO ARM",
                           (unsigned)race->error);
            text_line(12U, line);
        }
        text_line(36U, race->task_code);
        if (race->qr_valid) {
            (void)snprintf(line,sizeof(line),"PICK:%u PUT:%u",race->picks,race->places);
            text_line(48U,line);
        } else text_line(48U, RaceVision_Healthy() ? "USART3:RX READY" : "USART3:FAULT");
    }
    if ((uint32_t)(now - s_page_time) < 2U) return;
    s_page_time = now;
    OLED_WR_Byte((uint8_t)(0xb0U + s_page), OLED_CMD);
    OLED_WR_Byte(0x00U, OLED_CMD);
    OLED_WR_Byte(0x10U, OLED_CMD);
    for (column = 0U; column < 128U; column++) {
        OLED_WR_Byte(OLED_GRAM[column][s_page], OLED_DATA);
    }
    s_page = (uint8_t)((s_page + 1U) & 7U);
}
