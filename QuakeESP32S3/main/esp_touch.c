#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "esp_timer.h"
#include "quakedef.h"
#include "display.h"
#include "esp_board.h"
#include "esp_input.h"
#include "esp_touch.h"
#include "board_config.h"

extern void boardReturnToOs(void);

#define TOUCH_POLL_MS   10
#define TAP_MAX_MOVE    12
#define TAP_MAX_US      400000
#define SWIPE_STEP      24
#define HOLD_OS_US      1200000

typedef struct {
    int16_t x, w;
    uint8_t button;
} v6PadBtn_t;

static const v6PadBtn_t V6_BTNS[8] = {
    {   0, 36, GP_LEFT  }, // <
    {  36, 36, GP_UP    }, // ^
    {  72, 36, GP_RIGHT }, // >
    { 108, 36, GP_DOWN  }, // v
    { 144, 48, GP_RT    }, // FIRE / Select
    { 192, 44, GP_A     }, // JUMP / Enter
    { 236, 42, GP_X     }, // WPN / N
    { 278, 42, GP_START }, // ESC (tap=Menu, hold>=1.2s=Return to OS)
};

static portMUX_TYPE touchMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t touchButtons;
static float lookDX, lookDY;

static bool s_down = false;
static int16_t s_x0, s_y0, s_lastX, s_lastY;
static int64_t s_downUs;
static bool s_dragged;
static int8_t s_barBtn = -1;
static bool s_topOsCorner = false;

static int8_t hitBarBtn(int x, int y)
{
    if (y < 198) return -1;
    for (int i = 0; i < 8; i++) {
        if (x >= V6_BTNS[i].x && x < V6_BTNS[i].x + V6_BTNS[i].w) return (int8_t)i;
    }
    return -1;
}

static void tapKey(int key)
{
    inputPushKey(key, true);
    inputPushKey(key, false);
}

static void touchTask(void *arg)
{
    (void)arg;
    boardTouchPoint_t pts[BOARD_TOUCH_MAX_POINTS];
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(TOUCH_POLL_MS));
        int n = boardTouchRead(pts);
        if (n < 0) continue;

        if (n == 0) {
            if (s_down && s_barBtn < 0 && !s_topOsCorner) {
                bool tap = !s_dragged && (esp_timer_get_time() - s_downUs) < TAP_MAX_US;
                if (key_dest != key_game && tap) tapKey(K_ENTER);
            }
            s_down = false;
            s_barBtn = -1;
            s_topOsCorner = false;
            touchButtons = 0;
            continue;
        }

        int16_t x = pts[0].x, y = pts[0].y;
        int64_t nowUs = esp_timer_get_time();

        if (!s_down) {
            s_down = true;
            s_x0 = s_lastX = x;
            s_y0 = s_lastY = y;
            s_downUs = nowUs;
            s_dragged = false;
            s_barBtn = hitBarBtn(x, y);
            s_topOsCorner = (s_barBtn < 0 && x >= 278 && y <= 34);
            if (s_barBtn >= 0) {
                touchButtons = (1u << V6_BTNS[s_barBtn].button);
            } else if (s_topOsCorner) {
                touchButtons = (1u << GP_START);
            } else {
                touchButtons = 0;
            }
        } else {
            if (s_barBtn >= 0) {
                int8_t cur = hitBarBtn(x, y);
                touchButtons = (cur >= 0) ? (1u << V6_BTNS[cur].button) : 0;
                if (cur == 7 && s_barBtn == 7 && (nowUs - s_downUs) >= HOLD_OS_US) {
                    boardReturnToOs();
                }
            } else if (s_topOsCorner) {
                if (x >= 270 && y <= 44 && (nowUs - s_downUs) >= HOLD_OS_US) {
                    boardReturnToOs();
                }
            } else {
                if (abs(x - s_x0) > TAP_MAX_MOVE || abs(y - s_y0) > TAP_MAX_MOVE) s_dragged = true;
                if (key_dest == key_game) {
                    portENTER_CRITICAL(&touchMux);
                    lookDX += (float)(x - s_lastX);
                    lookDY += (float)(y - s_lastY);
                    portEXIT_CRITICAL(&touchMux);
                } else {
                    int dx = x - s_x0, dy = y - s_y0;
                    if (abs(dy) >= SWIPE_STEP && abs(dy) >= abs(dx)) {
                        tapKey(dy < 0 ? K_UPARROW : K_DOWNARROW);
                        s_x0 = x; s_y0 = y;
                    } else if (abs(dx) >= SWIPE_STEP) {
                        tapKey(dx < 0 ? K_LEFTARROW : K_RIGHTARROW);
                        s_x0 = x; s_y0 = y;
                    }
                }
            }
            s_lastX = x;
            s_lastY = y;
        }
    }
}

void touchInit(void)
{
#if TOUCH_CONTROLS_ENABLED
    if (boardHasTouch()) {
        xTaskCreatePinnedToCoreWithCaps(touchTask, "touch", 3072, NULL, 4, NULL, 0, MALLOC_CAP_SPIRAM);
    }
#endif
}

uint32_t touchGetButtons(void) { return touchButtons; }
void touchGetStick(float *x, float *y) { *x = 0; *y = 0; }
void touchTakeLook(float *dx, float *dy)
{
    portENTER_CRITICAL(&touchMux);
    *dx = lookDX; *dy = lookDY;
    lookDX = lookDY = 0;
    portEXIT_CRITICAL(&touchMux);
}
void touchHideOverlay(void) { }
bool touchOverlayVisible(void) { return false; }
void touchDrawOverlay(uint16_t *line, int y) { (void)line; (void)y; }