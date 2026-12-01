#include <furi.h>
#include <furi_hal.h>
#include <furi_hal_i2c.h>
#include <gui/gui.h>
#include <input/input.h>
#include <stdio.h>
#include <math.h>

// BNO055 I2C 7-bit address (0x29 when ADD is floating/high; shift << 1 for Flipper HAL)
#define BNO055_ADDR         (0x29 << 1)
#define BNO055_I2C_TIMEOUT  50

// BNO055 Registers
#define REG_CHIP_ID         0x00
#define REG_PAGE_ID         0x07
#define REG_EULER_H_LSB     0x1A
#define REG_CALIB_STAT      0x35
#define REG_OPR_MODE        0x3D

#define EXPECTED_CHIP_ID    0xA0
#define MODE_CONFIG         0x00
#define MODE_NDOF           0x0C

typedef struct {
    bool connected;
    float heading;
    float pitch;
    float roll;
    float pitch_offset;
    float roll_offset;
    uint8_t calib_stat;
    FuriMutex* mutex;
} Bno055State;

static bool bno055_write_reg(uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    furi_hal_i2c_acquire(&furi_hal_i2c_handle_external);
    bool ok = furi_hal_i2c_tx(
        &furi_hal_i2c_handle_external, BNO055_ADDR, buf, sizeof(buf), BNO055_I2C_TIMEOUT);
    furi_hal_i2c_release(&furi_hal_i2c_handle_external);
    return ok;
}

static bool bno055_read_regs(uint8_t start_reg, uint8_t* data, size_t len) {
    furi_hal_i2c_acquire(&furi_hal_i2c_handle_external);
    bool ok = furi_hal_i2c_trx(
        &furi_hal_i2c_handle_external,
        BNO055_ADDR,
        &start_reg,
        1,
        data,
        len,
        BNO055_I2C_TIMEOUT);
    furi_hal_i2c_release(&furi_hal_i2c_handle_external);
    return ok;
}

static bool bno055_init(void) {
    uint8_t chip_id = 0;
    if(!bno055_read_regs(REG_CHIP_ID, &chip_id, 1) || chip_id != EXPECTED_CHIP_ID) {
        return false;
    }

    // Select Page 0, enter CONFIG mode, then switch to NDOF (9-axis sensor fusion)
    if(!bno055_write_reg(REG_PAGE_ID, 0x00)) return false;
    if(!bno055_write_reg(REG_OPR_MODE, MODE_CONFIG)) return false;
    furi_delay_ms(25);
    if(!bno055_write_reg(REG_OPR_MODE, MODE_NDOF)) return false;
    furi_delay_ms(20);

    return true;
}

static void render_callback(Canvas* canvas, void* ctx) {
    Bno055State* state = ctx;
    furi_mutex_acquire(state->mutex, FuriWaitForever);

    canvas_clear(canvas);

    // Header Bar
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 11, "BNO055 Live Telemetry");
    canvas_draw_line(canvas, 0, 14, 127, 14);

    if(!state->connected) {
        canvas_set_font(canvas, FontSecondary);
        canvas_draw_str(canvas, 2, 28, "Sensor not found at 0x29!");
        canvas_draw_str(canvas, 2, 40, "Check C0(SCL) C1(SDA) 3V3");
        canvas_draw_str(canvas, 2, 52, "Press OK to retry...");
    } else {
        char line[36];
        canvas_set_font(canvas, FontPrimary);

        // Readout 1: Heading (0 - 360 deg)
        snprintf(line, sizeof(line), "HDG:  %5.1f deg", (double)state->heading);
        canvas_draw_str(canvas, 4, 27, line);

        // Readout 2: Pitch (Zero-calibrated)
        float cal_pitch = state->pitch - state->pitch_offset;
        snprintf(line, sizeof(line), "PCH: %+6.1f deg", (double)cal_pitch);
        canvas_draw_str(canvas, 4, 40, line);

        // Readout 3: Roll (Zero-calibrated)
        float cal_roll = state->roll - state->roll_offset;
        snprintf(line, sizeof(line), "RLL: %+6.1f deg", (double)cal_roll);
        canvas_draw_str(canvas, 4, 53, line);

        // Footer: Calibration status & controls
        canvas_set_font(canvas, FontSecondary);
        uint8_t sys = (state->calib_stat >> 6) & 0x03;
        uint8_t gyr = (state->calib_stat >> 4) & 0x03;
        uint8_t acc = (state->calib_stat >> 2) & 0x03;
        uint8_t mag = state->calib_stat & 0x03;
        snprintf(
            line,
            sizeof(line),
            "Cal S%u G%u A%u M%u | [OK] Zero",
            sys,
            gyr,
            acc,
            mag);
        canvas_draw_str(canvas, 2, 63, line);
    }

    furi_mutex_release(state->mutex);
}

static void input_callback(InputEvent* input_event, void* ctx) {
    FuriMessageQueue* event_queue = ctx;
    furi_message_queue_put(event_queue, input_event, FuriWaitForever);
}

int32_t bno055_monitor_app(void* p) {
    UNUSED(p);

    FuriMessageQueue* event_queue = furi_message_queue_alloc(8, sizeof(InputEvent));
    Bno055State* state = malloc(sizeof(Bno055State));
    state->connected = false;
    state->heading = 0.0f;
    state->pitch = 0.0f;
    state->roll = 0.0f;
    state->pitch_offset = 0.0f;
    state->roll_offset = 0.0f;
    state->calib_stat = 0;
    state->mutex = furi_mutex_alloc(FuriMutexTypeNormal);

    ViewPort* view_port = view_port_alloc();
    view_port_draw_callback_set(view_port, render_callback, state);
    view_port_input_callback_set(view_port, input_callback, event_queue);

    Gui* gui = furi_record_open(RECORD_GUI);
    gui_add_view_port(gui, view_port, GuiLayerFullscreen);

    // Initialize BNO055
    bool init_ok = bno055_init();
    furi_mutex_acquire(state->mutex, FuriWaitForever);
    state->connected = init_ok;
    furi_mutex_release(state->mutex);

    InputEvent event;
    bool running = true;

    while(running) {
        // Poll input with a 65ms timeout (~15 Hz refresh rate)
        if(furi_message_queue_get(event_queue, &event, 65) == FuriStatusOk) {
            if(event.type == InputTypeShort) {
                if(event.key == InputKeyBack) {
                    running = false;
                } else if(event.key == InputKeyOk) {
                    furi_mutex_acquire(state->mutex, FuriWaitForever);
                    if(!state->connected) {
                        state->connected = bno055_init();
                    } else {
                        // Zero-calibrate Pitch & Roll
                        state->pitch_offset = state->pitch;
                        state->roll_offset = state->roll;
                    }
                    furi_mutex_release(state->mutex);
                }
            }
        }

        // Read live Euler angles + Calibration Status
        uint8_t raw[6] = {0};
        uint8_t cal = 0;
        bool read_ok = bno055_read_regs(REG_EULER_H_LSB, raw, 6);
        if(read_ok) {
            bno055_read_regs(REG_CALIB_STAT, &cal, 1);
            int16_t raw_h = (int16_t)((raw[1] << 8) | raw[0]);
            int16_t raw_r = (int16_t)((raw[3] << 8) | raw[2]);
            int16_t raw_p = (int16_t)((raw[5] << 8) | raw[4]);

            furi_mutex_acquire(state->mutex, FuriWaitForever);
            state->connected = true;
            state->heading = (float)raw_h / 16.0f;
            state->roll = (float)raw_r / 16.0f;
            state->pitch = (float)raw_p / 16.0f;
            state->calib_stat = cal;
            furi_mutex_release(state->mutex);
        } else {
            furi_mutex_acquire(state->mutex, FuriWaitForever);
            state->connected = false;
            furi_mutex_release(state->mutex);
        }

        view_port_update(view_port);
    }

    // Cleanup
    gui_remove_view_port(gui, view_port);
    view_port_free(view_port);
    furi_record_close(RECORD_GUI);
    furi_message_queue_free(event_queue);
    furi_mutex_free(state->mutex);
    free(state);

    return 0;
}
