#include <furi.h>
#include <furi_hal.h>
#include <furi_hal_i2c.h>
#include <gui/gui.h>
#include <input/input.h>
#include <stdio.h>
#include <math.h>

#define BNO055_ADDR         (0x29 << 1)
#define BNO055_I2C_TIMEOUT  50

// BNO055 Registers (Page 0)
#define REG_CHIP_ID         0x00
#define REG_PAGE_ID         0x07
#define REG_ACCEL_DATA_X    0x08  // Raw Accel (includes gravity): 1 m/s^2 = 100 LSB
#define REG_GYRO_DATA_X     0x14  // Gyro Rate: 1 deg/s = 16 LSB
#define REG_EULER_H_LSB     0x1A  // Fused Euler (H, R, P): 1 deg = 16 LSB
#define REG_LIA_DATA_X      0x28  // Linear Accel (gravity omitted): 1 m/s^2 = 100 LSB
#define REG_CALIB_STAT      0x35
#define REG_OPR_MODE        0x3D

#define EXPECTED_CHIP_ID    0xA0
#define MODE_CONFIG         0x00
#define MODE_NDOF           0x0C

#define DEG_TO_RAD          0.0174532925f
#define GRAVITY_MS2         9.80665f

typedef enum {
    ScreenAccel = 0,
    ScreenGyro = 1,
    ScreenCompass3D = 2,
    ScreenCount = 3
} ActiveScreen;

typedef struct {
    bool connected;
    ActiveScreen screen;
    bool omit_gravity;

    // Accel (in m/s^2)
    float ax, ay, az;

    // Gyro rate (in deg/s)
    float gx, gy, gz;

    // Euler attitude (in deg)
    float heading, roll, pitch;
    float pitch_offset, roll_offset;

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
    if(!bno055_write_reg(REG_PAGE_ID, 0x00)) return false;
    if(!bno055_write_reg(REG_OPR_MODE, MODE_CONFIG)) return false;
    furi_delay_ms(25);
    if(!bno055_write_reg(REG_OPR_MODE, MODE_NDOF)) return false;
    furi_delay_ms(20);
    return true;
}

static void draw_arrow(Canvas* canvas, int x0, int y0, int x1, int y1) {
    canvas_draw_line(canvas, x0, y0, x1, y1);
    float dx = (float)(x1 - x0);
    float dy = (float)(y1 - y0);
    float len = sqrtf(dx * dx + dy * dy);
    if(len < 4.0f) return;

    float ux = dx / len;
    float uy = dy / len;
    // Arrowhead wings
    int wx1 = (int)(x1 - ux * 5.0f - uy * 3.0f);
    int wy1 = (int)(y1 - uy * 5.0f + ux * 3.0f);
    int wx2 = (int)(x1 - ux * 5.0f + uy * 3.0f);
    int wy2 = (int)(y1 - uy * 5.0f - ux * 3.0f);

    canvas_draw_line(canvas, x1, y1, wx1, wy1);
    canvas_draw_line(canvas, x1, y1, wx2, wy2);
}

// Screen 1: Accelerometer Arrow + Gravity Toggle
static void draw_screen_accel(Canvas* canvas, Bno055State* s) {
    char buf[32];

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 10, s->omit_gravity ? "1/3 ACCEL (NO GRAV)" : "1/3 ACCEL (+GRAV)");
    canvas_draw_line(canvas, 0, 12, 127, 12);

    // Left radar circle showing X/Y acceleration vector arrow
    const int cx = 30;
    const int cy = 37;
    const int radius = 20;
    canvas_draw_circle(canvas, cx, cy, radius);
    canvas_draw_dot(canvas, cx, cy);

    // Scale: 1g (9.81 m/s^2) reaches the outer ring
    float norm_x = s->ax / GRAVITY_MS2;
    float norm_y = s->ay / GRAVITY_MS2;
    float mag_xy = sqrtf(norm_x * norm_x + norm_y * norm_y);
    if(mag_xy > 1.0f) {
        norm_x /= mag_xy;
        norm_y /= mag_xy;
    }

    int tip_x = cx + (int)(norm_x * (float)(radius - 2));
    int tip_y = cy - (int)(norm_y * (float)(radius - 2));
    draw_arrow(canvas, cx, cy, tip_x, tip_y);

    // Right numeric readouts (in G)
    canvas_set_font(canvas, FontSecondary);
    float gx = s->ax / GRAVITY_MS2;
    float gy = s->ay / GRAVITY_MS2;
    float gz = s->az / GRAVITY_MS2;
    float gtot = sqrtf(gx * gx + gy * gy + gz * gz);

    snprintf(buf, sizeof(buf), "X: %+5.2fg", (double)gx);
    canvas_draw_str(canvas, 58, 23, buf);
    snprintf(buf, sizeof(buf), "Y: %+5.2fg", (double)gy);
    canvas_draw_str(canvas, 58, 33, buf);
    snprintf(buf, sizeof(buf), "Z: %+5.2fg", (double)gz);
    canvas_draw_str(canvas, 58, 43, buf);
    snprintf(buf, sizeof(buf), "TOT: %4.2fg", (double)gtot);
    canvas_draw_str(canvas, 58, 53, buf);

    canvas_draw_str(canvas, 2, 63, "[OK] Grav Toggle  [< >] View");
}

// Screen 2: Gyro Attitude & Angular Rate of Change
static void draw_screen_gyro(Canvas* canvas, Bno055State* s) {
    char buf[36];
    float pitch = s->pitch - s->pitch_offset;
    float roll = s->roll - s->roll_offset;

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 10, "2/3 GYRO & ATTITUDE");
    canvas_draw_line(canvas, 0, 12, 127, 12);

    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str(canvas, 2, 22, "ATTITUDE (deg):");
    snprintf(buf, sizeof(buf), "Pitch:%+5.1f  Roll:%+5.1f", (double)pitch, (double)roll);
    canvas_draw_str(canvas, 2, 32, buf);

    canvas_draw_line(canvas, 0, 35, 127, 35);
    canvas_draw_str(canvas, 2, 44, "RATE OF CHANGE (deg/s):");
    snprintf(
        buf,
        sizeof(buf),
        "X:%+4.0f Y:%+4.0f Z:%+4.0f",
        (double)s->gx,
        (double)s->gy,
        (double)s->gz);
    canvas_draw_str(canvas, 2, 54, buf);

    canvas_draw_str(canvas, 2, 63, "[OK] Zero Att.   [< >] View");
}

// Project a 3D point on the compass disc onto the 2D Flipper screen
static void project_3d_compass(
    float local_x,
    float local_y,
    float yaw_rad,
    float pitch_rad,
    float roll_rad,
    int cx,
    int cy,
    int* out_x,
    int* out_y) {
    // 1. Rotate around Z by -heading so North points to magnetic north
    float x1 = local_x * cosf(-yaw_rad) - local_y * sinf(-yaw_rad);
    float y1 = local_x * sinf(-yaw_rad) + local_y * cosf(-yaw_rad);
    float z1 = 0.0f;

    // 2. Tilt by Roll (around Y axis)
    float x2 = x1 * cosf(roll_rad) + z1 * sinf(roll_rad);
    float y2 = y1;
    float z2 = -x1 * sinf(roll_rad) + z1 * cosf(roll_rad);

    // 3. Tilt by Pitch + base camera viewing tilt (35 deg) so the 3D disc has depth
    float view_pitch = pitch_rad + (35.0f * DEG_TO_RAD);
    float x3 = x2;
    float y3 = y2 * cosf(view_pitch) - z2 * sinf(view_pitch);

    *out_x = cx + (int)x3;
    *out_y = cy - (int)y3;
}

static const char* heading_to_cardinal(float h) {
    if(h >= 337.5f || h < 22.5f) return "N";
    if(h < 67.5f) return "NE";
    if(h < 112.5f) return "E";
    if(h < 157.5f) return "SE";
    if(h < 202.5f) return "S";
    if(h < 247.5f) return "SW";
    if(h < 292.5f) return "W";
    return "NW";
}

// Screen 3: 3D Tilt-Compensated Compass
static void draw_screen_compass_3d(Canvas* canvas, Bno055State* s) {
    char buf[32];

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 10, "3/3 3D COMPASS");
    canvas_draw_line(canvas, 0, 12, 127, 12);

    const int cx = 36;
    const int cy = 37;
    const float r = 24.0f;

    // Clamp visual tilt so disc stays readable
    float pitch_c = s->pitch - s->pitch_offset;
    float roll_c = s->roll - s->roll_offset;
    if(pitch_c > 45.0f) pitch_c = 45.0f;
    if(pitch_c < -45.0f) pitch_c = -45.0f;
    if(roll_c > 45.0f) roll_c = 45.0f;
    if(roll_c < -45.0f) roll_c = -45.0f;

    float yaw_rad = s->heading * DEG_TO_RAD;
    float pitch_rad = pitch_c * DEG_TO_RAD;
    float roll_rad = roll_c * DEG_TO_RAD;

    // Draw 3D projected outer compass ring (24 segments)
    int prev_x = 0, prev_y = 0;
    for(int i = 0; i <= 24; i++) {
        float ang = (float)i * (2.0f * (float)M_PI / 24.0f);
        int px, py;
        project_3d_compass(
            sinf(ang) * r, cosf(ang) * r, yaw_rad, pitch_rad, roll_rad, cx, cy, &px, &py);
        if(i > 0) {
            canvas_draw_line(canvas, prev_x, prev_y, px, py);
        }
        prev_x = px;
        prev_y = py;
    }

    // Project North (0, +r), South (0, -r), East (+r, 0), West (-r, 0)
    int nx, ny, sx, sy, ex, ey, wx, wy;
    project_3d_compass(0.0f, r - 2.0f, yaw_rad, pitch_rad, roll_rad, cx, cy, &nx, &ny);
    project_3d_compass(0.0f, -(r - 3.0f), yaw_rad, pitch_rad, roll_rad, cx, cy, &sx, &sy);
    project_3d_compass(r - 3.0f, 0.0f, yaw_rad, pitch_rad, roll_rad, cx, cy, &ex, &ey);
    project_3d_compass(-(r - 3.0f), 0.0f, yaw_rad, pitch_rad, roll_rad, cx, cy, &wx, &wy);

    // Draw E-W crossline and bold North arrow
    canvas_draw_line(canvas, wx, wy, ex, ey);
    canvas_draw_line(canvas, sx, sy, nx, ny);
    draw_arrow(canvas, cx, cy, nx, ny);
    canvas_draw_disc(canvas, nx, ny, 2); // Solid dot marks North tip in 3D

    // Right side Heading & Calibration info
    canvas_set_font(canvas, FontPrimary);
    snprintf(buf, sizeof(buf), "%03.0f deg", (double)s->heading);
    canvas_draw_str(canvas, 72, 28, buf);
    canvas_draw_str(canvas, 72, 41, heading_to_cardinal(s->heading));

    canvas_set_font(canvas, FontSecondary);
    uint8_t mag_cal = s->calib_stat & 0x03;
    snprintf(buf, sizeof(buf), "MagCal: %u/3", mag_cal);
    canvas_draw_str(canvas, 72, 52, buf);

    canvas_draw_str(canvas, 2, 63, "[OK] Zero Tilt   [< >] View");
}

static void render_callback(Canvas* canvas, void* ctx) {
    Bno055State* state = ctx;
    furi_mutex_acquire(state->mutex, FuriWaitForever);
    canvas_clear(canvas);

    if(!state->connected) {
        canvas_set_font(canvas, FontPrimary);
        canvas_draw_str(canvas, 2, 12, "BNO055 Disconnected");
        canvas_set_font(canvas, FontSecondary);
        canvas_draw_str(canvas, 2, 28, "Check 0x29: C0=SCL C1=SDA");
        canvas_draw_str(canvas, 2, 42, "Press OK to reconnect");
    } else {
        switch(state->screen) {
        case ScreenAccel:
            draw_screen_accel(canvas, state);
            break;
        case ScreenGyro:
            draw_screen_gyro(canvas, state);
            break;
        case ScreenCompass3D:
            draw_screen_compass_3d(canvas, state);
            break;
        default:
            break;
        }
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
    memset(state, 0, sizeof(Bno055State));
    state->screen = ScreenAccel;
    state->omit_gravity = true;
    state->mutex = furi_mutex_alloc(FuriMutexTypeNormal);

    ViewPort* view_port = view_port_alloc();
    view_port_draw_callback_set(view_port, render_callback, state);
    view_port_input_callback_set(view_port, input_callback, event_queue);

    Gui* gui = furi_record_open(RECORD_GUI);
    gui_add_view_port(gui, view_port, GuiLayerFullscreen);

    bool init_ok = bno055_init();
    furi_mutex_acquire(state->mutex, FuriWaitForever);
    state->connected = init_ok;
    furi_mutex_release(state->mutex);

    InputEvent event;
    bool running = true;

    while(running) {
        // ~20 Hz refresh rate (50ms timeout)
        if(furi_message_queue_get(event_queue, &event, 50) == FuriStatusOk) {
            if(event.type == InputTypeShort) {
                furi_mutex_acquire(state->mutex, FuriWaitForever);
                if(event.key == InputKeyBack) {
                    running = false;
                } else if(event.key == InputKeyRight) {
                    state->screen = (state->screen + 1) % ScreenCount;
                } else if(event.key == InputKeyLeft) {
                    state->screen = (state->screen + ScreenCount - 1) % ScreenCount;
                } else if(event.key == InputKeyOk) {
                    if(!state->connected) {
                        state->connected = bno055_init();
                    } else if(state->screen == ScreenAccel) {
                        state->omit_gravity = !state->omit_gravity;
                    } else {
                        state->pitch_offset = state->pitch;
                        state->roll_offset = state->roll;
                    }
                }
                furi_mutex_release(state->mutex);
            }
        }

        // Poll active sensor registers
        uint8_t accel_raw[6] = {0};
        uint8_t gyro_raw[6] = {0};
        uint8_t euler_raw[6] = {0};
        uint8_t cal = 0;

        bool omit_g = false;
        furi_mutex_acquire(state->mutex, FuriWaitForever);
        omit_g = state->omit_gravity;
        furi_mutex_release(state->mutex);

        uint8_t accel_reg = omit_g ? REG_LIA_DATA_X : REG_ACCEL_DATA_X;
        bool ok_a = bno055_read_regs(accel_reg, accel_raw, 6);
        bool ok_g = bno055_read_regs(REG_GYRO_DATA_X, gyro_raw, 6);
        bool ok_e = bno055_read_regs(REG_EULER_H_LSB, euler_raw, 6);

        if(ok_a && ok_g && ok_e) {
            bno055_read_regs(REG_CALIB_STAT, &cal, 1);

            int16_t raw_ax = (int16_t)((accel_raw[1] << 8) | accel_raw[0]);
            int16_t raw_ay = (int16_t)((accel_raw[3] << 8) | accel_raw[2]);
            int16_t raw_az = (int16_t)((accel_raw[5] << 8) | accel_raw[4]);

            int16_t raw_gx = (int16_t)((gyro_raw[1] << 8) | gyro_raw[0]);
            int16_t raw_gy = (int16_t)((gyro_raw[3] << 8) | gyro_raw[2]);
            int16_t raw_gz = (int16_t)((gyro_raw[5] << 8) | gyro_raw[4]);

            int16_t raw_h = (int16_t)((euler_raw[1] << 8) | euler_raw[0]);
            int16_t raw_r = (int16_t)((euler_raw[3] << 8) | euler_raw[2]);
            int16_t raw_p = (int16_t)((euler_raw[5] << 8) | euler_raw[4]);

            furi_mutex_acquire(state->mutex, FuriWaitForever);
            state->connected = true;
            state->ax = (float)raw_ax / 100.0f;
            state->ay = (float)raw_ay / 100.0f;
            state->az = (float)raw_az / 100.0f;

            state->gx = (float)raw_gx / 16.0f;
            state->gy = (float)raw_gy / 16.0f;
            state->gz = (float)raw_gz / 16.0f;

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

    gui_remove_view_port(gui, view_port);
    view_port_free(view_port);
    furi_record_close(RECORD_GUI);
    furi_message_queue_free(event_queue);
    furi_mutex_free(state->mutex);
    free(state);

    return 0;
}
