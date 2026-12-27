/* The C controller as an FMU (FMI 2.0, co-simulation), for Simulink and other simulation tools.
 *
 * Inputs are plain values such as speed and distance. Inside, they are packed into the same CAN
 * messages, with counter and checksum, and sent in the rhythm of the real sensors. So the
 * unchanged controller runs here too, with all its checks. */
#include "aeb.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT __attribute__((visibility("default")))
#endif

/* Types of the FMI 2.0 standard. */
typedef void *component_t;
typedef unsigned int reference_t;
typedef int bool_t;
typedef const char *string_t;
typedef enum { OK, WARNING, DISCARD, ERROR, FATAL, PENDING } status_t;

enum { LIMITS = 8 }; /* of each kind, see aeb_config_t */

/* Order as in scripts/build_fmu.py. A test checks every variable. */
enum { SPEED, ACCELERATION, ROAD_GRIP, GAP, CLOSING_SPEED, CAMERA_DISTANCE, BRAKE_REQUEST, TIME_TO_COLLISION, FIRST_LIMIT, REALS = FIRST_LIMIT + LIMITS };
enum { DECISION, MODE, FAULTS, FIRST_COUNT, INTEGERS = FIRST_COUNT + LIMITS };
enum { TARGET_VALID, CAMERA_SEES_OBJECT, VEHICLE_SIGNALS_ALIVE, RADAR_ALIVE, CAMERA_ALIVE, BOOLEANS };

enum { STEP_MS = 10, EGO_PERIOD_MS = 20, RADAR_PERIOD_MS = 77, CAMERA_PERIOD_MS = 83 };

typedef struct {
    double real[REALS];
    int integer[INTEGERS];
    bool_t boolean[BOOLEANS];
    double start;
    uint32_t next_ms;
    uint8_t counter[3];
    aeb_t controller;
} unit_t;

static void set_defaults(unit_t *u)
{
    memset(u, 0, sizeof(*u));
    u->real[TIME_TO_COLLISION] = 655.35;
    u->boolean[VEHICLE_SIGNALS_ALIVE] = u->boolean[RADAR_ALIVE] = u->boolean[CAMERA_ALIVE] = 1;
#include "defaults.h" /* limits from configs/controller.yaml */
}

/* Whole steps as in the CAN message, limited to its range. */
static int32_t raw(double value, double unit, int32_t low, int32_t high)
{
    double steps = rint(value / unit);
    if (!(steps > low)) return low; /* also if the value is not a number */
    return steps > high ? high : (int32_t)steps;
}

static void put(uint8_t *p, int32_t v)
{
    p[0] = (uint8_t)((uint32_t)v & 0xFFu);
    p[1] = (uint8_t)(((uint32_t)v >> 8) & 0xFFu);
}

static void send(unit_t *u, int which, uint32_t id, aeb_frame_t *f, uint32_t now_ms)
{
    f->id = id;
    f->dlc = 8u;
    f->data[6] = u->counter[which];
    f->data[7] = aeb_checksum(id, f->data);
    u->counter[which] = (uint8_t)((u->counter[which] + 1u) & 0x0Fu);
    aeb_on_frame(&u->controller, f, now_ms);
}

static void one_step(unit_t *u, uint32_t now)
{
    if (now % EGO_PERIOD_MS == 0u && u->boolean[VEHICLE_SIGNALS_ALIVE]) {
        aeb_frame_t f = {0};
        put(&f.data[0], raw(u->real[SPEED], 0.01, 0, 65535));
        put(&f.data[2], raw(u->real[ACCELERATION], 0.01, -32768, 32767));
        f.data[4] = (uint8_t)raw(u->real[ROAD_GRIP], 0.1, 0, 255);
        send(u, 0, AEB_ID_EGO, &f, now);
    }
    if (now % RADAR_PERIOD_MS < STEP_MS && u->boolean[RADAR_ALIVE]) {
        aeb_frame_t f = {0};
        put(&f.data[0], raw(u->real[GAP], 0.01, 0, 65535));
        put(&f.data[2], raw(u->real[CLOSING_SPEED], 0.01, -32768, 32767));
        f.data[4] = u->boolean[TARGET_VALID] ? 1u : 0u;
        send(u, 1, AEB_ID_RADAR, &f, now);
    }
    if (now % CAMERA_PERIOD_MS < STEP_MS && u->boolean[CAMERA_ALIVE]) {
        aeb_frame_t f = {0};
        f.data[0] = u->boolean[CAMERA_SEES_OBJECT] ? 1u : 0u;
        f.data[1] = (uint8_t)raw(u->real[CAMERA_DISTANCE], 1.0, 0, 255);
        send(u, 2, AEB_ID_CAMERA, &f, now);
    }
    aeb_frame_t s;
    aeb_step(&u->controller, now, &s);
    u->integer[DECISION] = s.data[0] & 3;
    u->integer[MODE] = (s.data[0] >> 2) & 3;
    u->integer[FAULTS] = s.data[1];
    u->real[BRAKE_REQUEST] = (s.data[2] | (s.data[3] << 8)) * 0.01;
    u->real[TIME_TO_COLLISION] = (s.data[4] | (s.data[5] << 8)) * 0.01;
}

static void start_controller(unit_t *u)
{
    aeb_config_t c;
    float *limits[LIMITS] = {&c.brake_threshold, &c.max_brake, &c.brake_delay_s, &c.warn_lead_s, &c.standstill_gap_m,
                        &c.min_ego_speed, &c.min_closing, &c.blind_max_gap_m};
    uint32_t *counts[LIMITS] = {&c.confirm_frames, &c.frozen_frames, &c.radar_timeout_ms, &c.camera_timeout_ms,
                           &c.ego_timeout_ms, &c.warn_hold_ms, &c.fault_hold_ms, &c.blind_ms};
    for (int i = 0; i < LIMITS; i++) {
        *limits[i] = (float)u->real[FIRST_LIMIT + i];
        *counts[i] = (uint32_t)u->integer[FIRST_COUNT + i];
    }
    aeb_init(&u->controller, &c);
    u->next_ms = 0;
    memset(u->counter, 0, sizeof(u->counter));
}

/* --- Functions of the standard ------------------------------------------------------------- */

EXPORT const char *fmi2GetTypesPlatform(void) { return "default"; }
EXPORT const char *fmi2GetVersion(void) { return "2.0"; }

EXPORT component_t fmi2Instantiate(string_t name, int type, string_t guid, string_t resources, const void *functions,
                                   bool_t visible, bool_t logging)
{
    (void)name; (void)resources; (void)functions; (void)visible; (void)logging;
    if (type != 1 || !guid || strcmp(guid, GUID) != 0) return NULL; /* 1: co-simulation */
    unit_t *u = malloc(sizeof(*u));
    if (u) set_defaults(u);
    return u;
}

EXPORT void fmi2FreeInstance(component_t c) { free(c); }
EXPORT status_t fmi2Reset(component_t c) { set_defaults(c); return OK; }
EXPORT status_t fmi2Terminate(component_t c) { (void)c; return OK; }
EXPORT status_t fmi2EnterInitializationMode(component_t c) { (void)c; return OK; }
EXPORT status_t fmi2ExitInitializationMode(component_t c) { start_controller(c); return OK; }

EXPORT status_t fmi2SetupExperiment(component_t c, bool_t has_tolerance, double tolerance, double start,
                                    bool_t has_stop, double stop)
{
    (void)has_tolerance; (void)tolerance; (void)has_stop; (void)stop;
    ((unit_t *)c)->start = start;
    return OK;
}

/* The controller works every 10 ms, no matter how long the steps of the simulation tool are. */
EXPORT status_t fmi2DoStep(component_t c, double time, double step, bool_t no_going_back)
{
    unit_t *u = c;
    (void)no_going_back;
    double end_ms = (time + step - u->start) * 1000.0 - 1e-6;
    while ((double)u->next_ms < end_ms) {
        one_step(u, u->next_ms);
        u->next_ms += STEP_MS;
    }
    return OK;
}

#define ACCESS(NAME, TYPE, FIELD, SIZE)                                                                  \
    EXPORT status_t fmi2Get##NAME(component_t c, const reference_t r[], size_t n, TYPE v[])              \
    {                                                                                                    \
        for (size_t i = 0; i < n; i++) {                                                                 \
            if (r[i] >= (reference_t)(SIZE)) return ERROR;                                               \
            v[i] = ((unit_t *)c)->FIELD[r[i]];                                                           \
        }                                                                                                \
        return OK;                                                                                       \
    }                                                                                                    \
    EXPORT status_t fmi2Set##NAME(component_t c, const reference_t r[], size_t n, const TYPE v[])        \
    {                                                                                                    \
        for (size_t i = 0; i < n; i++) {                                                                 \
            if (r[i] >= (reference_t)(SIZE)) return ERROR;                                               \
            ((unit_t *)c)->FIELD[r[i]] = v[i];                                                           \
        }                                                                                                \
        return OK;                                                                                       \
    }
ACCESS(Real, double, real, REALS)
ACCESS(Integer, int, integer, INTEGERS)
ACCESS(Boolean, bool_t, boolean, BOOLEANS)

/* Required by the standard, but not used by this unit. */
EXPORT status_t fmi2GetString(component_t c, const reference_t r[], size_t n, string_t v[]) { (void)c; (void)r; (void)v; return n ? ERROR : OK; }
EXPORT status_t fmi2SetString(component_t c, const reference_t r[], size_t n, const string_t v[]) { (void)c; (void)r; (void)v; return n ? ERROR : OK; }
EXPORT status_t fmi2SetDebugLogging(component_t c, bool_t on, size_t n, const string_t v[]) { (void)c; (void)on; (void)n; (void)v; return OK; }
EXPORT status_t fmi2GetFMUstate(component_t c, void **s) { (void)c; (void)s; return ERROR; }
EXPORT status_t fmi2SetFMUstate(component_t c, void *s) { (void)c; (void)s; return ERROR; }
EXPORT status_t fmi2FreeFMUstate(component_t c, void **s) { (void)c; (void)s; return ERROR; }
EXPORT status_t fmi2SerializedFMUstateSize(component_t c, void *s, size_t *n) { (void)c; (void)s; (void)n; return ERROR; }
EXPORT status_t fmi2SerializeFMUstate(component_t c, void *s, char v[], size_t n) { (void)c; (void)s; (void)v; (void)n; return ERROR; }
EXPORT status_t fmi2DeSerializeFMUstate(component_t c, const char v[], size_t n, void **s) { (void)c; (void)v; (void)n; (void)s; return ERROR; }
EXPORT status_t fmi2GetDirectionalDerivative(component_t c, const reference_t a[], size_t n, const reference_t b[], size_t m, const double d[], double e[]) { (void)c; (void)a; (void)n; (void)b; (void)m; (void)d; (void)e; return ERROR; }
EXPORT status_t fmi2SetRealInputDerivatives(component_t c, const reference_t r[], size_t n, const int o[], const double v[]) { (void)c; (void)r; (void)n; (void)o; (void)v; return ERROR; }
EXPORT status_t fmi2GetRealOutputDerivatives(component_t c, const reference_t r[], size_t n, const int o[], double v[]) { (void)c; (void)r; (void)n; (void)o; (void)v; return ERROR; }
EXPORT status_t fmi2CancelStep(component_t c) { (void)c; return ERROR; }
EXPORT status_t fmi2GetStatus(component_t c, int k, status_t *v) { (void)c; (void)k; (void)v; return DISCARD; }
EXPORT status_t fmi2GetRealStatus(component_t c, int k, double *v) { (void)c; (void)k; (void)v; return DISCARD; }
EXPORT status_t fmi2GetIntegerStatus(component_t c, int k, int *v) { (void)c; (void)k; (void)v; return DISCARD; }
EXPORT status_t fmi2GetBooleanStatus(component_t c, int k, bool_t *v) { (void)c; (void)k; (void)v; return DISCARD; }
EXPORT status_t fmi2GetStringStatus(component_t c, int k, string_t *v) { (void)c; (void)k; (void)v; return DISCARD; }
