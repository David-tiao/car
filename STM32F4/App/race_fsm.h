#ifndef RACE_FSM_H
#define RACE_FSM_H

#include <stdint.h>

#define RACE_MAX_ACTIONS 24U
#define RACE_TASK_CODE_SIZE 16U

typedef enum {
    RACE_READY = 0,
    RACE_RUNNING,
    RACE_DONE,
    RACE_FAULT,
    RACE_ABORTED,
    RACE_TASK
} RaceState;

typedef enum {
    RACE_ACTION_MOVE = 0,
    RACE_ACTION_TURN,
    RACE_ACTION_SETTLE,
    RACE_ACTION_SCAN
} RaceActionKind;

typedef enum {
    RACE_ERROR_NONE = 0,
    RACE_ERROR_CONFIG,
    RACE_ERROR_MOVE_TIMEOUT,
    RACE_ERROR_SCAN_TIMEOUT,
    RACE_ERROR_IMU,
    RACE_ERROR_LINK,
    RACE_ERROR_LOOP_STALL,
    RACE_ERROR_BOUNDARY,
    RACE_ERROR_VISION_CHECK,
    RACE_ERROR_ARM,
    RACE_ERROR_NO_PROGRESS,
    RACE_ERROR_SLIP
} RaceError;

typedef enum {
    FIELD_START_QR = 0, FIELD_QR_RAW, FIELD_RAW_ROUGH,
    FIELD_ROUGH_STORE, FIELD_STORE_RAW, FIELD_STORE_HOME, FIELD_LOCAL
} RaceFieldLeg;
typedef enum {
    FIELD_STATION_QR = 0, FIELD_STATION_RAW,
    FIELD_STATION_ROUGH, FIELD_STATION_STORE
} RaceFieldStation;

typedef struct {
    float x, y, yaw;
    float vx, vy, omega;
    uint8_t imu_valid;
} RaceFeedback;

typedef struct {
    RaceActionKind kind;
    float x, y, yaw;
    uint32_t timeout_ms;
    uint32_t hold_ms;
} RaceAction;

typedef struct {
    RaceState state;
    RaceError error;
    uint8_t zone;
    uint8_t action_index;
    uint8_t action_count;
    uint8_t holding;
    uint8_t qr_valid;
    uint8_t field_mode, field_leg, slow_from;
    uint8_t picks, places;
    uint16_t degraded_placements; /* Bit 0..11 per off-centre placement. */
    uint32_t entered_ms;
    uint32_t hold_since_ms;
    uint32_t scan_session;
    RaceAction actions[RACE_MAX_ACTIONS];
    float origin_x, origin_y, origin_yaw;
    float target_x, target_y, target_yaw;
    char task_code[RACE_TASK_CODE_SIZE];
    uint8_t colors[2][3];
    uint8_t positions[2][3];
} RaceFsm;

void Race_Init(RaceFsm *race);
uint8_t Race_SelectZone(RaceFsm *race, uint8_t zone);
uint8_t Race_RunActions(RaceFsm *race, const RaceAction *actions, uint8_t count,
                       const RaceFeedback *feedback, uint32_t now);
uint8_t Race_StartQrRoute(RaceFsm *race, const RaceFeedback *feedback, uint32_t now);
/* Field route APIs preserve the initial odometry frame and QR task. */
uint8_t Race_PreflightField(uint8_t zone,const RaceFeedback *initial,uint32_t now);
uint8_t Race_StartFieldQr(RaceFsm *race, const RaceFeedback *feedback, uint32_t now);
uint8_t Race_StartFieldLeg(RaceFsm *race, RaceFieldLeg leg,
                          const RaceFeedback *feedback, uint32_t now);
uint8_t Race_StartFieldLocal(RaceFsm *race, float world_dx, float world_dy,
                            const RaceFeedback *feedback, uint32_t now);
uint8_t Race_StartFieldSearch(RaceFsm *race, RaceFieldStation station,
                             float offset_m, const RaceFeedback *feedback, uint32_t now);
uint8_t Race_FieldPoseSafe(const RaceFsm *race, const RaceFeedback *feedback);
uint8_t Race_FieldAtHome(const RaceFsm *race, const RaceFeedback *feedback);
void Race_Tick(RaceFsm *race, const RaceFeedback *feedback, uint32_t now);
void Race_Abort(RaceFsm *race);
void Race_Fail(RaceFsm *race, RaceError error);
uint8_t Race_SubmitQr(RaceFsm *race, uint32_t session, const char *code);
uint8_t Race_ParseTask(const char *code, uint8_t colors[2][3], uint8_t positions[2][3]);

#endif
