#include "app_mode.h"
#include "app_race.h"
#include "app_ring_align.h"
#include "race_config.h"
#include "vision.h"
#include "app_imu.h"
#include "app_pick_fsm.h"
#include "app_pick_motion.h"
#include <math.h>
#include <stdlib.h>
#include "app_stepper_openloop.h"
#include "bsp_servo.h"
#include "race_task_plan.h"
#include "race_ui.h"
#include <string.h>

#if APP_RUN_MODE == APP_MODE_RACE
#if (RACE_PICK_ENABLE != 0U) && (RACE_PICK_DIRECT_KEY_TEST == 0U)
#define RACE_FULL_MISSION 1
#else
#define RACE_FULL_MISSION 0
#endif
static RaceFsm s_race;
static MecanumChassis_t *s_chassis;
static uint32_t s_boot, s_frames, s_last_imu;
static volatile uint32_t s_last_poll;
static volatile uint8_t s_active, s_control, s_stalled;
static RaceInput s_input;
static PickFsm s_pick;
static RaceTaskPlan s_plan;
static AppRingAlign s_ring;
static uint8_t s_direct_cycle_done, s_outputs_stopped;
static uint8_t s_ring_control;
#if (RACE_PICK_DIRECT_KEY_TEST != 0U)
static void start_direct_pick(uint32_t now, uint8_t reverse)
{
    if (PickFsm_IsReady(&s_pick)) {
        if (reverse) (void)PickFsm_StartReverse(&s_pick, now);
        else (void)PickFsm_Start(&s_pick, now);
    }
}
#endif


static const PickConfig s_pick_config = {
    RACE_PICK_ROTATE_HOME_DEG,
    RACE_PICK_ROTATE_PLACE_DEG,
    RACE_PICK_GRIPPER_OPEN_DEG,
    RACE_PICK_GRIPPER_PRECLOSE_DEG,
    RACE_PICK_GRIPPER_CLOSE_DEG,
    RACE_PICK_LIFT_APPROACH_STEPS,
    RACE_PICK_LIFT_DROP_TO_GRAB_STEPS,
    RACE_PICK_FORWARD_TO_170_STEPS,
    RACE_PICK_FORWARD_RESET_LIFT_STEPS,
    RACE_PICK_REVERSE_TO_175_STEPS,
    RACE_PICK_REVERSE_TO_141_STEPS,
    RACE_PICK_REVERSE_TO_175_AFTER_CLOSE_STEPS,
    RACE_PICK_REVERSE_TO_GROUND_STEPS,
    RACE_PICK_REVERSE_RESET_LIFT_STEPS,
    RACE_PICK_LIFT_FREQUENCY_HZ,
    RACE_PICK_LIFT_ACCEL_RPMS,
    RACE_PICK_ROTATE_SPEED_DPS,
    RACE_PICK_ROTATE_ACCEL_DPS2,
    RACE_PICK_GRIPPER_SPEED_DPS,
    RACE_PICK_GRIPPER_ACCEL_DPS2,
    RACE_PICK_LIFT_BEFORE_ROTATE_DONE_MS,
    RACE_PICK_SERVO_TIMEOUT_MS,
    RACE_PICK_LIFT_TIMEOUT_MS,
    RACE_PICK_SETTLE_MS,
    RACE_PICK_DIRECTION_SETTLE_MS,
    RACE_PICK_ROTATE_TRIGGER_STEPS,
    RACE_PICK_REVERSE_ROTATE_TRIGGER_STEPS,
    RACE_PICK_REVERSE_HOME_ROTATE_TRIGGER_STEPS,
    RACE_PICK_FORWARD_CYCLES,
    RACE_PICK_TURNTABLE_SERVO_SPEED_DPS,
    RACE_PICK_TURNTABLE_SERVO_ACCEL_DPS2
};

static void stop_outputs(void)
{
    Mecanum_Stop(s_chassis);
    Motor_Stop(s_chassis->motor_lf);
    Motor_Stop(s_chassis->motor_rf);
    Motor_Stop(s_chassis->motor_lb);
    Motor_Stop(s_chassis->motor_rb);
}

static void race_fail(RaceError error)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    s_control = 0U;
    Race_Fail(&s_race, s_stalled ? RACE_ERROR_LOOP_STALL : error);
    __set_PRIMASK(irq);
}

static void stop_vision_chassis(void *user)
{
    MecanumChassis_t *chassis = (MecanumChassis_t *)user;
    if (chassis != 0) Mecanum_Stop(chassis);
}

static const RingAlignConfig s_ring_config = {
    RACE_RING_J00_PX_PER_M,
    RACE_RING_J01_PX_PER_M,
    RACE_RING_J10_PX_PER_M,
    RACE_RING_J11_PX_PER_M,
    RACE_RING_GAIN,
    RACE_RING_MAX_STEP_M,
    RACE_RING_MIN_STEP_M,
    RACE_RING_MAX_SPEED_MPS,
    RACE_RING_MAX_OMEGA_RADPS,
    8.0f,
    8.0f
};

static RaceFeedback feedback(uint32_t now)
{
    RaceFeedback result;
    uint32_t saved_irq = __get_PRIMASK();
    __disable_irq();
    result.x = s_chassis->x_pos;
    result.y = s_chassis->y_pos;
    result.yaw = s_chassis->theta_pos;
    result.vx = s_chassis->vx_actual;
    result.vy = s_chassis->vy_actual;
    result.omega = s_chassis->omega_actual;
    __set_PRIMASK(saved_irq);
    result.imu_valid = app_imu_ok() && s_frames != 0U &&
                       (uint32_t)(now - s_last_imu) < RACE_IMU_STALE_MS;
    return result;
}

static uint8_t warmed_up(uint32_t now)
{
    return app_imu_bias_ready() && (uint32_t)(now - s_boot) >= RACE_WARMUP_MS;
}

#if RACE_FULL_MISSION
/* One mission coordinator owns every route, camera pose and arm operation.
 * All timeouts use unsigned tick differences; no blocking waits. */
typedef enum {
    M_QR, M_QR_RETRY_ZERO, M_QR_IDLE, M_QR_ZERO, M_FIRST_RAW, M_NEXT, M_ROUTE,
    M_PROGRESS_ACK, M_FINAL_ACK, M_PRE_TRAY_VIEW, M_PRE_TRAY_OBS, M_PRE_TRAY_ZERO,
    M_FIELD_VIEW, M_ALIGN, M_LOCAL, M_FIELD_ZERO,
    M_ARM, M_RAW_CLOSE, M_ARM_RESET,
    M_POST_FIELD_VIEW, M_POST_FIELD_OBS, M_POST_FIELD_ZERO,
    M_POST_TRAY_VIEW, M_POST_TRAY_OBS, M_POST_TRAY_ZERO
} MissionStage;
typedef enum { VIEW_IDLE, VIEW_LIFT, VIEW_ROTATE, VIEW_TRAY_TURN, VIEW_READY,
               VIEW_HOME, VIEW_TRAY_HOME, VIEW_LOWER, VIEW_DONE, VIEW_FAULT } ViewStage;
typedef enum { VIEW_QR, VIEW_FIELD, VIEW_TRAY } ViewKind;
static MissionStage s_mission_stage;
static ViewStage s_view;
static ViewKind s_view_kind;
static int32_t s_view_steps;
static uint32_t s_view_since, s_obs_since, s_obs_tx, s_stage_since;
static uint16_t s_obs_id;
static VisionObsMode s_obs_mode;
static VisionObservation s_closing_sample;
static uint8_t s_closing;
static uint8_t s_mission, s_qr_started, s_route_dirty, s_searches, s_corrections;
static uint8_t s_is_pick, s_is_raw, s_obs_color, s_obs_ring, s_obs_slot;
static RaceFieldStation s_station;
static VisionObsMode s_before_field, s_after_field;
static uint32_t s_peer_epoch, s_progress_since, s_slip_since, s_progress_steps;
static float s_progress_x, s_progress_y, s_progress_yaw, s_progress_servo[SERVO_COUNT];
static uint8_t s_slip_pending;

static uint8_t matrix_valid(float a,float b,float c,float d)
{
    float det=a*d-b*c;
    return isfinite(det) && fabsf(det)>0.000001f;
}
static uint8_t mission_config_valid(void)
{
    int64_t up=RACE_PICK_LIFT_UP_SIGN;
    int64_t max_up=(int64_t)RACE_PICK_REVERSE_TO_175_STEPS*up;
    return RACE_MISSION_CALIBRATED && RACE_PICK_TURNTABLE_ENABLE &&
        !RACE_PICK_TURNTABLE_ONLY && RACE_BODY_LENGTH_M>0.0f &&
        RACE_BODY_WIDTH_M>0.0f && RACE_STACK_EXTRA_STEPS>0U &&
        (int64_t)RACE_STACK_EXTRA_STEPS<
            llabs((long long)RACE_PICK_REVERSE_TO_GROUND_STEPS) &&
        (int64_t)RACE_QR_VIEW_LIFT_STEPS*up>=0 &&
        (int64_t)RACE_QR_VIEW_LIFT_STEPS*up<=max_up &&
        (int64_t)RACE_FIELD_VIEW_LIFT_STEPS*up>=0 &&
        (int64_t)RACE_FIELD_VIEW_LIFT_STEPS*up<=max_up &&
        (int64_t)RACE_TRAY_VIEW_LIFT_STEPS*up>0 &&
        (int64_t)RACE_TRAY_VIEW_LIFT_STEPS*up<=max_up &&
        matrix_valid(RACE_RAW_J00,RACE_RAW_J01,RACE_RAW_J10,RACE_RAW_J11) &&
        matrix_valid(RACE_RING_J00_PX_PER_M,RACE_RING_J01_PX_PER_M,
                     RACE_RING_J10_PX_PER_M,RACE_RING_J11_PX_PER_M) &&
        matrix_valid(RACE_MATERIAL_J00,RACE_MATERIAL_J01,
                     RACE_MATERIAL_J10,RACE_MATERIAL_J11);
}
static void mission_stage(MissionStage stage,uint32_t now)
{
    s_mission_stage=stage; s_stage_since=now;
}
static uint8_t advance_task(void)
{
    uint32_t irq = __get_PRIMASK();
    uint8_t advanced;
    __disable_irq();
    advanced = !s_stalled && s_control && RaceTaskPlan_Advance(&s_plan);
    __set_PRIMASK(irq);
    if (!advanced) race_fail(RACE_ERROR_CONFIG);
    return advanced;
}

/* No synthetic movement to reset the inactivity timer. Actual chassis
 * odometry plus generated lift/servo progress are the available proxies.
 * Open-loop mechanics cannot prove actual displacement. */
static void mission_watch_start(const RaceFeedback *f,uint32_t now)
{
    unsigned i;
    s_peer_epoch=Vision_GetDefault()->peer_epoch;
    s_progress_since=now; s_slip_pending=0U; s_slip_since=now;
    s_progress_x=f->x; s_progress_y=f->y; s_progress_yaw=f->yaw;
    s_progress_steps=AppStepper_GetRemainingSteps(STEPPER_AXIS_1);
    for (i=0U;i<SERVO_COUNT;i++) s_progress_servo[i]=Servo_GetAngle((uint8_t)i);
}
static uint8_t mission_watch_poll(const RaceFeedback *f,uint32_t now)
{
    unsigned i; uint8_t progress=0U, slipping;
    uint32_t remaining=AppStepper_GetRemainingSteps(STEPPER_AXIS_1);
    uint32_t irq=__get_PRIMASK();
    __disable_irq();
    slipping=MecanumChassis_GetNav()->slipping;
    __set_PRIMASK(irq);
    if (slipping) {
        if (!s_slip_pending) { s_slip_pending=1U;s_slip_since=now; }
        else if ((uint32_t)(now-s_slip_since)>=RACE_SLIP_STOP_HOLD_MS) {
            race_fail(RACE_ERROR_SLIP); return 0U;
        }
    } else s_slip_pending=0U;
    if (s_race.state == RACE_RUNNING) {
        /* Count approach to the commanded target. Odometry jitter or motion
         * away from it cannot continually renew the inactivity window. */
        float previous = hypotf(s_race.target_x-s_progress_x, s_race.target_y-s_progress_y);
        float current = hypotf(s_race.target_x-f->x, s_race.target_y-f->y);
        float previous_yaw = s_race.target_yaw-s_progress_yaw;
        float current_yaw = s_race.target_yaw-f->yaw;
        if (previous-current >= RACE_PROGRESS_DIST_M ||
            fabsf(atan2f(sinf(previous_yaw),cosf(previous_yaw))) -
            fabsf(atan2f(sinf(current_yaw),cosf(current_yaw))) >= RACE_PROGRESS_YAW_RAD) {
            s_progress_x=f->x; s_progress_y=f->y; s_progress_yaw=f->yaw;
            progress=1U;
        }
    }
    if (remaining<s_progress_steps) progress=1U;
    s_progress_steps=remaining;
    for (i=0U;i<SERVO_COUNT;i++) {
        float angle=Servo_GetAngle((uint8_t)i);
        if (fabsf(angle-s_progress_servo[i])>=RACE_PROGRESS_SERVO_DEG) {
            s_progress_servo[i]=angle;progress=1U;
        }
    }
    if (progress) s_progress_since=now;
    if ((uint32_t)(now-s_progress_since)>=RACE_NO_PROGRESS_TIMEOUT_MS) {
        race_fail(RACE_ERROR_NO_PROGRESS);return 0U;
    }
    return 1U;
}
static uint8_t start_view_lift(int32_t steps)
{
    if (!steps) return 1U;
    return AppStepper_MoveStepsProfile(STEPPER_AXIS_1,steps,
        RACE_PICK_LIFT_FREQUENCY_HZ,RACE_PICK_LIFT_ACCEL_RPMS)==HAL_OK;
}
static void view_begin(ViewKind kind,uint8_t slot,uint32_t now)
{
    if ((s_view!=VIEW_IDLE && s_view!=VIEW_DONE) ||
        slot>=3U || !PickFsm_IsReady(&s_pick)) { s_view=VIEW_FAULT; return; }
    Mecanum_Stop(s_chassis);
    s_view_kind=kind;
    s_view_steps=kind==VIEW_QR?RACE_QR_VIEW_LIFT_STEPS:
        kind==VIEW_TRAY?RACE_TRAY_VIEW_LIFT_STEPS:RACE_FIELD_VIEW_LIFT_STEPS;
    s_obs_slot=slot;
    s_view_since=now;
    if (!start_view_lift(s_view_steps)) { s_view=VIEW_FAULT; return; }
    /* Tray angle command is issued only after lifting to measured clearance. */
    s_view=VIEW_LIFT;
}
static void view_end(uint32_t now)
{
    if (s_view!=VIEW_READY) { s_view=VIEW_FAULT; return; }
    s_view_since=now;
    if (s_view_kind==VIEW_TRAY) {
        PickMotion_SetHolder(&s_pick_config,PICK_HOLDER_HOME);
        s_view=VIEW_HOME;
    } else {
        if (!start_view_lift(-s_view_steps)) { s_view=VIEW_FAULT; return; }
        s_view=VIEW_LOWER;
    }
}
static void view_poll(uint32_t now)
{
    static const float angles[3]={90.0f,0.0f,270.0f};
    if (s_view==VIEW_IDLE || s_view==VIEW_READY || s_view==VIEW_DONE || s_view==VIEW_FAULT)
        return;
    if ((uint32_t)(now-s_view_since)>=RACE_PICK_LIFT_TIMEOUT_MS) {
        s_view=VIEW_FAULT; return;
    }
    Servo_Poll(); AppStepper_Poll();
    switch (s_view) {
    case VIEW_LIFT:
        if (!AppStepper_IsBusy(STEPPER_AXIS_1)) {
            if (s_view_kind==VIEW_TRAY) {
                PickMotion_SetHolder(&s_pick_config,PICK_HOLDER_PLACE);
                s_view=VIEW_ROTATE; s_view_since=now;
            } else s_view=VIEW_READY;
        }
        break;
    case VIEW_ROTATE:
        if (!Servo_IsBusy(SERVO_2)) {
            PickMotion_SetReverseTray(&s_pick_config,angles[s_obs_slot]);
            s_view=VIEW_TRAY_TURN;s_view_since=now;
        } else if ((uint32_t)(now-s_view_since)>=RACE_PICK_SERVO_TIMEOUT_MS) s_view=VIEW_FAULT;
        break;
    case VIEW_TRAY_TURN:
        if (!Servo_IsBusy(SERVO_3)) s_view=VIEW_READY;
        else if ((uint32_t)(now-s_view_since)>=RACE_PICK_SERVO_TIMEOUT_MS) s_view=VIEW_FAULT;
        break;
    case VIEW_HOME:
        if (!Servo_IsBusy(SERVO_2)) {
            PickMotion_SetTrayHome(&s_pick_config);
            s_view=VIEW_TRAY_HOME;s_view_since=now;
        } else if ((uint32_t)(now-s_view_since)>=RACE_PICK_SERVO_TIMEOUT_MS) s_view=VIEW_FAULT;
        break;
    case VIEW_TRAY_HOME:
        if (!Servo_IsBusy(SERVO_3)) {
            if (!start_view_lift(-s_view_steps)) s_view=VIEW_FAULT;
            else { s_view=VIEW_LOWER; s_view_since=now; }
        } else if ((uint32_t)(now-s_view_since)>=RACE_PICK_SERVO_TIMEOUT_MS) s_view=VIEW_FAULT;
        break;
    case VIEW_LOWER:
        if (!AppStepper_IsBusy(STEPPER_AXIS_1)) s_view=VIEW_DONE;
        break;
    default: s_view=VIEW_FAULT; break;
    }
}
static uint8_t obs_send(void)
{
    return Vision_RequestObservation(Vision_GetDefault(),(uint16_t)s_race.scan_session,
        s_obs_id,s_obs_mode,s_obs_color,s_obs_ring,s_obs_slot)!=0;
}
static uint8_t obs_begin(VisionObsMode mode,const TaskAction *a,uint32_t now)
{
    if (!a || s_obs_id==UINT16_MAX) return 0U;
    s_obs_id++; s_obs_mode=mode; s_obs_color=a->color;
    s_obs_ring=a->position; s_obs_slot=a->item;
    s_obs_since=s_obs_tx=now;
    return obs_send();
}
static const VisionObservation *obs_poll(uint32_t now)
{
    VisionContext *v=Vision_GetDefault();
    const VisionObservation *o=Vision_GetObservation(v,now);
    if (v->result==VISION_RESULT_ERROR || (o && o->status==2U)) {
        race_fail(RACE_ERROR_VISION_CHECK); return NULL;
    }
    if ((uint32_t)(now-s_obs_since)>=RACE_OBS_WAIT_MS) {
        race_fail(RACE_ERROR_VISION_CHECK); return NULL;
    }
    if (!o && (uint32_t)(now-s_obs_tx)>=RACE_OBS_RETRY_MS) {
        s_obs_tx=now;
        if (!obs_send()) race_fail(RACE_ERROR_LINK);
    }
    return o;
}
static void target_pixel(VisionObsMode mode,float *u,float *v)
{
    if (mode==OBS_RAW_SLOT) { *u=RACE_RAW_TARGET_U; *v=RACE_RAW_TARGET_V; }
    else if (mode==OBS_EMPTY_RING) { *u=RACE_RING_TARGET_U; *v=RACE_RING_TARGET_V; }
    else if (mode==OBS_STACK_TOP) { *u=RACE_STACK_TARGET_U; *v=RACE_STACK_TARGET_V; }
    else { *u=RACE_MATERIAL_TARGET_U; *v=RACE_MATERIAL_TARGET_V; }
}
/* Retain the chosen sample while the peer exits OBSERVE. No dependent
 * mechanism, local move or new request is dispatched while its ACK is due. */
static const VisionObservation *closed_observation(uint32_t now)
{
    VisionContext *v = Vision_GetDefault();
    const VisionObservation *o;
    if (s_closing) {
        if (v->pending != VISION_TXN_NONE) return NULL;
        s_closing = 0U;
        if ((uint32_t)(now-s_closing_sample.time_ms) > VISION_POS_TIMEOUT_MS) {
            race_fail(RACE_ERROR_VISION_CHECK);
            return NULL;
        }
        return &s_closing_sample;
    }
    o = obs_poll(now);
    if (!o) return NULL;
    if (o->status != 1U && !(s_mission_stage == M_ALIGN && o->status == 0U &&
            (uint32_t)(now-s_obs_since) >= RACE_SEARCH_DWELL_MS)) return NULL;
    s_closing_sample = *o;
    if (!Vision_EndObservation(v)) race_fail(RACE_ERROR_LINK);
    else s_closing = 1U;
    return NULL;
}

static uint8_t align_step(const VisionObservation *o,const RaceFeedback *f,uint32_t now)
{
    float a,b,c,d,u,v,ex,ey,det,dx,dy,len,co,si;
    target_pixel(s_obs_mode,&u,&v);
    ex=(float)o->u-u; ey=(float)o->v-v;
    if (fabsf(ex)<=RACE_ALIGN_TOL_PX && fabsf(ey)<=RACE_ALIGN_TOL_PX) return 2U;
    if (s_obs_mode==OBS_RAW_SLOT) {
        a=RACE_RAW_J00;b=RACE_RAW_J01;c=RACE_RAW_J10;d=RACE_RAW_J11;
    } else if (s_obs_mode==OBS_EMPTY_RING) {
        a=RACE_RING_J00_PX_PER_M;b=RACE_RING_J01_PX_PER_M;
        c=RACE_RING_J10_PX_PER_M;d=RACE_RING_J11_PX_PER_M;
    } else {
        a=RACE_MATERIAL_J00;b=RACE_MATERIAL_J01;
        c=RACE_MATERIAL_J10;d=RACE_MATERIAL_J11;
    }
    if (!matrix_valid(a,b,c,d) || ++s_corrections>RACE_ALIGN_MAX_CORRECTIONS) return 0U;
    det=a*d-b*c;
    dx=-RACE_RING_GAIN*(d*ex-b*ey)/det;
    dy=-RACE_RING_GAIN*(-c*ex+a*ey)/det;
    len=hypotf(dx,dy);
    if (!isfinite(len) || len<=0.0f) return 0U;
    if (len>RACE_LOCAL_SEARCH_STEP_M) {
        dx*=RACE_LOCAL_SEARCH_STEP_M/len;dy*=RACE_LOCAL_SEARCH_STEP_M/len;
    } else if (len<2.0f*RACE_LOCAL_POSITION_TOL_M) {
        dx*=2.0f*RACE_LOCAL_POSITION_TOL_M/len;
        dy*=2.0f*RACE_LOCAL_POSITION_TOL_M/len;
    }
    co=cosf(f->yaw);si=sinf(f->yaw);
    if (!Race_StartFieldLocal(&s_race,co*dx-si*dy,si*dx+co*dy,f,now))
        return 0U;
    s_route_dirty=1U;return 1U;
}
static uint8_t start_leg(RaceFieldLeg leg,const RaceFeedback *f,uint32_t now)
{
    if (!Race_StartFieldLeg(&s_race,leg,f,now)) {
        if (s_race.state!=RACE_FAULT) race_fail(RACE_ERROR_CONFIG);
        return 0U;
    }
    s_route_dirty=1U;return 1U;
}
static void begin_post_tray(const TaskAction *a,uint32_t now)
{
    view_begin(VIEW_TRAY,a->item,now);
    mission_stage(M_POST_TRAY_VIEW,now);
}
static void poll_mission(const RaceFeedback *f,uint32_t now)
{
    const TaskAction *a=RaceTaskPlan_Current(&s_plan);
    const VisionObservation *o;
    uint8_t result; float u,v,offset;
    VisionContext *vision=Vision_GetDefault();
    if (!s_mission || s_race.state==RACE_FAULT || s_race.state==RACE_ABORTED) return;
    if (!f->imu_valid) { race_fail(RACE_ERROR_IMU); return; }
    if ((s_race.state==RACE_TASK || s_race.state==RACE_RUNNING) &&
        !Race_FieldPoseSafe(&s_race,f)) {
        race_fail(RACE_ERROR_BOUNDARY);return;
    }
    if (!mission_watch_poll(f,now) || s_stalled) return;
    if (PickFsm_IsActive(&s_pick) || s_pick.state==PICK_RESETTING) PickFsm_Poll(&s_pick,now);
    if (s_pick.state==PICK_FAULT || s_pick.state==PICK_ABORTED) {
        race_fail(RACE_ERROR_ARM);return;
    }
    view_poll(now);
    if (s_view==VIEW_FAULT) { race_fail(RACE_ERROR_ARM); return; }
    if (s_mission_stage==M_PROGRESS_ACK || s_mission_stage==M_FINAL_ACK) {
        if (vision->pending != VISION_TXN_NONE) return;
        if (!advance_task()) return;
        if (s_mission_stage==M_FINAL_ACK) {
            if (!RaceTaskPlan_Done(&s_plan)) { race_fail(RACE_ERROR_CONFIG); return; }
            s_mission=0U; s_race.state=RACE_DONE;
        } else mission_stage(M_NEXT,now);
        return;
    }
    if (s_mission_stage==M_QR_RETRY_ZERO) {
        /* Scan timeout already selected the next route action, but never
         * dispatch it until the observation pose is safely retracted. */
        if (s_view==VIEW_DONE && vision->phase==VISION_IDLE) {
            s_race.entered_ms=now;
            s_route_dirty=1U;
            mission_stage(M_QR,now);
        } else if ((uint32_t)(now-s_stage_since)>=RACE_PICK_LIFT_TIMEOUT_MS)
            race_fail(RACE_ERROR_ARM);
        return;
    }
    if (s_mission_stage==M_QR) {
        if (s_race.state==RACE_DONE) {
            if (!s_race.qr_valid || !s_plan.valid) { race_fail(RACE_ERROR_CONFIG);return; }
            Mecanum_Stop(s_chassis);
            s_race.state=RACE_TASK;
            mission_stage(M_QR_IDLE,now);
        } else if (s_race.state==RACE_RUNNING &&
                   s_race.actions[s_race.action_index].kind==RACE_ACTION_SCAN &&
                   !s_qr_started) {
            if (s_view==VIEW_IDLE || s_view==VIEW_DONE) view_begin(VIEW_QR,0U,now);
            if (s_view==VIEW_READY) {
                s_race.entered_ms=now;
                if (!RaceVision_BeginScanSession(s_race.scan_session)) race_fail(RACE_ERROR_LINK);
                else s_qr_started=1U;
            }
        }
        return;
    }
    if (s_mission_stage==M_QR_IDLE) {
        if (vision->phase==VISION_IDLE && vision->result==VISION_RESULT_QR_DONE) {
            RaceVision_EndScan();view_end(now);mission_stage(M_QR_ZERO,now);
        } else if ((uint32_t)(now-s_stage_since)>=RACE_OBS_WAIT_MS)
            race_fail(RACE_ERROR_LINK);
        return;
    }
    if (s_mission_stage==M_QR_ZERO) {
        if (s_view==VIEW_DONE && start_leg(FIELD_QR_RAW,f,now)) mission_stage(M_FIRST_RAW,now);
        return;
    }
    if (s_mission_stage==M_FIRST_RAW || s_mission_stage==M_ROUTE || s_mission_stage==M_LOCAL) {
        if (s_race.state!=RACE_DONE) return;
        Mecanum_Stop(s_chassis);s_race.state=RACE_TASK;
        if (s_mission_stage==M_FIRST_RAW) { mission_stage(M_NEXT,now);return; }
        if (!a) { race_fail(RACE_ERROR_CONFIG);return; }
        if (s_mission_stage==M_LOCAL) {
            if (!obs_begin(s_before_field,a,now)) race_fail(RACE_ERROR_LINK);
            else mission_stage(M_ALIGN,now);
        } else if (a->kind==TASK_ACTION_RETURN_START) {
            if (!Race_FieldAtHome(&s_race,f) || s_race.picks!=12U || s_race.places!=12U) {
                race_fail(RACE_ERROR_BOUNDARY);return;
            }
            if (!Vision_ReportProgress(vision,(uint16_t)s_race.scan_session,
                                       s_race.picks,s_race.places,1U)) {
                race_fail(RACE_ERROR_LINK);return;
            }
            mission_stage(M_FINAL_ACK,now);
        } else {
            if (advance_task()) mission_stage(M_NEXT,now);
        }
        return;
    }
    if (!a) { race_fail(RACE_ERROR_CONFIG);return; }
    switch (s_mission_stage) {
    case M_NEXT:
        switch (a->kind) {
        case TASK_ACTION_GO_ROUGH:
            if (start_leg(FIELD_RAW_ROUGH,f,now)) mission_stage(M_ROUTE,now);
            return;
        case TASK_ACTION_GO_STORAGE:
            if (start_leg(FIELD_ROUGH_STORE,f,now)) mission_stage(M_ROUTE,now);
            return;
        case TASK_ACTION_GO_MATERIAL:
            if (start_leg(FIELD_STORE_RAW,f,now)) mission_stage(M_ROUTE,now);
            return;
        case TASK_ACTION_RETURN_START:
            if (start_leg(FIELD_STORE_HOME,f,now)) mission_stage(M_ROUTE,now);
            return;
        case TASK_ACTION_PICK:
            s_station=FIELD_STATION_RAW;s_before_field=OBS_RAW_SLOT;s_after_field=OBS_RAW_SLOT;break;
        case TASK_ACTION_PLACE_ROUGH:
            s_station=FIELD_STATION_ROUGH;s_before_field=OBS_EMPTY_RING;s_after_field=OBS_ROUGH_COLOR;break;
        case TASK_ACTION_RETRIEVE_ROUGH:
            s_station=FIELD_STATION_ROUGH;s_before_field=OBS_ROUGH_COLOR;s_after_field=OBS_EMPTY_RING;break;
        case TASK_ACTION_PLACE_STORAGE:
            s_station=FIELD_STATION_STORE;s_before_field=OBS_EMPTY_RING;s_after_field=OBS_STORE_COLOR;break;
        case TASK_ACTION_STACK_STORAGE:
            s_station=FIELD_STATION_STORE;s_before_field=OBS_STACK_BASE;s_after_field=OBS_STACK_TOP;break;
        default: race_fail(RACE_ERROR_CONFIG);return;
        }
        s_is_raw=a->kind==TASK_ACTION_PICK;
        s_is_pick=s_is_raw || a->kind==TASK_ACTION_RETRIEVE_ROUGH;
        s_searches=s_corrections=0U;
        view_begin(VIEW_TRAY,a->item,now);mission_stage(M_PRE_TRAY_VIEW,now);
        break;
    case M_PRE_TRAY_VIEW:
        if (s_view==VIEW_READY) {
            if (!obs_begin(s_is_pick?OBS_TRAY_EMPTY:OBS_TRAY_COLOR,a,now)) race_fail(RACE_ERROR_LINK);
            else mission_stage(M_PRE_TRAY_OBS,now);
        }
        break;
    case M_PRE_TRAY_OBS:
        o=closed_observation(now);
        if (o && o->status==1U) {
            view_end(now);mission_stage(M_PRE_TRAY_ZERO,now);
        }
        break;
    case M_PRE_TRAY_ZERO:
        if (s_view==VIEW_DONE) { view_begin(VIEW_FIELD,a->item,now);mission_stage(M_FIELD_VIEW,now); }
        break;
    case M_FIELD_VIEW:
        if (s_view==VIEW_READY) {
            if (!obs_begin(s_before_field,a,now)) race_fail(RACE_ERROR_LINK);
            else mission_stage(M_ALIGN,now);
        }
        break;
    case M_ALIGN:
        o=closed_observation(now);
        if (o && o->status==1U) {
            result=align_step(o,f,now);
            if (result==2U) { view_end(now);mission_stage(M_FIELD_ZERO,now); }
            else if (result==1U) mission_stage(M_LOCAL,now);
            else if (s_race.state!=RACE_FAULT) race_fail(RACE_ERROR_VISION_CHECK);
        } else if (o && o->status==0U && (uint32_t)(now-s_obs_since)>=RACE_SEARCH_DWELL_MS &&
                   s_race.state==RACE_TASK) {
            if (++s_searches>RACE_LOCAL_SEARCH_MAX_STEPS) {
                race_fail(RACE_ERROR_VISION_CHECK);break;
            }
            offset=((s_searches+1U)/2U)*RACE_LOCAL_SEARCH_STEP_M;
            if ((s_searches&1U)==0U) offset=-offset;
            if (!Race_StartFieldSearch(&s_race,s_station,offset,f,now)) {
                if (s_race.state!=RACE_FAULT) race_fail(RACE_ERROR_BOUNDARY);
            } else { s_route_dirty=1U;mission_stage(M_LOCAL,now); }
        }
        break;
    case M_FIELD_ZERO:
        if (s_view==VIEW_DONE) {
            uint32_t extra=a->kind==TASK_ACTION_STACK_STORAGE?RACE_STACK_EXTRA_STEPS:0U;
            if (!PickFsm_PrepareTransfer(&s_pick,&s_pick_config,a->item,extra,s_is_raw) ||
                !(s_is_pick?PickFsm_Start(&s_pick,now):PickFsm_StartReverse(&s_pick,now)))
                race_fail(RACE_ERROR_ARM);
            else mission_stage(M_ARM,now);
        }
        break;
    case M_ARM:
        if (s_is_raw && s_pick.state==PICK_FORWARD_CLOSE && !s_pick.grasp_confirmed) {
            if (!obs_begin(OBS_RAW_CLOSE,a,now)) race_fail(RACE_ERROR_LINK);
            else mission_stage(M_RAW_CLOSE,now);
        } else if (PickFsm_IsDone(&s_pick)) {
            PickFsm_Reset(&s_pick,now);mission_stage(M_ARM_RESET,now);
        }
        break;
    case M_RAW_CLOSE:
        o=closed_observation(now);
        if (o && o->status==1U) {
            if (!PickFsm_ConfirmGrasp(&s_pick)) race_fail(RACE_ERROR_ARM);
            else mission_stage(M_ARM,now);
        }
        break;
    case M_ARM_RESET:
        if (PickFsm_IsReady(&s_pick)) {
            if (s_is_raw) begin_post_tray(a,now);
            else { view_begin(VIEW_FIELD,a->item,now);mission_stage(M_POST_FIELD_VIEW,now); }
        } else if ((uint32_t)(now-s_stage_since)>=RACE_PICK_SERVO_TIMEOUT_MS)
            race_fail(RACE_ERROR_ARM);
        break;
    case M_POST_FIELD_VIEW:
        if (s_view==VIEW_READY) {
            if (!obs_begin(s_after_field,a,now)) race_fail(RACE_ERROR_LINK);
            else mission_stage(M_POST_FIELD_OBS,now);
        }
        break;
    case M_POST_FIELD_OBS:
        o=closed_observation(now);
        if (o && o->status==1U) {
            target_pixel(s_after_field,&u,&v);
            /* Never move or push already released material to improve its score. */
            float ex=fabsf((float)o->u-u), ey=fabsf((float)o->v-v);
            if (ex>RACE_VERIFY_TOL_PX || ey>RACE_VERIFY_TOL_PX) {
                /* Only a verified placement inside the measured recovery
                 * window can continue at reduced precision. */
                if (s_is_pick || !(hypotf(ex,ey)<=RACE_RECOVERABLE_RADIUS_PX)) {
                    race_fail(RACE_ERROR_VISION_CHECK); break;
                }
                s_race.degraded_placements |= (uint16_t)(1U << s_race.places);
            }
            view_end(now);mission_stage(M_POST_FIELD_ZERO,now);
        }
        break;
    case M_POST_FIELD_ZERO:
        if (s_view==VIEW_DONE) begin_post_tray(a,now);
        break;
    case M_POST_TRAY_VIEW:
        if (s_view==VIEW_READY) {
            if (!obs_begin(s_is_pick?OBS_TRAY_COLOR:OBS_TRAY_EMPTY,a,now)) race_fail(RACE_ERROR_LINK);
            else mission_stage(M_POST_TRAY_OBS,now);
        }
        break;
    case M_POST_TRAY_OBS:
        o=closed_observation(now);
        if (o && o->status==1U) {
            view_end(now);mission_stage(M_POST_TRAY_ZERO,now);
        }
        break;
    case M_POST_TRAY_ZERO:
        if (s_view==VIEW_DONE) {
            uint32_t irq=__get_PRIMASK();
            __disable_irq();
            if (!s_stalled && s_control) {
                if (s_is_pick) s_race.picks++; else s_race.places++;
            }
            __set_PRIMASK(irq);
            if (s_stalled) { race_fail(RACE_ERROR_LOOP_STALL); return; }
            if (!Vision_ReportProgress(vision,(uint16_t)s_race.scan_session,
                                             s_race.picks,s_race.places,0U)) race_fail(RACE_ERROR_LINK);
            else mission_stage(M_PROGRESS_ACK,now);
        }
        break;
    default: race_fail(RACE_ERROR_CONFIG);break;
    }
}
#endif /* RACE_FULL_MISSION */

void AppRace_Init(MecanumChassis_t *chassis)
{
    s_chassis = chassis;
    memset(&s_plan,0,sizeof(s_plan));
#if RACE_FULL_MISSION
    s_mission=0U;s_qr_started=0U;s_route_dirty=0U;s_obs_id=0U;s_view=VIEW_IDLE;s_closing=0U;
    s_mission_stage=M_QR;
#endif
    s_direct_cycle_done = s_outputs_stopped = 0U;
    s_ring_control = 0U;
    Race_Init(&s_race);
    s_boot = HAL_GetTick();
    s_last_poll = s_boot;
    s_last_imu = s_boot;
    s_frames = app_imu_frames();
    s_active = 0U;
    s_stalled = 0U;
    s_control = 1U;
    RaceInput_Init(&s_input, s_boot);
    RaceUi_Init();
    if (RACE_PICK_ENABLE != 0U) {
        AppStepper_Init();
        Servo_Init();
#if (RACE_PICK_TURNTABLE_ENABLE == 0U)
        Servo_Disable(SERVO_3);
#else
        /* Hold PC7 output off at boot; the first tray command enables it. */
        Servo_Disable(SERVO_3);
#endif
    }
    PickFsm_Init(&s_pick, &s_pick_config);
    (void)PickFsm_SetReverseTurntableAngle(
        &s_pick, RACE_PICK_REVERSE_TURNTABLE_ANGLE_DEG);
    if (RACE_PICK_DIRECT_KEY_TEST != 0U) {
        PickFsm_Reset(&s_pick, s_boot);
    }
    stop_outputs();
    Mecanum_SetSpeedLimit(chassis, RACE_MOVE_SPEED_MPS, RACE_TURN_SPEED_RADPS);
    Mecanum_SetTolerance(chassis, RACE_POSITION_TOL_M * 0.5f, RACE_YAW_TOL_RAD * 0.5f);
    if (!RaceVision_Init()) race_fail(RACE_ERROR_LINK);
    Vision_SetStop(Vision_GetDefault(), stop_vision_chassis, chassis);
    AppRingAlign_Init(&s_ring, Vision_GetDefault(), chassis, &s_ring_config);
    if (!app_imu_ok()) race_fail(RACE_ERROR_IMU);
}

uint8_t AppRace_ControlTick(void)
{
    if (s_chassis == NULL) return 0U;
    if (!s_stalled && (s_active || s_ring_control) &&
        (uint32_t)(HAL_GetTick() - s_last_poll) >= RACE_IMU_STALE_MS) {
        s_stalled = 1U;
        s_control = 0U;
        s_active = 0U;
        stop_outputs();
        if (RACE_PICK_ENABLE) {
            Stepper_LockLift();
            Servo_HoldAll();
        }
    }
    return s_control;
}

void AppRace_Poll(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t frames = app_imu_frames();
    RaceState previous_state = s_race.state;
    uint8_t previous_index = s_race.action_index;
    uint32_t saved_irq;
    RaceFeedback current;
    char code[RACE_TASK_CODE_SIZE];
    uint8_t input_event;
    uint8_t can_start, has_qr;
    VisionContext *vision = Vision_GetDefault();
#if RACE_FULL_MISSION
    uint8_t was_scan=(s_race.state==RACE_RUNNING &&
        s_race.actions[s_race.action_index].kind==RACE_ACTION_SCAN);
#endif
    if (frames != s_frames) {
        s_frames = frames;
        s_last_imu = now;
    }
    current = feedback(now);
    if (s_stalled) race_fail(RACE_ERROR_LOOP_STALL);
    has_qr = RaceVision_Poll(code);
    if (vision->rx_fault || vision->tx_fault ||
        ((s_race.state == RACE_RUNNING || s_ring_control) && !RaceVision_Healthy())) {
        if (s_race.state == RACE_READY || s_race.state == RACE_RUNNING || s_race.state == RACE_TASK)
            race_fail(RACE_ERROR_LINK);
    }
#if RACE_FULL_MISSION
    if (s_mission && (!RaceVision_Healthy() || vision->peer_epoch != s_peer_epoch ||
        vision->result == VISION_RESULT_ERROR)) race_fail(RACE_ERROR_LINK);
#endif
#if RACE_FULL_MISSION
    if (s_mission && s_mission_stage == M_QR && s_race.state == RACE_RUNNING &&
        (uint32_t)(now-s_race.entered_ms) >= s_race.actions[s_race.action_index].timeout_ms)
        has_qr = 0U;
#endif
    if (has_qr) {
        if (Race_SubmitQr(&s_race, s_race.scan_session, code)) {
            /* Exactly once: validate and build the plan before moving on. */
            if (!RaceVision_AckQr(s_race.scan_session)) {
                race_fail(RACE_ERROR_LINK);
            } else if (!RaceTaskPlan_Build(&s_plan,
                                           (const uint8_t (*)[3])s_race.colors,
                                           (const uint8_t (*)[3])s_race.positions) ||
                       !RaceTaskPlan_Start(&s_plan)) {
                race_fail(RACE_ERROR_CONFIG);
            }
        } else if ((s_race.state == RACE_RUNNING
#if RACE_FULL_MISSION
                    || (s_mission && s_mission_stage==M_QR_IDLE)
#endif
                   ) && s_race.qr_valid &&
                   strcmp(s_race.task_code, code) == 0) {
            /* OpenMV retries QR until ACK, which itself may be lost.
             * Re-ACK identical data without advancing the race plan twice. */
            if (!RaceVision_AckQr(s_race.scan_session))
                race_fail(RACE_ERROR_LINK);
        }
    }
    if (s_race.state == RACE_RUNNING &&
        s_race.actions[s_race.action_index].kind == RACE_ACTION_SCAN &&
        RaceVision_ScanFailed()) {
        race_fail(RACE_ERROR_LINK);
    }
    if (
#if RACE_FULL_MISSION
        !s_mission &&
#endif
        (s_race.state == RACE_READY && (s_ring_control || Vision_RingActive(Vision_GetDefault())))) {
        AppRingAlign_Poll(&s_ring, now);
        if (Vision_RingFailed(Vision_GetDefault())) {
            s_ring_control = 0U;
            stop_outputs();
            s_control = 0U;
        } else if (Vision_RingSucceeded(Vision_GetDefault())) {
            s_ring_control = 0U;
            Mecanum_Stop(s_chassis);
        } else {
            s_ring_control = 1U;
        }
        s_active = s_ring_control;
        s_last_poll = now;
        RaceUi_Poll(&s_race, now, warmed_up(now));
        return;
    }
 #if (RACE_PICK_DIRECT_KEY_TEST != 0U)
    can_start = PickFsm_IsReady(&s_pick);
 #else
    can_start = (s_race.state == RACE_READY) && warmed_up(now) && current.imu_valid;
#if RACE_FULL_MISSION
    can_start=can_start && RaceVision_Healthy() && PickFsm_IsReady(&s_pick);
#endif
 #endif
    input_event = RaceInput_Poll(&s_input, now,
                                 s_race.state == RACE_RUNNING || s_race.state == RACE_TASK, can_start);
    if ((input_event & RACE_INPUT_PRESS) != 0U &&
        (s_race.state == RACE_RUNNING || s_race.state == RACE_TASK)) {
        Race_Abort(&s_race);
    }
 #if (RACE_PICK_DIRECT_KEY_TEST != 0U)
    if ((input_event & RACE_INPUT_SHORT_RELEASE) != 0U && can_start)
        start_direct_pick(now, 0U);
 #else
    if ((input_event & (RACE_INPUT_SHORT_RELEASE | RACE_INPUT_LONG_RELEASE)) != 0U &&
        s_race.state == RACE_READY && can_start) {
        uint8_t zone = (input_event & RACE_INPUT_LONG_RELEASE) ? 2U : 1U;
        if (Race_SelectZone(&s_race, zone)) {
#if RACE_FULL_MISSION
            if (!mission_config_valid()) race_fail(RACE_ERROR_CONFIG);
            else if (!Race_PreflightField(zone,&current,now))
                race_fail(RACE_ERROR_BOUNDARY);
            else if (Race_StartFieldQr(&s_race,&current,now)) {
                s_mission=1U;s_route_dirty=1U;s_qr_started=0U;
                mission_watch_start(&current,now);
                mission_stage(M_QR,now);
            }
#else
            if (RACE_MISSION_CALIBRATED == 0U) race_fail(RACE_ERROR_CONFIG);
            else (void)Race_StartQrRoute(&s_race,&current,now);
#endif
        }
    }
 #endif
#if RACE_FULL_MISSION
    if (!(s_mission && (s_mission_stage==M_QR_RETRY_ZERO ||
          (s_mission_stage==M_QR && s_race.state==RACE_RUNNING &&
           s_race.actions[s_race.action_index].kind==RACE_ACTION_SCAN && !s_qr_started))))
        Race_Tick(&s_race,&current,now);
    if (s_mission && was_scan && s_race.state==RACE_RUNNING &&
        s_race.action_index!=previous_index) {
        /* Failed QR view: close old session before moving to next search point. */
        RaceVision_EndScan();
        Mecanum_Stop(s_chassis);
        if (!Vision_CancelQr(Vision_GetDefault())) race_fail(RACE_ERROR_LINK);
        else {
            s_qr_started=0U;
            view_end(now);
            mission_stage(M_QR_RETRY_ZERO,now);
        }
    }
    if (s_mission && s_race.state!=RACE_FAULT && s_race.state!=RACE_ABORTED) {
        poll_mission(&current,now);
    }
#else
    Race_Tick(&s_race, &current, now);
    if (previous_state == RACE_RUNNING && s_race.state == RACE_DONE &&
        RaceTaskPlan_Current(&s_plan) != 0 &&
        RaceTaskPlan_Current(&s_plan)->kind == TASK_ACTION_PICK) {
        if ((RACE_PICK_ENABLE != 0U) && !PickFsm_Start(&s_pick, now)) {
            race_fail(RACE_ERROR_CONFIG);
        }
    }
    if (s_race.state != RACE_FAULT && s_race.state != RACE_ABORTED &&
        (PickFsm_IsActive(&s_pick) || s_pick.state == PICK_RESETTING)) PickFsm_Poll(&s_pick, now);
#if (RACE_PICK_DIRECT_KEY_TEST != 0U)
    if (PickFsm_IsDone(&s_pick)) {
        s_direct_cycle_done = 1U;
        PickFsm_Reset(&s_pick, now);
    }
#endif
    if (PickFsm_IsDone(&s_pick) && RaceTaskPlan_Current(&s_plan) != 0 &&
        RaceTaskPlan_Current(&s_plan)->kind == TASK_ACTION_PICK) {
        (void)RaceTaskPlan_Advance(&s_plan);
        PickFsm_Reset(&s_pick, now);
    }
#endif /* RACE_FULL_MISSION */
    if (s_stalled) race_fail(RACE_ERROR_LOOP_STALL);
    if (s_race.state == RACE_FAULT || s_race.state == RACE_ABORTED) {
        saved_irq = __get_PRIMASK();
        __disable_irq();
        s_active = s_control = s_ring_control = 0U;
        __set_PRIMASK(saved_irq);
        if (!s_outputs_stopped) {
            stop_outputs();
            if (RACE_PICK_ENABLE) Stepper_LockLift();
            PickFsm_Abort(&s_pick);
            RaceVision_EndScan();
            (void)Vision_Cancel(Vision_GetDefault());
            s_outputs_stopped = 1U;
        }
#if RACE_FULL_MISSION
        s_mission=0U; s_route_dirty=0U; s_view=VIEW_FAULT;
#endif
    }
    if (s_race.state == RACE_RUNNING &&
#if RACE_FULL_MISSION
        !(s_mission && s_mission_stage==M_QR_RETRY_ZERO) &&
#endif
        (previous_state != RACE_RUNNING || previous_index != s_race.action_index
#if RACE_FULL_MISSION
         || s_route_dirty
#endif
        )) {
        const RaceAction *action = &s_race.actions[s_race.action_index];
        saved_irq = __get_PRIMASK();
        __disable_irq();
        if (!s_stalled && (action->kind == RACE_ACTION_MOVE || action->kind == RACE_ACTION_TURN)) {
            s_chassis->body_frame = 0U;
#if RACE_FULL_MISSION
            Mecanum_SetSpeedLimit(s_chassis,
                s_race.action_index>=s_race.slow_from?RACE_SEARCH_SPEED_MPS:RACE_MOVE_SPEED_MPS,
                RACE_TURN_SPEED_RADPS);
            Mecanum_SetTolerance(s_chassis,
                0.5f*(s_race.field_leg==FIELD_LOCAL?RACE_LOCAL_POSITION_TOL_M:RACE_POSITION_TOL_M),
                RACE_YAW_TOL_RAD*0.5f);
#endif
            Mecanum_SetPositionMode(s_chassis, s_race.target_x, s_race.target_y, s_race.target_yaw);
        }
        __set_PRIMASK(saved_irq);
#if RACE_FULL_MISSION
        s_route_dirty=0U;
        if (action->kind==RACE_ACTION_SCAN) Mecanum_Stop(s_chassis);
#else
        if (action->kind == RACE_ACTION_SCAN &&
            !RaceVision_BeginScanSession(s_race.scan_session)) {
            race_fail(RACE_ERROR_LINK);
        }
#endif
    }
    saved_irq = __get_PRIMASK();
    __disable_irq();
    if (s_stalled) race_fail(RACE_ERROR_LOOP_STALL);
    s_active = (s_race.state == RACE_RUNNING) || PickFsm_IsActive(&s_pick) ||
               s_ring_control
#if RACE_FULL_MISSION
               || s_mission
#endif
               ;
    s_last_poll = now;
    if (s_race.state != RACE_READY && s_race.state != RACE_RUNNING &&
        s_race.state != RACE_TASK && !PickFsm_IsActive(&s_pick)) {
        if (s_control) stop_outputs();
        s_control = 0U;
    }
    __set_PRIMASK(saved_irq);
    if (!s_active) RaceVision_EndScan();
    RaceUi_Poll(&s_race, now, warmed_up(now));
}

const RaceFsm *AppRace_Status(void)
{
    return &s_race;
}

const RaceTaskPlan *AppRace_TaskPlan(void)
{
    return &s_plan;
}

uint8_t AppRace_StartRingAlign(uint8_t target)
{
    if (s_chassis == NULL || !RaceVision_Healthy() || s_race.state != RACE_READY || s_ring_control ||
        PickFsm_IsActive(&s_pick)) return 0U;
    s_ring_control = AppRingAlign_Start(&s_ring, target, HAL_GetTick());
    return s_ring_control;
}

uint8_t AppRace_LogFinished(void)
{
    if (s_race.state == RACE_FAULT || s_race.state == RACE_ABORTED ||
        s_pick.state == PICK_FAULT || s_pick.state == PICK_ABORTED) return 1U;
    if (PickFsm_IsActive(&s_pick) ||
        AppStepper_IsBusy(STEPPER_AXIS_1) ||
        Servo_IsBusy(SERVO_1) || Servo_IsBusy(SERVO_2) ||
        Servo_IsBusy(SERVO_3)) return 0U;
#if (RACE_PICK_DIRECT_KEY_TEST != 0U)
    /* Boot reset is not a completed test. Wait for the post-test reset. */
    return s_direct_cycle_done && PickFsm_IsReady(&s_pick);
#else
#if RACE_FULL_MISSION
    return s_race.state == RACE_DONE && !s_mission && RaceTaskPlan_Done(&s_plan);
#else
    return s_race.state == RACE_DONE;
#endif
#endif
}
#endif
