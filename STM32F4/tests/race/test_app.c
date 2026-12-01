#include "board.h"
#include "app_race.h"
#include "app_ring_align.h"
#include "app_stepper_openloop.h"
#include "race_config.h"
#include "vision.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

uint8_t OLED_GRAM[128][8];
static Motor_t s_motors[4];
static MecanumChassis_t s_chassis;
static uint32_t s_now, s_frames, s_irq, s_position_calls, s_stops;
#ifndef TEST_FULL_MISSION
static uint32_t s_scans;
#endif
static uint8_t s_key_down, s_imu_ok = 1U, s_bias_ready = 1U;
#ifdef TEST_FULL_MISSION
#include "bsp_servo.h"
#include <math.h>
#include <stdlib.h>
static const char *scenario;
static unsigned arm_commands, holds, lift_stops;
static uint32_t servo_until[SERVO_COUNT], lift_until;
static float servo_angle[SERVO_COUNT];
static unsigned jammed;
#else
static uint8_t s_link_ok = 1U, s_qr;
static VisionContext s_vision;
#endif

uint32_t __get_PRIMASK(void) { return s_irq; }
void __disable_irq(void) { s_irq = 1U; }
void __set_PRIMASK(uint32_t mask) { s_irq = mask; }
uint32_t HAL_GetTick(void) { return s_now; }
int HAL_GPIO_ReadPin(void *port, uint16_t pin) { (void)port; (void)pin; return !s_key_down; }
bool app_imu_ok(void) { return s_imu_ok; }
bool app_imu_bias_ready(void) { return s_bias_ready; }
uint32_t app_imu_frames(void) { return s_frames; }
void Motor_Stop(Motor_t *motor) { motor->output = 0.0f; s_stops++; }
void Mecanum_Stop(MecanumChassis_t *chassis) { chassis->mode = 0U; }
void Mecanum_SetSpeedLimit(MecanumChassis_t *chassis, float linear, float angular)
{ chassis->max_speed = linear; chassis->max_omega = angular; }
void Mecanum_SetTolerance(MecanumChassis_t *chassis, float position, float yaw)
{ chassis->position_tol = position; chassis->theta_tol = yaw; }
void Mecanum_SetPositionMode(MecanumChassis_t *chassis, float x, float y, float yaw)
{
    assert(s_irq == 1U && chassis->body_frame == 0U);
    chassis->x_target = x;
    chassis->y_target = y;
    chassis->theta_target = yaw;
    chassis->mode = 1U;
    s_position_calls++;
}
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode)
{ (void)x; (void)y; (void)chr; (void)size; (void)mode; }
void OLED_WR_Byte(uint8_t value, uint8_t command) { (void)value; (void)command; }
#ifndef TEST_FULL_MISSION
uint8_t RaceVision_Init(void) { return s_link_ok; }
uint8_t RaceVision_Healthy(void) { return s_link_ok; }
uint8_t RaceVision_BeginScan(void) { s_scans++; return s_link_ok; }
uint8_t RaceVision_BeginScanSession(uint32_t session)
{ assert(session != 0U); return RaceVision_BeginScan(); }
uint8_t RaceVision_AckQr(uint32_t session)
{ return session != 0U && s_link_ok; }
uint8_t RaceVision_ScanFailed(void) { return 0U; }
void RaceVision_EndScan(void) { s_qr = 0U; }
uint8_t RaceVision_Poll(char code[RACE_TASK_CODE_SIZE])
{
    if (!s_qr) return 0U;
    s_qr = 0U;
    memcpy(code, "452+321+254+312", RACE_TASK_CODE_SIZE);
    return 1U;
}
VisionContext *Vision_GetDefault(void) { return &s_vision; }
void Vision_SetStop(VisionContext *vision, VisionStop stop, void *user)
{ (void)vision; (void)stop; (void)user; }
uint8_t Vision_RingActive(const VisionContext *vision) { (void)vision; return 0U; }
uint8_t Vision_RingFailed(const VisionContext *vision) { (void)vision; return 0U; }
uint8_t Vision_RingSucceeded(const VisionContext *vision) { (void)vision; return 0U; }
int Vision_StartRingAlign(VisionContext *vision, uint8_t target, uint32_t now)
{ (void)vision; (void)target; (void)now; return 0; }
#endif
void AppRingAlign_Init(AppRingAlign *align, VisionContext *vision,
                       MecanumChassis_t *chassis, const RingAlignConfig *config)
{ (void)align; (void)vision; (void)chassis; (void)config; }
uint8_t AppRingAlign_Start(AppRingAlign *align, uint8_t target, uint32_t now)
{ (void)align; (void)target; (void)now; return 0U; }
void AppRingAlign_Poll(AppRingAlign *align, uint32_t now)
{ (void)align; (void)now; }
void AppRingAlign_Cancel(AppRingAlign *align) { (void)align; }
uint8_t AppRingAlign_IsActive(const AppRingAlign *align)
{ (void)align; return 0U; }
uint8_t AppRingAlign_Succeeded(const AppRingAlign *align)
{ (void)align; return 0U; }
uint8_t AppRingAlign_Failed(const AppRingAlign *align)
{ (void)align; return 0U; }
void Stepper_LockLift(void) { AppStepper_Stop(STEPPER_AXIS_1); }
#ifndef TEST_FULL_MISSION
int Vision_Cancel(VisionContext *vision) { (void)vision; return 0; }
void Servo_HoldAll(void) {}
void Servo_Init(void) {}
void Servo_SetAngle(uint8_t id, float angle) { (void)id; (void)angle; }
void Servo_SetAngleRelativeLong(uint8_t id, float angle) { (void)id; (void)angle; }
void Servo_SetProfile(uint8_t id, float speed, float accel)
{ (void)id; (void)speed; (void)accel; }
void Servo_SetSpeedLimit(float speed) { (void)speed; }
void Servo_SetAccel(float accel) { (void)accel; }
void Servo_Disable(uint8_t id) { (void)id; }
void Servo_Poll(void) {}
uint8_t Servo_IsBusy(uint8_t id) { (void)id; return 0U; }
void AppStepper_Init(void) {}
HAL_StatusTypeDef AppStepper_MoveSteps(StepperAxis_t axis, int32_t steps, uint32_t frequency)
{ (void)axis; (void)steps; (void)frequency; return 0; }
HAL_StatusTypeDef AppStepper_MoveStepsProfile(StepperAxis_t axis, int32_t steps,
                                              uint32_t frequency, float accel)
{ (void)axis; (void)steps; (void)frequency; (void)accel; return 0; }
void AppStepper_Poll(void) {}
void AppStepper_Stop(StepperAxis_t axis) { (void)axis; }
void AppStepper_SetBrakeMode(StepperAxis_t axis, uint8_t trap_brake)
{ (void)axis; (void)trap_brake; }
uint8_t AppStepper_IsBusy(StepperAxis_t axis) { (void)axis; return 0U; }
uint32_t AppStepper_GetRemainingSteps(StepperAxis_t axis)
{ (void)axis; return 0U; }

#else
static Nav_t nav;
Nav_t *MecanumChassis_GetNav(void) { return &nav; }
UART_HandleTypeDef huart3 = {USART3};
static uint8_t *rx_byte;
int HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{
    assert(uart == &huart3 && len == 1);
    rx_byte = data;
    return HAL_OK;
}
int HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len)
{
    assert(uart == &huart3);
    printf("TX %.*s", (int)len, (char *)data);
    if (data[len-1] != '\n') putchar('\n');
    return HAL_OK;
}
static int active_until(uint32_t end) { return (int32_t)(end-s_now)>0; }
void Servo_Init(void) { for (unsigned i=0;i<SERVO_COUNT;i++) servo_until[i]=s_now; }
void Servo_Disable(uint8_t id) { servo_until[id]=s_now; }
void Servo_Poll(void) {}
void Servo_HoldAll(void)
{
    holds++;
    for (unsigned i=0;i<SERVO_COUNT;i++) servo_until[i]=s_now;
}
void Servo_SetAngle(uint8_t id, float angle)
{
    arm_commands++;
    assert(!holds && id<SERVO_COUNT);
    servo_angle[id]=angle;
    servo_until[id]=s_now+60U;
    if ((!strcmp(scenario,"holder") && id==SERVO_2 && angle==180.0f) ||
        (!strcmp(scenario,"tray") && id==SERVO_3 && angle==90.0f) ||
        (!strcmp(scenario,"grip") && id==SERVO_1 && angle==140.0f)) jammed=id+1U;
}
float Servo_GetAngle(uint8_t id) { return servo_angle[id]; }
void Servo_SetAngleRelativeLong(uint8_t id,float delta) { Servo_SetAngle(id,servo_angle[id]+delta); }
void Servo_SetProfile(uint8_t id,float speed,float accel) { (void)id;(void)speed;(void)accel; }
uint8_t Servo_IsBusy(uint8_t id) { return !holds && (active_until(servo_until[id]) || jammed==id+1U); }
void AppStepper_Init(void) { lift_until=s_now; }
void AppStepper_Poll(void) {}
void AppStepper_Stop(StepperAxis_t axis) { (void)axis; lift_until=s_now; lift_stops++; }
void AppStepper_SetBrakeMode(StepperAxis_t axis,uint8_t brake) { (void)axis;(void)brake; }
uint32_t AppStepper_GetRemainingSteps(StepperAxis_t axis)
{
    (void)axis;
    if (!strcmp(scenario,"no_progress") && arm_commands && !holds) return 10U;
    return active_until(lift_until) ? (lift_until-s_now)*5U : 0U;
}
uint8_t AppStepper_IsBusy(StepperAxis_t axis) { return AppStepper_GetRemainingSteps(axis)!=0U; }
HAL_StatusTypeDef AppStepper_MoveStepsProfile(StepperAxis_t axis,int32_t steps,uint32_t hz,float accel)
{
    (void)axis; (void)hz; (void)accel;
    assert(!holds);
    arm_commands++;
    if (!strcmp(scenario,"lift") && steps) return HAL_ERROR;
    lift_until=s_now+40U;
    return HAL_OK;
}
#endif

#ifndef TEST_FULL_MISSION
static void tick(uint32_t duration)
{
    while (duration--) {
        s_now++;
        if (s_imu_ok) s_frames++;
        (void)AppRace_ControlTick();
        AppRace_Poll();
    }
}

static void init(uint8_t held)
{
    memset(&s_chassis, 0, sizeof(s_chassis));
    s_chassis.motor_lf = &s_motors[0];
    s_chassis.motor_rf = &s_motors[1];
    s_chassis.motor_lb = &s_motors[2];
    s_chassis.motor_rb = &s_motors[3];
    s_chassis.body_frame = 1U;
    s_key_down = held;
    s_now = s_frames = s_irq = s_position_calls = s_scans = 0U;
    s_bias_ready = s_imu_ok = s_link_ok = 1U;
    AppRace_Init(&s_chassis);
}

static void click(void)
{
    s_key_down = 1U;
    tick(40U);
    s_key_down = 0U;
    tick(40U);
}

static void start(void)
{
    init(0U);
    tick(RACE_WARMUP_MS + 1U);
    click();
    assert(AppRace_Status()->state == RACE_RUNNING && AppRace_Status()->zone == 1U);
}

int main(void)
{
    uint32_t calls, stops;
    init(1U);
    tick(RACE_WARMUP_MS + 1U);
    s_key_down = 0U;
    tick(40U);
    assert(AppRace_Status()->state == RACE_READY && s_position_calls == 0U);
    s_key_down = 1U;
    tick(750U);
    assert(AppRace_Status()->state == RACE_READY && s_position_calls == 0U);
    s_key_down = 0U;
    tick(40U);
    assert(AppRace_Status()->zone == 2U);
    assert(AppRace_Status()->state == RACE_RUNNING && s_position_calls == 1U);
    tick(50U);
    assert(s_position_calls == 1U);
    click();
    assert(AppRace_Status()->state == RACE_ABORTED && !AppRace_ControlTick());
    click();
    assert(AppRace_Status()->state == RACE_ABORTED);
    init(0U);
    tick(40U);
    click();
    assert(AppRace_Status()->state == RACE_READY);
    s_bias_ready = 0U;
    tick(RACE_WARMUP_MS);
    click();
    assert(AppRace_Status()->state == RACE_READY);
    start();
    calls = s_position_calls;
    stops = s_stops;
    s_motors[0].output = 100.0f;
    s_now += RACE_IMU_STALE_MS;
    assert(!AppRace_ControlTick());
    assert(s_stops == stops + 4U && s_motors[0].output == 0.0f);
    AppRace_Poll();
    assert(AppRace_Status()->error == RACE_ERROR_LOOP_STALL && s_position_calls == calls);
    start();
    s_imu_ok = 0U;
    tick(1U);
    assert(AppRace_Status()->error == RACE_ERROR_IMU && !AppRace_ControlTick());
    start();
    s_link_ok = 0U;
    tick(1U);
    assert(AppRace_Status()->error == RACE_ERROR_LINK && !AppRace_ControlTick());
    start();
    while (AppRace_Status()->action_index < 4U) {
        uint8_t index = AppRace_Status()->action_index;
        const RaceFsm *race = AppRace_Status();
        s_chassis.x_pos = race->target_x;
        s_chassis.y_pos = race->target_y;
        s_chassis.theta_pos = race->target_yaw;
        tick(race->actions[index].hold_ms + 2U);
        assert(AppRace_Status()->action_index == index + 1U);
    }
    /* Complete the scan action before exercising the material route. */
    {
        const RaceFsm *race = AppRace_Status();
        s_chassis.x_pos = race->target_x;
        s_chassis.y_pos = race->target_y;
        s_chassis.theta_pos = race->target_yaw;
        s_qr = 1U;
        tick(1U);
        assert(AppRace_Status()->action_index == 5U);
    }
    while (AppRace_Status()->action_index < 7U) {
        uint8_t index = AppRace_Status()->action_index;
        const RaceFsm *race = AppRace_Status();
        s_chassis.x_pos = race->target_x;
        s_chassis.y_pos = race->target_y;
        s_chassis.theta_pos = race->target_yaw;
        tick(race->actions[index].hold_ms + 2U);
        assert(AppRace_Status()->action_index == index + 1U);
    }
    {
        const RaceFsm *race = AppRace_Status();
        s_chassis.x_pos = race->target_x;
        s_chassis.y_pos = race->target_y;
        s_chassis.theta_pos = race->target_yaw;
        tick(race->actions[7].hold_ms + 2U);
    }
    assert(s_scans == 1U && s_position_calls == 5U && s_chassis.mode == 0U);
    assert(AppRace_Status()->state == RACE_DONE && !AppRace_ControlTick());
    assert(strcmp(AppRace_Status()->task_code, "452+321+254+312") == 0);
    puts("PASS: boot-held/warmup keys, zone select, one-shot start/abort, PID transition ownership, stall/IMU/link stops, scan completion");
    return 0;
}

#endif

#ifdef TEST_FULL_MISSION
/* Drive the real foreground entry point and the UART ISR queue. The Python
 * peer runs the deployment camera code and supplies only sensor observations. */
static void exchange(unsigned elapsed)
{
    char line[256];
    VisionContext *v=Vision_GetDefault();
    while (v->tx_active) Vision_TxCpltCallback(&huart3);
    printf("TICK %u %u %u %u %u %u\n",elapsed,AppRace_Status()->state,
           AppRace_TaskPlan()->index,s_position_calls,arm_commands,
           AppStepper_IsBusy(STEPPER_AXIS_1));
    fflush(stdout);
    while (fgets(line,sizeof(line),stdin)) {
        if (!strcmp(line,"END\n")) return;
        assert(line[0]=='@');
        for (char *c=line;*c;c++) { *rx_byte=(uint8_t)*c; Vision_RxCpltCallback(&huart3); }
    }
    abort();
}

int main(int argc,char **argv)
{
    unsigned elapsed, final_time=0, position_end=0, arm_end=0, last_index=0;
    unsigned picks_end=0, places_end=0, index_end=0;
    const RaceFsm *race;
    assert(argc==2);
    scenario=argv[1];
    unsigned release=!strcmp(scenario,"zone2") ? 19000U : 18300U;
    s_chassis.motor_lf=&s_motors[0]; s_chassis.motor_rf=&s_motors[1];
    s_chassis.motor_lb=&s_motors[2]; s_chassis.motor_rb=&s_motors[3];
    s_now=UINT32_MAX-18500U;
    AppRace_Init(&s_chassis);
    race=AppRace_Status();
    /* Project a rotating square close to the right wall. Its starting
     * footprint fits and its future corner crosses the margin. */
    RaceFsm guard;
    Race_Init(&guard);
    guard.field_mode=1U;
    RaceFeedback edge={.x=0.088f, .y=-1.05f, .imu_valid=1U};
    assert(Race_FieldPoseSafe(&guard,&edge));
    edge.omega=0.5f;
    assert(!Race_FieldPoseSafe(&guard,&edge));
    for (elapsed=0;elapsed<600000U;elapsed+=20U) {
        s_now+=20U; s_frames++;
        s_key_down=(elapsed>=18200U && elapsed<release) ||
                   (final_time && elapsed-final_time>=200U && elapsed-final_time<320U);
        if (s_chassis.mode) {
            s_chassis.x_pos=s_chassis.x_target; s_chassis.y_pos=s_chassis.y_target;
            s_chassis.theta_pos=s_chassis.theta_target;
        }
        if (s_position_calls && !strcmp(scenario,"slip")) nav.slipping=1;
        if (s_position_calls && !strcmp(scenario,"boundary")) s_chassis.vx_actual=2.0f;
        exchange(elapsed);
        (void)AppRace_ControlTick();
        AppRace_Poll();
        unsigned index=AppRace_TaskPlan()->index;
        if (index!=last_index) {
            assert(index==last_index+1U);
            const TaskAction *a=&AppRace_TaskPlan()->actions[last_index];
            printf("EVENT %u %u %u %u %u %u %u %u %u\n",elapsed,last_index,a->kind,
                   a->batch,a->item,a->color,a->position,race->picks,race->places);
            last_index=index;
        }
        if (!strcmp(scenario,"no_peer") && elapsed>=20500U) {
            assert(race->state==RACE_READY && !s_position_calls && !arm_commands);
            final_time=elapsed; break;
        }
        if (!final_time && (race->state==RACE_FAULT || AppRace_LogFinished())) {
            final_time=elapsed; position_end=s_position_calls; arm_end=arm_commands;
            picks_end=race->picks; places_end=race->places; index_end=index;
            if (race->state==RACE_FAULT) assert(holds && lift_stops && !AppRace_ControlTick());
        }
        if (final_time) {
            assert(position_end==s_position_calls && arm_end==arm_commands && index==index_end);
            assert(picks_end==race->picks && places_end==race->places);
            if (elapsed-final_time>=1500U) break;
        }
    }
    printf("RESULT %u %u %u %u %u %u %u %u\n",race->state,race->error,last_index,
           race->picks,race->places,race->zone,(unsigned)race->degraded_placements,final_time);
    return final_time ? 0 : 1;
}
#endif
