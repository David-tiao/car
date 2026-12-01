#include "race_fsm.h"
#include "race_config.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float wrap_yaw(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

static uint8_t valid_feedback(const RaceFeedback *feedback)
{
    return feedback != NULL && feedback->imu_valid &&
           isfinite(feedback->x) && isfinite(feedback->y) && isfinite(feedback->yaw) &&
           isfinite(feedback->vx) && isfinite(feedback->vy) && isfinite(feedback->omega);
}

static uint8_t still(const RaceFeedback *feedback)
{
    return hypotf(feedback->vx, feedback->vy) < RACE_STILL_SPEED_MPS &&
           fabsf(feedback->omega) < RACE_STILL_OMEGA_RADPS;
}

static void enter_action(RaceFsm *race, uint32_t now)
{
    const RaceAction *action;
    float cosine, sine;
    race->holding = 0U;
    race->entered_ms = now;
    if (race->action_index >= race->action_count) {
        race->state = RACE_DONE;
        return;
    }
    action = &race->actions[race->action_index];
    if (action->kind == RACE_ACTION_MOVE || action->kind == RACE_ACTION_TURN) {
        cosine = cosf(race->origin_yaw);
        sine = sinf(race->origin_yaw);
        race->target_x = race->origin_x + cosine * action->x - sine * action->y;
        race->target_y = race->origin_y + sine * action->x + cosine * action->y;
        race->target_yaw = wrap_yaw(race->origin_yaw + action->yaw);
    }
    if (action->kind == RACE_ACTION_SCAN) {
        race->scan_session++;
        if (race->scan_session == 0U) race->scan_session = 1U;
        race->qr_valid = 0U;
    }
}

void Race_Init(RaceFsm *race)
{
    memset(race, 0, sizeof(*race));
    race->zone = RACE_DEFAULT_START_ZONE;
    race->state = RACE_READY;
}

uint8_t Race_SelectZone(RaceFsm *race, uint8_t zone)
{
    if (race->state != RACE_READY || zone < 1U || zone > 2U) return 0U;
    race->zone = zone;
    return 1U;
}

void Race_Fail(RaceFsm *race, RaceError error)
{
    if (race->state == RACE_FAULT || race->state == RACE_ABORTED) return;
    race->error = error;
    race->state = RACE_FAULT;
}

void Race_Abort(RaceFsm *race)
{
    race->state = RACE_ABORTED;
}

uint8_t Race_RunActions(RaceFsm *race, const RaceAction *actions, uint8_t count,
                       const RaceFeedback *feedback, uint32_t now)
{
    uint8_t index;
    if (race->state != RACE_READY) return 0U;
    if (!valid_feedback(feedback)) {
        Race_Fail(race, RACE_ERROR_IMU);
        return 0U;
    }
    if (!still(feedback)) return 0U;
    if (actions == NULL || count == 0U || count > RACE_MAX_ACTIONS) {
        Race_Fail(race, RACE_ERROR_CONFIG);
        return 0U;
    }
    for (index = 0U; index < count; index++) {
        const RaceAction *action = &actions[index];
        if ((unsigned)action->kind > (unsigned)RACE_ACTION_SCAN ||
            action->timeout_ms == 0U || action->timeout_ms >= 0x80000000U ||
            action->hold_ms >= action->timeout_ms ||
            !isfinite(action->x) || !isfinite(action->y) || !isfinite(action->yaw)) {
            Race_Fail(race, RACE_ERROR_CONFIG);
            return 0U;
        }
    }
    memcpy(race->actions, actions, count * sizeof(*actions));
    race->action_count = count;
    race->action_index = 0U;
    race->origin_x = feedback->x;
    race->origin_y = feedback->y;
    race->origin_yaw = feedback->yaw;
    race->target_x = feedback->x;
    race->target_y = feedback->y;
    race->target_yaw = feedback->yaw;
    race->task_code[0] = '\0';
    race->qr_valid = 0U;
    race->field_mode = 0U;
    race->error = RACE_ERROR_NONE;
    race->state = RACE_RUNNING;
    enter_action(race, now);
    return 1U;
}

uint8_t Race_StartQrRoute(RaceFsm *race, const RaceFeedback *feedback, uint32_t now)
{
    RaceAction actions[8];
    float along, inward, heading, cosine, sine;
    float local_x, local_y;
    if (race->zone < 1U || race->zone > 2U) return 0U;
    along = RACE_QR_FROM_BOTTOM_M - ((race->zone == 1U) ?
            RACE_FIELD_SIZE_M - RACE_START_CENTER_M : RACE_START_CENTER_M);
    inward = RACE_CENTER_FROM_WALL_M - RACE_START_CENTER_M;
    heading = race->zone == 1U ? RACE_ZONE1_HEADING_RAD : RACE_ZONE2_HEADING_RAD;
    cosine = cosf(heading);
    sine = sinf(heading);
    actions[0] = (RaceAction){RACE_ACTION_MOVE, sine * inward, cosine * inward, 0.0f,
                             RACE_MOVE_TIMEOUT_MS, RACE_ARRIVAL_HOLD_MS};
    actions[1] = (RaceAction){RACE_ACTION_MOVE, cosine * along + sine * inward,
                             -sine * along + cosine * inward, 0.0f,
                             RACE_MOVE_TIMEOUT_MS, RACE_ARRIVAL_HOLD_MS};
    actions[2] = actions[1];
    actions[2].kind = RACE_ACTION_TURN;
    actions[2].yaw = -heading;
    actions[3] = (RaceAction){RACE_ACTION_SETTLE, 0.0f, 0.0f, 0.0f, 3000U, RACE_SETTLE_MS};
    actions[4] = (RaceAction){RACE_ACTION_SCAN, 0.0f, 0.0f, 0.0f, RACE_SCAN_TIMEOUT_MS, 0U};
    local_x = cosine * (RACE_MATERIAL_APPROACH_X_M -
                        ((race->zone == 1U) ? RACE_FIELD_SIZE_M - RACE_START_CENTER_M : RACE_START_CENTER_M)) +
              sine * RACE_MATERIAL_CORRIDOR_Y_M;
    local_y = -sine * (RACE_MATERIAL_APPROACH_X_M -
                       ((race->zone == 1U) ? RACE_FIELD_SIZE_M - RACE_START_CENTER_M : RACE_START_CENTER_M)) +
              cosine * RACE_MATERIAL_CORRIDOR_Y_M;
    actions[5] = (RaceAction){RACE_ACTION_MOVE, local_x, local_y, 0.0f,
                              RACE_MATERIAL_TIMEOUT_MS, RACE_ARRIVAL_HOLD_MS};
    local_x = cosine * (RACE_MATERIAL_APPROACH_X_M -
                        ((race->zone == 1U) ? RACE_FIELD_SIZE_M - RACE_START_CENTER_M : RACE_START_CENTER_M)) +
              sine * RACE_MATERIAL_CENTER_Y_M;
    local_y = -sine * (RACE_MATERIAL_APPROACH_X_M -
                       ((race->zone == 1U) ? RACE_FIELD_SIZE_M - RACE_START_CENTER_M : RACE_START_CENTER_M)) +
              cosine * RACE_MATERIAL_CENTER_Y_M;
    actions[6] = (RaceAction){RACE_ACTION_MOVE, local_x, local_y, -heading,
                              RACE_MATERIAL_TIMEOUT_MS, RACE_ARRIVAL_HOLD_MS};
    actions[7] = (RaceAction){RACE_ACTION_SETTLE, 0.0f, 0.0f, 0.0f, 3000U, RACE_SETTLE_MS};
    return Race_RunActions(race, actions, 8U, feedback, now);
}

/* Fixed perimeter, no central-cross navigation. The footprint guard
 * uses odometry and an axis-aligned enclosing rectangle at each heading.
 * It cannot detect unmeasured wheel slip; measured margins are mandatory. */
typedef struct { float x, y, yaw; } FieldPose;
typedef struct { RaceAction a[RACE_MAX_ACTIONS]; uint8_t n, slow_from; } FieldRoute;

static float start_heading(const RaceFsm *race)
{
    return race->zone == 1U ? RACE_ZONE1_HEADING_RAD : RACE_ZONE2_HEADING_RAD;
}

static FieldPose field_start(const RaceFsm *race)
{
    return (FieldPose){race->zone == 1U ? RACE_ZONE1_START_X_M : RACE_ZONE2_START_X_M,
        race->zone == 1U ? RACE_ZONE1_START_Y_M : RACE_ZONE2_START_Y_M,
        start_heading(race)};
}

static FieldPose field_pose(const RaceFsm *race, const RaceFeedback *f)
{
    FieldPose p = field_start(race);
    float angle = p.yaw - race->origin_yaw;
    float dx = f->x - race->origin_x, dy = f->y - race->origin_y;
    p.x += cosf(angle)*dx - sinf(angle)*dy;
    p.y += sinf(angle)*dx + cosf(angle)*dy;
    p.yaw = wrap_yaw(f->yaw + angle);
    return p;
}

static uint8_t overlaps(float x, float y, float hx, float hy,
                        float x0, float y0, float x1, float y1)
{
    return x+hx > x0 && x-hx < x1 && y+hy > y0 && y-hy < y1;
}

static uint8_t footprint(FieldPose p, uint8_t zone, RaceFieldLeg leg, uint8_t home)
{
    float hx, hy, c, a, cx, cy, ox, oy;
    float size = RACE_FIELD_SIZE_M;
    if (!(RACE_BODY_FRONT_M > 0.0f && RACE_BODY_REAR_M > 0.0f &&
          RACE_BODY_LEFT_M > 0.0f && RACE_BODY_RIGHT_M > 0.0f &&
          RACE_BODY_LENGTH_M > 0.0f && RACE_BODY_WIDTH_M > 0.0f &&
          RACE_BODY_LENGTH_M <= 0.300f && RACE_BODY_WIDTH_M <= 0.300f &&
          RACE_FIELD_MARGIN_M >= 0.0f) ||
        !isfinite(p.x) || !isfinite(p.y) || !isfinite(p.yaw)) return 0U;
    /* Convert the offset geometric centre to field coordinates before
     * enclosing the rotated rectangle. The reference can be asymmetric. */
    c = cosf(p.yaw); a = sinf(p.yaw);
    ox = (RACE_BODY_FRONT_M - RACE_BODY_REAR_M)*0.5f;
    oy = (RACE_BODY_LEFT_M - RACE_BODY_RIGHT_M)*0.5f;
    cx = p.x+c*ox-a*oy;
    cy = p.y+a*ox+c*oy;
    p.x=cx; p.y=cy;
    c=fabsf(c); a=fabsf(a);
    hx = (c*RACE_BODY_LENGTH_M + a*RACE_BODY_WIDTH_M)*0.5f + RACE_FIELD_MARGIN_M;
    hy = (a*RACE_BODY_LENGTH_M + c*RACE_BODY_WIDTH_M)*0.5f + RACE_FIELD_MARGIN_M;
    if (p.x-hx < 0 || p.y-hy < 0 || p.x+hx > size || p.y+hy > size)
        return 0U;
    if (home) {
        return p.x-hx >= size-0.300f &&
            (zone == 1U ? p.y-hy >= size-0.300f : p.y+hy <= 0.300f);
    }
    /* All central cross/tiles excluded, including the school's obstacles. */
    if (overlaps(p.x,p.y,hx,hy,0.550f,0.550f,1.850f,1.850f) ||
        overlaps(p.x,p.y,hx,hy,0.0f,0.910f,0.150f,1.490f) ||
        overlaps(p.x,p.y,hx,hy,0.910f,0.0f,1.490f,0.150f) ||
        overlaps(p.x,p.y,hx,hy,0.950f,2.250f,1.450f,2.400f))
        return 0U;
    if (overlaps(p.x,p.y,hx,hy,2.100f,2.100f,2.400f,2.400f) &&
        !(zone == 1U && (leg == FIELD_START_QR || leg == FIELD_STORE_HOME))) return 0U;
    if (overlaps(p.x,p.y,hx,hy,2.100f,0.0f,2.400f,0.300f) &&
        !(zone == 2U && (leg == FIELD_START_QR || leg == FIELD_STORE_HOME))) return 0U;
    return 1U;
}

uint8_t Race_FieldAtHome(const RaceFsm *race, const RaceFeedback *feedback)
{
    return race != NULL && race->field_mode && valid_feedback(feedback) && still(feedback) &&
        footprint(field_pose(race, feedback), race->zone, FIELD_STORE_HOME, 1U);
}

static uint8_t field_segment_safe(FieldPose from, FieldPose to, uint8_t zone, RaceFieldLeg leg)
{
    float da = wrap_yaw(to.yaw-from.yaw);
    float distance = hypotf(to.x-from.x,to.y-from.y);
    unsigned n, i;
    if (!isfinite(distance) || !isfinite(da) || distance > 4.0f) return 0U;
    n = (unsigned)ceilf(distance/0.010f + fabsf(da)/0.035f)+1U;
    for (i = 0; i <= n; ++i) {
        float t = (float)i/(float)n;
        FieldPose p = {from.x+t*(to.x-from.x), from.y+t*(to.y-from.y),
                       from.yaw+t*da};
        if (!footprint(p,zone,leg,0U)) return 0U;
    }
    return 1U;
}

uint8_t Race_FieldPoseSafe(const RaceFsm *race, const RaceFeedback *f)
{
    FieldPose p, projected;
    float co, si;
    /* Preview one foreground watchdog window at measured body velocity.
     * Measured braking distance and real slip remain calibration inputs. */
    const float seconds = RACE_IMU_STALE_MS * 0.001f;
    if (!race || !race->field_mode || !valid_feedback(f)) return 0U;
    p = field_pose(race, f);
    co = cosf(p.yaw); si = sinf(p.yaw);
    projected.x = p.x + seconds*(co*f->vx-si*f->vy);
    projected.y = p.y + seconds*(si*f->vx+co*f->vy);
    projected.yaw = p.yaw + seconds*f->omega;
    return field_segment_safe(p, projected, race->zone, (RaceFieldLeg)race->field_leg);
}

static FieldPose dock(RaceFieldStation station)
{
    float l=RACE_FIELD_LANE_M, h=RACE_FIELD_SIZE_M-l;
    switch (station) {
    case FIELD_STATION_QR: return (FieldPose){h,1.2f,RACE_FIELD_QR_YAW_RAD};
    case FIELD_STATION_RAW: return (FieldPose){1.2f,h,RACE_FIELD_RAW_YAW_RAD};
    case FIELD_STATION_ROUGH: return (FieldPose){1.2f,l,RACE_FIELD_ROUGH_YAW_RAD};
    default: return (FieldPose){l,1.2f,RACE_FIELD_STORE_YAW_RAD};
    }
}

static uint8_t field_append(FieldRoute *r, const RaceFsm *race, RaceFieldLeg leg,
                            FieldPose *from, FieldPose to, RaceActionKind kind)
{
    FieldPose start=field_start(race);
    float c=cosf(start.yaw), a=sinf(start.yaw);
    float x=to.x-start.x, y=to.y-start.y;
    if (r->n >= RACE_MAX_ACTIONS || !field_segment_safe(*from,to,race->zone,leg)) return 0U;
    r->a[r->n++] = (RaceAction){kind, c*x+a*y, -a*x+c*y,
        wrap_yaw(to.yaw-start.yaw), RACE_MOVE_TIMEOUT_MS, RACE_ARRIVAL_HOLD_MS};
    *from=to;
    return 1U;
}

static uint8_t field_move(FieldRoute *r,const RaceFsm *race,RaceFieldLeg leg,
                          FieldPose *p,float x,float y)
{
    return field_append(r,race,leg,p,(FieldPose){x,y,p->yaw},RACE_ACTION_MOVE);
}
static uint8_t field_turn(FieldRoute *r,const RaceFsm *race,RaceFieldLeg leg,
                          FieldPose *p,float yaw)
{
    if (fabsf(wrap_yaw(yaw-p->yaw)) < 0.0001f) return 1U;
    return field_append(r,race,leg,p,(FieldPose){p->x,p->y,yaw},RACE_ACTION_TURN);
}
static uint8_t field_dock(FieldRoute *r,const RaceFsm *race,RaceFieldLeg leg,
                          FieldPose *p,RaceFieldStation station)
{
    FieldPose d=dock(station);
    return field_move(r,race,leg,p,d.x,d.y) && field_turn(r,race,leg,p,d.yaw);
}
/* Only the final short approach uses search speed. Longer perimeter legs
 * keep the existing position-loop braking profile and cruise limit. */
static uint8_t field_arrive(FieldRoute *r,const RaceFsm *race,RaceFieldLeg leg,
                            FieldPose *p,RaceFieldStation station)
{
    FieldPose d=dock(station);
    float dx=d.x-p->x,dy=d.y-p->y,len=hypotf(dx,dy);
    if (len>RACE_DOCK_DECEL_DIST_M) {
        float k=RACE_DOCK_DECEL_DIST_M/len;
        if (!field_move(r,race,leg,p,d.x-k*dx,d.y-k*dy)) return 0U;
    }
    r->slow_from=r->n;
    return field_dock(r,race,leg,p,station);
}
static uint8_t field_scan(FieldRoute *r)
{
    if (r->n >= RACE_MAX_ACTIONS) return 0U;
    r->a[r->n++] = (RaceAction){RACE_ACTION_SCAN,0,0,0,RACE_QR_SEARCH_DWELL_MS,0};
    return 1U;
}

uint8_t Race_StartFieldQr(RaceFsm *race,const RaceFeedback *f,uint32_t now)
{
    FieldRoute r={0}; FieldPose p, q;
    float l=RACE_FIELD_LANE_M, h=RACE_FIELD_SIZE_M-l;
    float b=RACE_FIELD_SIZE_M-RACE_FIELD_BYPASS_M;
    float y;
    uint8_t slow;
    if (race == NULL || race->state != RACE_READY || !valid_feedback(f) || !still(f)) return 0U;
    p=field_start(race); y=race->zone == 1U ? b : RACE_FIELD_BYPASS_M;
    if (!footprint(p,race->zone,FIELD_START_QR,1U)) goto invalid;
    q=dock(FIELD_STATION_QR);
    /* Exit selected blue zone via its inner edge, then the right lane.
     * Do not turn while constrained by the blue/yellow corner. */
    if (!field_move(&r,race,FIELD_START_QR,&p,b,p.y) ||
        !field_move(&r,race,FIELD_START_QR,&p,b,y) ||
        !field_move(&r,race,FIELD_START_QR,&p,h,y) ||
        !field_arrive(&r,race,FIELD_START_QR,&p,FIELD_STATION_QR)) goto invalid;
    slow=r.slow_from;
    if (!field_scan(&r) ||
        !field_move(&r,race,FIELD_START_QR,&p,q.x,q.y+RACE_QR_SEARCH_OFFSET_M) ||
        !field_scan(&r) ||
        !field_move(&r,race,FIELD_START_QR,&p,q.x,q.y-RACE_QR_SEARCH_OFFSET_M) ||
        !field_scan(&r)) goto invalid;
    if (!Race_RunActions(race,r.a,r.n,f,now)) return 0U;
    race->field_mode=1U; race->field_leg=FIELD_START_QR; race->slow_from=slow;
    return 1U;
invalid:
    Race_Fail(race,RACE_ERROR_BOUNDARY);
    return 0U;
}

static uint8_t field_begin(RaceFsm *race,FieldRoute *r,RaceFieldLeg leg,uint32_t now)
{
    if (!r->n || r->n > RACE_MAX_ACTIONS) return 0U;
    memcpy(race->actions,r->a,r->n*sizeof(RaceAction));
    race->action_count=r->n; race->action_index=0U; race->field_leg=(uint8_t)leg;
    race->slow_from=leg==FIELD_LOCAL?0U:r->slow_from;
    race->state=RACE_RUNNING;
    enter_action(race,now);
    return 1U;
}

uint8_t Race_StartFieldLeg(RaceFsm *race,RaceFieldLeg leg,const RaceFeedback *f,uint32_t now)
{
    FieldRoute r={0}; FieldPose p, home;
    float l=RACE_FIELD_LANE_M,h=RACE_FIELD_SIZE_M-l;
    float b=RACE_FIELD_SIZE_M-RACE_FIELD_BYPASS_M;
    RaceFieldStation origin, goal;
    if (race == NULL || !race->field_mode ||
        (race->state!=RACE_TASK && race->state!=RACE_DONE) ||
        !valid_feedback(f) || !still(f)) return 0U;
    p=field_pose(race,f);
    switch (leg) {
    case FIELD_QR_RAW: origin=FIELD_STATION_QR; goal=FIELD_STATION_RAW; break;
    case FIELD_RAW_ROUGH: origin=FIELD_STATION_RAW; goal=FIELD_STATION_ROUGH; break;
    case FIELD_ROUGH_STORE: origin=FIELD_STATION_ROUGH; goal=FIELD_STATION_STORE; break;
    case FIELD_STORE_RAW: origin=FIELD_STATION_STORE; goal=FIELD_STATION_RAW; break;
    case FIELD_STORE_HOME: origin=FIELD_STATION_STORE; goal=FIELD_STATION_STORE; break;
    default: return 0U;
    }
    /* First rejoin the station anchor after visual correction. */
    if (!field_dock(&r,race,leg,&p,origin) ||
        !field_turn(&r,race,leg,&p,RACE_FIELD_CRUISE_YAW_RAD)) goto invalid;
    switch (leg) {
    case FIELD_QR_RAW:
        if (!field_move(&r,race,leg,&p,h,b) ||
            !field_move(&r,race,leg,&p,b,b) ||
            !field_move(&r,race,leg,&p,b,h)) goto invalid;
        break;
    case FIELD_RAW_ROUGH:
        if (!field_move(&r,race,leg,&p,l,h) ||
            !field_move(&r,race,leg,&p,l,l)) goto invalid;
        break;
    case FIELD_ROUGH_STORE:
        if (!field_move(&r,race,leg,&p,l,l)) goto invalid;
        break;
    case FIELD_STORE_RAW:
        if (!field_move(&r,race,leg,&p,l,h)) goto invalid;
        break;
    case FIELD_STORE_HOME:
        home=field_start(race);
        if (!field_move(&r,race,leg,&p,l,race->zone==1U?h:l) ||
            !field_move(&r,race,leg,&p,b,race->zone==1U?h:l) ||
            !field_turn(&r,race,leg,&p,home.yaw) ||
            !field_move(&r,race,leg,&p,b,home.y)) goto invalid;
        r.slow_from=r.n;
        if (!field_move(&r,race,leg,&p,home.x,home.y) ||
            !footprint(home,race->zone,leg,1U)) goto invalid;
        return field_begin(race,&r,leg,now);
    default: goto invalid;
    }
    if (!field_arrive(&r,race,leg,&p,goal)) goto invalid;
    return field_begin(race,&r,leg,now);
invalid:
    Race_Fail(race,RACE_ERROR_BOUNDARY);
    return 0U;
}

/* Pure route preflight, foreground only; static scratch avoids nesting a
 * second RaceFsm on the small embedded stack. No motors or UART called. */
static RaceFeedback nominal_feedback(const RaceFsm *race,FieldPose p)
{
    RaceFeedback f={0};
    FieldPose start=field_start(race);
    float a=race->origin_yaw-start.yaw;
    float dx=p.x-start.x,dy=p.y-start.y;
    f.x=race->origin_x+cosf(a)*dx-sinf(a)*dy;
    f.y=race->origin_y+sinf(a)*dx+cosf(a)*dy;
    f.yaw=wrap_yaw(p.yaw+a);
    f.imu_valid=1U;
    return f;
}

uint8_t Race_PreflightField(uint8_t zone,const RaceFeedback *initial,uint32_t now)
{
    static RaceFsm probe;
    RaceFeedback f;
    FieldPose p;
    int i;
    if (!valid_feedback(initial) || !still(initial)) return 0U;
    Race_Init(&probe);
    if (!Race_SelectZone(&probe,zone) || !Race_StartFieldQr(&probe,initial,now)) return 0U;
    /* Every possible QR scan stop must permit the onward perimeter leg. */
    for (i=-1;i<=1;i++) {
        p=dock(FIELD_STATION_QR);
        p.y+=(float)i*RACE_QR_SEARCH_OFFSET_M;
        f=nominal_feedback(&probe,p);
        probe.state=RACE_TASK;
        if (!Race_StartFieldLeg(&probe,FIELD_QR_RAW,&f,now)) return 0U;
    }
    p=dock(FIELD_STATION_RAW); f=nominal_feedback(&probe,p); probe.state=RACE_TASK;
    if (!Race_StartFieldLeg(&probe,FIELD_RAW_ROUGH,&f,now)) return 0U;
    p=dock(FIELD_STATION_ROUGH); f=nominal_feedback(&probe,p); probe.state=RACE_TASK;
    if (!Race_StartFieldLeg(&probe,FIELD_ROUGH_STORE,&f,now)) return 0U;
    p=dock(FIELD_STATION_STORE); f=nominal_feedback(&probe,p); probe.state=RACE_TASK;
    if (!Race_StartFieldLeg(&probe,FIELD_STORE_RAW,&f,now)) return 0U;
    probe.state=RACE_TASK;
    return Race_StartFieldLeg(&probe,FIELD_STORE_HOME,&f,now);
}

uint8_t Race_StartFieldLocal(RaceFsm *race,float dx,float dy,
                            const RaceFeedback *f,uint32_t now)
{
    FieldRoute r={0}; FieldPose p;
    float angle, x, y;
    if (race == NULL || !race->field_mode || race->state != RACE_TASK ||
        !valid_feedback(f) || !still(f) || !isfinite(dx) || !isfinite(dy) ||
        hypotf(dx,dy)>RACE_LOCAL_SEARCH_LIMIT_M) return 0U;
    p=field_pose(race,f);
    angle=start_heading(race)-race->origin_yaw;
    x=p.x+cosf(angle)*dx-sinf(angle)*dy;
    y=p.y+sinf(angle)*dx+cosf(angle)*dy;
    {
        unsigned i; uint8_t bounded=0U;
        for (i=FIELD_STATION_QR;i<=FIELD_STATION_STORE;i++) {
            FieldPose d=dock((RaceFieldStation)i);
            if (hypotf(p.x-d.x,p.y-d.y)<=RACE_LOCAL_SEARCH_LIMIT_M+RACE_POSITION_TOL_M &&
                hypotf(x-d.x,y-d.y)<=RACE_LOCAL_SEARCH_LIMIT_M) bounded=1U;
        }
        if (!bounded) { Race_Fail(race,RACE_ERROR_BOUNDARY); return 0U; }
    }
    if (!field_move(&r,race,FIELD_LOCAL,&p,x,y)) {
        Race_Fail(race,RACE_ERROR_BOUNDARY); return 0U;
    }
    return field_begin(race,&r,FIELD_LOCAL,now);
}

uint8_t Race_StartFieldSearch(RaceFsm *race,RaceFieldStation station,float offset,
                             const RaceFeedback *f,uint32_t now)
{
    FieldRoute r={0}; FieldPose p,d=dock(station);
    if (race==NULL || !race->field_mode || race->state!=RACE_TASK ||
        !valid_feedback(f) || !still(f) || !isfinite(offset) ||
        fabsf(offset)>RACE_LOCAL_SEARCH_LIMIT_M) return 0U;
    p=field_pose(race,f);
    if (station==FIELD_STATION_QR || station==FIELD_STATION_STORE) d.y+=offset;
    else d.x+=offset;
    if (!field_move(&r,race,FIELD_LOCAL,&p,d.x,d.y) ||
        !field_turn(&r,race,FIELD_LOCAL,&p,d.yaw)) {
        Race_Fail(race,RACE_ERROR_BOUNDARY); return 0U;
    }
    return field_begin(race,&r,FIELD_LOCAL,now);
}

void Race_Tick(RaceFsm *race, const RaceFeedback *feedback, uint32_t now)
{
    const RaceAction *action;
    uint8_t reached;
    if (race->state != RACE_RUNNING) return;
    if (!valid_feedback(feedback)) {
        Race_Fail(race, RACE_ERROR_IMU);
        return;
    }
    if (race->field_mode && !Race_FieldPoseSafe(race,feedback)) {
        Race_Fail(race,RACE_ERROR_BOUNDARY);
        return;
    }
    action = &race->actions[race->action_index];
    if ((uint32_t)(now - race->entered_ms) >= action->timeout_ms) {
        if (race->field_mode && race->field_leg==FIELD_START_QR &&
            action->kind==RACE_ACTION_SCAN && race->action_index+1U<race->action_count) {
            race->action_index++;
            enter_action(race,now);
            return;
        }
        Race_Fail(race, action->kind == RACE_ACTION_SCAN ?
                  RACE_ERROR_SCAN_TIMEOUT : RACE_ERROR_MOVE_TIMEOUT);
        return;
    }
    reached = still(feedback) &&
              hypotf(race->target_x - feedback->x, race->target_y - feedback->y) <=
                 ((race->field_mode && race->field_leg==FIELD_LOCAL)?
                   RACE_LOCAL_POSITION_TOL_M:RACE_POSITION_TOL_M) &&
              fabsf(wrap_yaw(race->target_yaw - feedback->yaw)) <= RACE_YAW_TOL_RAD;
    if (!reached) {
        race->holding = 0U;
        return;
    }
    if (action->kind == RACE_ACTION_SCAN) {
        if (!race->qr_valid) return;
        if (race->field_mode && race->field_leg == FIELD_START_QR) {
            race->action_index=race->action_count;
            enter_action(race,now);
            return;
        }
    } else {
        if (!race->holding) {
            race->holding = 1U;
            race->hold_since_ms = now;
        }
        if ((uint32_t)(now - race->hold_since_ms) < action->hold_ms) return;
    }
    race->action_index++;
    enter_action(race, now);
}

uint8_t Race_ParseTask(const char *code, uint8_t colors[2][3], uint8_t positions[2][3])
{
    uint8_t group, index, mask, color_masks[2] = {0U, 0U};
    if (code == NULL || strlen(code) != 15U) return 0U;
    for (group = 0U; group < 4U; group++) {
        mask = 0U;
        for (index = 0U; index < 3U; index++) {
            char digit = code[group * 4U + index];
            uint8_t value;
            if (digit < '1' || digit > ((group & 1U) ? '3' : '6')) return 0U;
            value = (uint8_t)(digit - '0');
            if (mask & (1U << value)) return 0U;
            mask |= (uint8_t)(1U << value);
        }
        if (group < 3U && code[group * 4U + 3U] != '+') return 0U;
        if (!(group & 1U)) color_masks[group / 2U] = mask;
    }
    if (color_masks[0] != color_masks[1]) return 0U;
    for (group = 0U; group < 2U; group++) {
        for (index = 0U; index < 3U; index++) {
            colors[group][index] = (uint8_t)(code[group * 8U + index] - '0');
            positions[group][index] = (uint8_t)(code[group * 8U + 4U + index] - '0');
        }
    }
    return 1U;
}

uint8_t Race_SubmitQr(RaceFsm *race, uint32_t session, const char *code)
{
    if (race->state != RACE_RUNNING || race->actions[race->action_index].kind != RACE_ACTION_SCAN ||
        session != race->scan_session || race->qr_valid) return 0U;
    if (!Race_ParseTask(code, race->colors, race->positions)) return 0U;
    memcpy(race->task_code, code, RACE_TASK_CODE_SIZE);
    race->qr_valid = 1U;
    return 1U;
}
