/* Route tests always exercise the route, independent of bench-test settings. */
#include "race_config.h"
#undef RACE_PICK_DIRECT_KEY_TEST
#undef RACE_PICK_ENABLE
#define RACE_PICK_DIRECT_KEY_TEST 0U
#ifdef TEST_FULL_MISSION
#define RACE_PICK_ENABLE 1U
#else
#define RACE_PICK_ENABLE 0U
#endif

/* Host-only synthetic route authorization. */
#undef RACE_MISSION_CALIBRATED
#define RACE_MISSION_CALIBRATED 1U

#ifdef TEST_FULL_MISSION
/* Test fixture in metres, pixels/metre and signed steps. */
#undef RACE_BODY_FRONT_M
#define RACE_BODY_FRONT_M 0.04f
#undef RACE_BODY_REAR_M
#define RACE_BODY_REAR_M 0.04f
#undef RACE_BODY_LEFT_M
#define RACE_BODY_LEFT_M 0.04f
#undef RACE_BODY_RIGHT_M
#define RACE_BODY_RIGHT_M 0.04f
#undef RACE_RAW_J00
#define RACE_RAW_J00 400.0f
#undef RACE_RAW_J11
#define RACE_RAW_J11 400.0f
#undef RACE_MATERIAL_J00
#define RACE_MATERIAL_J00 400.0f
#undef RACE_MATERIAL_J11
#define RACE_MATERIAL_J11 400.0f
#undef RACE_RING_J00_PX_PER_M
#define RACE_RING_J00_PX_PER_M 400.0f
#undef RACE_RING_J11_PX_PER_M
#define RACE_RING_J11_PX_PER_M 400.0f
#undef RACE_TRAY_VIEW_LIFT_STEPS
#define RACE_TRAY_VIEW_LIFT_STEPS (-80)
#undef RACE_FIELD_VIEW_LIFT_STEPS
#define RACE_FIELD_VIEW_LIFT_STEPS (-40)
#undef RACE_QR_VIEW_LIFT_STEPS
#define RACE_QR_VIEW_LIFT_STEPS (-40)
#undef RACE_STACK_EXTRA_STEPS
#define RACE_STACK_EXTRA_STEPS 100U
#undef RACE_RECOVERABLE_RADIUS_PX
#define RACE_RECOVERABLE_RADIUS_PX 24.0f
#ifdef TEST_UNCALIBRATED
#undef RACE_MISSION_CALIBRATED
#define RACE_MISSION_CALIBRATED 0U
#endif
#endif
